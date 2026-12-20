//! USB Device Port, Atmel-11100K §40. A pull-up attaches the function.
//! The peripheral clock controls register access, UDPCK controls traffic.
//! Bulk and interrupt endpoints use the bank counts from Table 40-1.
use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::{sync::Arc, vec::Vec};
use rsemu_bus::usb::{
    Completion, DeviceAddress, SetupPacket, Speed, Status, UsbBus, UsbDevice, buses,
};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::validate::{ClassSchema, PortDir};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::wire::Level;

const TXCOMP: u32 = 1;
const BANK: [u32; 2] = [2, 0x40];
const SETUP: u32 = 4;
const STALLED: u32 = 8;
const READY: u32 = 16;
const FORCE: u32 = 32;
const DIR: u32 = 128;
const TOGGLE: u32 = 1 << 11;
const ENABLED: u32 = 1 << 15;
const FLAGS: u32 = TXCOMP | BANK[0] | BANK[1] | SETUP | STALLED;
const END_RESET: u32 = 1 << 12;
const PULL_UP: u32 = 1 << 9;
const DISABLED: u32 = 1 << 8;

fn capacity(n: usize) -> usize {
    if matches!(n, 4 | 5) { 512 } else { 64 }
}
fn dual(n: usize) -> bool {
    n != 0 && n != 3
}

#[derive(Debug, Default)]
struct Endpoint {
    csr: u32,
    // OUT banks remain full until software clears the corresponding flag.
    rx: [Vec<u8>; 2],
    current: usize,
    next: usize,
    cursor: usize,
    // IN data can be prepared while the other bank awaits a host token.
    tx: Vec<u8>,
    ready: Vec<u8>,
}
impl Endpoint {
    fn available(&self) -> bool {
        self.csr & ENABLED != 0 || self.csr & 0x700 == 0
    }
    fn status(&self) -> u32 {
        self.csr | ((self.rx[self.current].len() as u32) << 16)
    }
    fn control(&mut self, v: u32, m: u32) {
        let old = self.csr;
        let clear = old & !v & m & FLAGS;
        self.csr = merge(old & !clear, v, m & (ENABLED | 0x700 | DIR | FORCE | READY));
        if clear & SETUP != 0 {
            self.rx[0].clear();
            self.cursor = 0;
        }
        for (i, bit) in BANK.iter().enumerate() {
            if clear & bit != 0 {
                self.rx[i].clear();
                if i == self.current {
                    self.cursor = 0;
                    self.current ^= 1;
                }
            }
        }
        if (old ^ self.csr) & READY != 0 {
            if self.csr & READY != 0 {
                self.ready = core::mem::take(&mut self.tx);
            } else {
                self.ready.clear();
            }
        }
    }
    fn read(&mut self, debug: bool) -> u32 {
        let Some(&byte) = self.rx[self.current].get(self.cursor) else {
            return 0;
        };
        if !debug {
            self.cursor += 1;
        }
        byte.into()
    }
    fn receive(&mut self, n: usize, src: &[u8]) -> Completion {
        if !self.available() || self.csr & SETUP != 0 || self.csr & 0x400 != 0 {
            return Completion::nak();
        }
        if self.csr & FORCE != 0 {
            self.csr |= STALLED;
            return Completion::stall();
        }
        let bank = self.next;
        if self.csr & BANK[bank] != 0 || src.len() > capacity(n) {
            return Completion::nak();
        }
        if self.csr & (BANK[0] | BANK[1]) == 0 {
            self.current = bank;
            self.cursor = 0;
        }
        self.rx[bank].clear();
        self.rx[bank].extend_from_slice(src);
        self.csr |= BANK[bank];
        self.csr ^= TOGGLE;
        if dual(n) {
            self.next ^= 1;
        }
        Completion::ack(src.len() as u64)
    }
    fn transmit(&mut self, dst: &mut [u8], peek: bool) -> Completion {
        if !self.available() || self.csr & SETUP != 0 || matches!((self.csr >> 8) & 7, 1..=3) {
            return Completion::nak();
        }
        if self.csr & FORCE != 0 {
            if !peek {
                self.csr |= STALLED;
            }
            return Completion::stall();
        }
        if self.csr & READY == 0 {
            return Completion::nak();
        }
        let count = dst.len().min(self.ready.len());
        dst[..count].copy_from_slice(&self.ready[..count]);
        if !peek {
            self.ready.clear();
            self.csr = ((self.csr & !READY) | TXCOMP) ^ TOGGLE;
        }
        Completion::ack(count as u64)
    }
}

#[derive(Debug)]
struct State {
    frame: u32,
    global: u32,
    address: u32,
    imr: u32,
    events: u32,
    reset: u32,
    txvc: u32,
    ep: [Endpoint; 8],
}
impl Default for State {
    fn default() -> Self {
        Self {
            frame: 0,
            global: 0x10,
            address: 0x100,
            imr: 0x1200,
            events: 0,
            reset: 0,
            txvc: DISABLED,
            ep: Default::default(),
        }
    }
}
impl State {
    fn pending(&self) -> u32 {
        let mut status = self.events;
        for (i, ep) in self.ep.iter().enumerate() {
            if ep.csr & FLAGS != 0 {
                status |= 1 << i;
            }
        }
        status
    }
    fn write(&mut self, off: u32, v: u32, m: u32) {
        match off {
            4 => self.global = merge(self.global, v, m & 0x17) | (self.global & 1),
            8 => self.address = merge(self.address, v, m & 0x17f),
            0x10 => self.imr |= v & 0x2fff,
            0x14 => self.imr &= !(v & 0x2fff),
            0x20 => self.events &= !(v & 0x3f00),
            0x28 => {
                self.reset = v & 255;
                for (n, ep) in self.ep.iter_mut().enumerate() {
                    if self.reset & (1 << n) != 0 {
                        *ep = Endpoint {
                            csr: ep.csr & !TOGGLE,
                            ..Endpoint::default()
                        };
                    }
                }
            }
            0x30..=0x4c => self.ep[((off - 0x30) / 4) as usize].control(v, m),
            0x50..=0x6c => {
                let n = ((off - 0x50) / 4) as usize;
                let ep = &mut self.ep[n];
                if m & 255 != 0 && ep.tx.len() < capacity(n) && (dual(n) || ep.csr & READY == 0) {
                    ep.tx.push(v as u8);
                }
            }
            0x74 => self.txvc = merge(self.txvc, v, m & 0x300),
            _ => {}
        }
    }
}

#[derive(Debug)]
struct Function {
    lines: Lines,
    clock: AtomicBool,
    state: Mutex<State>,
}
impl Function {
    fn irq(&self) {
        let s = self.state.lock();
        let irq = s.imr & s.pending() != 0;
        drop(s);
        self.lines.drive(irq);
    }
    fn transaction(
        &self,
        n: u8,
        peek: bool,
        f: impl FnOnce(&mut Endpoint) -> Completion,
    ) -> Completion {
        let mut s = self.state.lock();
        if n >= 8
            || !self.clock.load(Ordering::Relaxed)
            || s.txvc & DISABLED != 0
            || s.address & 0x100 == 0
            || s.reset & (1 << n) != 0
        {
            return Completion::nak();
        }
        let result = f(&mut s.ep[n as usize]);
        drop(s);
        if !peek {
            self.irq();
        }
        result
    }
}
impl UsbDevice for Function {
    fn speed(&self) -> Speed {
        Speed::Full
    }
    fn address(&self) -> DeviceAddress {
        let s = self.state.lock();
        DeviceAddress(if s.global & 1 != 0 {
            (s.address & 0x7f) as u8
        } else {
            0
        })
    }
    fn bus_reset(&self) {
        let mut s = self.state.lock();
        *s = State {
            txvc: s.txvc,
            events: END_RESET,
            ..State::default()
        };
        drop(s);
        self.irq();
    }
    fn start_of_frame(&self, frame: u16) {
        if self.clock.load(Ordering::Relaxed) {
            let mut s = self.state.lock();
            s.frame = 0x20000 | u32::from(frame & 0x7ff);
            s.events |= 1 << 11;
            drop(s);
            self.irq();
        }
    }
    fn resume(&self) {
        self.state.lock().events |= 1 << 9;
        self.irq();
    }
    fn setup(&self, n: u8, packet: SetupPacket) -> Status {
        self.transaction(n, false, |ep| {
            if dual(n as usize) || ep.csr & 0x700 != 0 {
                return Completion::stall();
            }
            *ep = Endpoint {
                csr: ep.csr & ENABLED | SETUP | TOGGLE,
                ..Endpoint::default()
            };
            ep.rx[0].extend_from_slice(&packet.encode());
            Completion::ack(8)
        })
        .status
    }
    fn transfer_in(&self, n: u8, dst: &mut [u8]) -> Completion {
        self.transaction(n, false, |ep| ep.transmit(dst, false))
    }
    fn peek_in(&self, n: u8, dst: &mut [u8]) -> Completion {
        self.transaction(n, true, |ep| ep.transmit(dst, true))
    }
    fn transfer_out(&self, n: u8, src: &[u8]) -> Completion {
        self.transaction(n, false, |ep| ep.receive(n as usize, src))
    }
}

#[derive(Debug)]
pub(crate) struct Udp {
    bus: Arc<UsbBus>,
    port: u8,
    function: Arc<Function>,
    attached: AtomicBool,
}

impl Udp {
    fn connect(&self) {
        let on = self.function.state.lock().txvc & PULL_UP != 0;
        if on != self.attached.swap(on, Ordering::Relaxed) {
            if !on {
                self.bus.detach(self.port);
            } else if self.bus.attach(self.port, self.function.clone()).is_err() {
                self.attached.store(false, Ordering::Relaxed);
            }
        }
    }
}
impl Block for Udp {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.udp",
        "Full-speed USB Device Port",
        &[
            PropertySpec {
                name: "bus",
                kind: ValueKind::Str,
                required: false,
                summary: "named USB fabric",
            },
            PropertySpec {
                name: "port",
                kind: ValueKind::Uint,
                required: false,
                summary: "zero-based root port",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x100)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let port = p.or_range("port", 0u64, 0..=14)? as u8;
        let name = p.optional_str("bus")?.unwrap_or("usb");
        p.finish()?;
        let function = Arc::new(Function {
            lines: Lines::default(),
            clock: AtomicBool::new(true),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
        });
        Ok(Arc::new(Self {
            bus: buses::attach(props, name, port + 1)?,
            port,
            function,
            attached: AtomicBool::new(false),
        }))
    }
    fn lines(&self) -> &Lines {
        &self.function.lines
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.port("udpck", PortDir::In)
    }
    fn input_index(&self, port: &str) -> Option<u32> {
        if port != "udpck" {
            return None;
        }
        self.function.clock.store(false, Ordering::Relaxed);
        Some(0)
    }
    fn input(&self, _: u32, level: Level) {
        self.function
            .clock
            .store(level.is_high(), Ordering::Relaxed);
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut s = self.function.state.lock();
        match off {
            0 => s.frame,
            4 => s.global,
            8 => s.address,
            0x18 => s.imr,
            0x1c => s.pending(),
            0x28 => s.reset,
            0x30..=0x4c => s.ep[((off - 0x30) / 4) as usize].status(),
            0x50..=0x6c => s.ep[((off - 0x50) / 4) as usize].read(debug),
            0x74 => s.txvc,
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        self.function.state.lock().write(off, v, m);
    }
    fn refresh(&self) {
        self.connect();
        self.function.irq();
    }
    fn reset(&self, _: ResetKind) {
        *self.function.state.lock() = State::default();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_bool(self.function.clock.load(Ordering::Relaxed))?;
        let s = self.function.state.lock();
        save_words(
            w,
            &[
                s.frame, s.global, s.address, s.imr, s.events, s.reset, s.txvc,
            ],
        )?;
        for ep in &s.ep {
            save_words(
                w,
                &[ep.csr, ep.current as u32, ep.next as u32, ep.cursor as u32],
            )?;
            for bank in [&ep.rx[0], &ep.rx[1], &ep.tx, &ep.ready] {
                w.write_bytes(bank)?;
            }
        }
        Ok(())
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let clock = r.read_bool()?;
        let mut words = [0; 7];
        load_words(r, &mut words)?;
        let [frame, global, address, imr, events, reset, txvc] = words;
        let mut s = State {
            frame,
            global,
            address,
            imr,
            events,
            reset,
            txvc,
            ep: Default::default(),
        };
        for (n, ep) in s.ep.iter_mut().enumerate() {
            let mut words = [0; 4];
            load_words(r, &mut words)?;
            let [csr, current, next, cursor] = words;
            if current > 1 || next > 1 || cursor as usize > capacity(n) {
                return Err(Error::Property("invalid UDP bank state".into()));
            }
            ep.csr = csr;
            ep.current = current as usize;
            ep.next = next as usize;
            ep.cursor = cursor as usize;
            let [first, second] = &mut ep.rx;
            for bank in [first, second, &mut ep.tx, &mut ep.ready] {
                let bytes = r.read_bytes()?;
                if bytes.len() > capacity(n) {
                    return Err(Error::Property("UDP packet is too large".into()));
                }
                bank.extend_from_slice(bytes);
            }
        }
        self.function.clock.store(clock, Ordering::Relaxed);
        *self.function.state.lock() = s;
        Ok(())
    }
}

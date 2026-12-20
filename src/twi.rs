//! Two-wire master (Atmel-11100K §34). An internal address is written
//! most-significant byte first before repeating START for a read.
use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, Transaction, buses};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter};
use rsemu_core::sync::{LockRank, Mutex};

const TXCOMP: u32 = 1;
const RXRDY: u32 = 2;
const TXRDY: u32 = 4;
const NACK: u32 = 1 << 8;
const ENABLED: u32 = 1;
const WRITING: u32 = 2;
const READING: u32 = 4;
const LAST: u32 = 8;
const RESET: [u32; 8] = [0, 0, 0, 0, 0, 0xf009, 0, 0];

#[derive(Debug)]
pub(crate) struct Twi {
    lines: Lines,
    bus: Arc<I2cBus>,
    // master state, MMR, SMR, IADR, CWGR, SR, IMR, RHR
    regs: Mutex<[u32; 8]>,
}
impl Twi {
    fn start(&self, read: bool) -> bool {
        let r = *self.regs.lock();
        let addr = Address::Seven(((r[1] >> 16) & 0x7f) as u8);
        let n = (r[1] >> 8) & 3;
        if n != 0 || !read {
            if self.bus.start(addr, Direction::Write) == Ack::Nack {
                return false;
            }
            for i in (0..n).rev() {
                if self.bus.write((r[3] >> (i * 8)) as u8) == Ack::Nack {
                    return false;
                }
            }
        }
        !read || self.bus.start(addr, Direction::Read) == Ack::Ack
    }
    fn stop(&self, nack: bool) {
        self.bus.stop();
        let mut r = self.regs.lock();
        r[0] &= ENABLED;
        r[5] |= TXCOMP | TXRDY;
        if nack {
            r[5] |= NACK;
        }
    }
    // The target does not advance until the ninth clock. Hold that ACK
    // decision until RHR is consumed or STOP marks the final byte.
    fn receive(&self) {
        let state = *self.regs.lock();
        if state[0] & READING == 0 || state[5] & RXRDY != 0 || self.bus.stretching() {
            return;
        }
        let byte = self.bus.read_byte();
        let mut r = self.regs.lock();
        r[7] = u32::from(byte);
        r[5] |= RXRDY;
        drop(r);
        if state[0] & LAST != 0 {
            self.finish_read();
        }
    }
    fn finish_read(&self) {
        self.bus.read_ack(Ack::Nack);
        self.stop(false);
    }
    fn control(&self, v: u32) {
        if v & 0x80 != 0 {
            self.reset(ResetKind::Bus);
            return;
        }
        if v & 8 != 0 {
            self.stop(false);
            self.regs.lock()[0] = 0;
            return;
        }
        if v & 4 != 0 {
            let mut r = self.regs.lock();
            r[0] |= ENABLED;
            r[5] |= TXRDY;
        }
        let r = *self.regs.lock();
        if r[0] & ENABLED == 0 {
            return;
        }
        if v & 1 != 0 && r[1] & (1 << 12) != 0 {
            if self.start(true) {
                let mut r = self.regs.lock();
                r[0] = ENABLED | READING | if v & 2 != 0 { LAST } else { 0 };
                r[5] &= !(TXCOMP | RXRDY);
                drop(r);
                self.receive();
            } else {
                self.stop(true);
            }
        } else if v & 2 != 0 {
            if r[0] & READING != 0 {
                if r[5] & RXRDY != 0 {
                    self.finish_read();
                } else {
                    self.regs.lock()[0] |= LAST;
                    self.receive();
                }
            } else {
                self.stop(false);
            }
        }
    }
    fn send(&self, v: u8) {
        let state = self.regs.lock()[0];
        if state & ENABLED == 0 {
            return;
        }
        if (state & WRITING == 0 && !self.start(false)) || self.bus.write(v) == Ack::Nack {
            self.stop(true);
            return;
        }
        let mut r = self.regs.lock();
        r[0] = ENABLED | WRITING;
        r[5] = r[5] & !TXCOMP | TXRDY;
    }
}

impl Block for Twi {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.twi",
        "Two-wire master",
        &[PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "named I2C fabric",
        }],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x128)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let name = p.optional_str("bus")?.unwrap_or("twi0");
        p.finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            bus: buses::attach(props, name)?,
            regs: Mutex::with_rank(LockRank::DEVICE, RESET),
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut r = self.regs.lock();
        match off {
            4..=0x10 => r[off as usize / 4],
            0x20 => {
                if !debug && r[0] & READING != 0 && r[5] & RXRDY == 0 {
                    drop(r);
                    self.receive();
                    r = self.regs.lock();
                }
                let sr = r[5];
                if !debug {
                    r[5] &= !NACK;
                }
                sr
            }
            0x2c => r[6],
            0x30 => {
                let byte = r[7];
                if !debug && r[5] & RXRDY != 0 {
                    r[5] &= !RXRDY;
                    if r[0] & READING != 0 {
                        drop(r);
                        self.bus.read_ack(Ack::Ack);
                        self.receive();
                    }
                }
                byte
            }
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        match off {
            0 => self.control(v),
            4..=0x10 => {
                let mut r = self.regs.lock();
                let i = off as usize / 4;
                r[i] = merge(r[i], v, m & [0, 0x7f1300, 0x7f0000, 0xffffff, 0x7ffff][i]);
            }
            0x24 => self.regs.lock()[6] |= v & 0xf7e7,
            0x28 => self.regs.lock()[6] &= !v,
            0x34 => self.send(v as u8),
            _ => {}
        }
    }
    fn poll(&self) {
        self.receive();
        self.refresh();
    }
    fn refresh(&self) {
        let r = *self.regs.lock();
        self.lines.drive(r[5] & r[6] != 0);
    }
    fn reset(&self, _: ResetKind) {
        *self.regs.lock() = RESET;
        self.bus.stop();
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let r = *self.regs.lock();
        save_words(w, &r)?;
        let transaction = if r[0] & (READING | WRITING) != 0 {
            self.bus.transaction()
        } else {
            None
        };
        Transaction::save(transaction, w)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        load_words(r, &mut *self.regs.lock())?;
        if let Some(t) = Transaction::load(r)? {
            self.bus.restore_transaction(t);
        }
        Ok(())
    }
}

//! Parallel I/O, Atmel-11100K §31. PDSR and edge detection sample only
//! while clocked. Pad configuration and output drive work without MCK.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use crate::touch::{Burst, Sensor};
use alloc::sync::Arc;
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::machine::validate::{ClassSchema, PortDir, port_index};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::wire::{Drive, Level, WireSource};

const PSR: usize = 2;
const OSR: usize = 6;
const ODSR: usize = 14;
const PDSR: usize = 15;
const IMR: usize = 18;
const ISR: usize = 19;
const MDSR: usize = 22;
const PUSR: usize = 26;
const PPDSR: usize = 38;
const OWSR: usize = 42;
const AIMMR: usize = 46;
const ELSR: usize = 50;
const FRLHSR: usize = 54;

#[derive(Debug, Clone, Copy)]
struct State {
    r: [u32; 65],
    wired: u32,
    inputs: u32,
    burst: Burst,
    // Connected outputs and pending publications are derived state.
    outputs: u32,
    dirty: u32,
    irq: Option<bool>,
}
impl State {
    fn new(mask: u32) -> Self {
        let mut r = [0; 65];
        r[PSR] = mask;
        r[PPDSR] = mask;
        r[PDSR] = mask;
        Self {
            r,
            wired: 0,
            inputs: 0,
            burst: Burst::default(),
            outputs: 0,
            dirty: mask,
            irq: None,
        }
    }
    fn drive(&self, bit: u32) -> Drive {
        let r = &self.r;
        if r[PSR] & r[OSR] & bit != 0 {
            if r[ODSR] & bit == 0 {
                return Drive::Low;
            }
            if r[MDSR] & bit == 0 {
                return Drive::High;
            }
        }
        if r[PUSR] & bit == 0 {
            Drive::WeakHigh
        } else if r[PPDSR] & bit == 0 {
            Drive::WeakLow
        } else {
            Drive::HiZ
        }
    }
    fn owns(&self, pins: u32) -> bool {
        self.r[PSR] & !self.wired & pins == pins
    }
    fn sample(&mut self, mask: u32, touch: Option<&Sensor>) {
        let sensed = match touch {
            Some(t)
                if self.burst.charge >= t.threshold()
                    && self.owns(t.mask())
                    && self.drive(t.sns) == Drive::HiZ
                    && self.drive(t.snsk) == Drive::Low =>
            {
                t.sns
            }
            _ => 0,
        };
        let r = &mut self.r;
        let output = r[PSR] & r[OSR] & !(r[MDSR] & r[ODSR]);
        let local = sensed | (r[ODSR] & output) | (!output & !r[PUSR]);
        let new = merge(local, self.inputs, self.wired) & mask;
        let changed = r[PDSR] ^ new;
        r[PDSR] = new;
        let active = !(new ^ r[FRLHSR]);
        r[ISR] |= changed & (!r[AIMMR] | (!r[ELSR] & active));
    }
    fn pending(&self) -> u32 {
        let r = &self.r;
        r[ISR] | (r[AIMMR] & r[ELSR] & !(r[PDSR] ^ r[FRLHSR]))
    }
}

#[derive(Debug)]
pub(crate) struct Pio {
    lines: Lines,
    mask: u32,
    touch: Option<Sensor>,
    state: Mutex<State>,
    pins: Mutex<[Option<WireSource>; 32]>,
}

impl Block for Pio {
    const VERSION: u32 = 2;
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.pio",
        "Parallel I/O Controller",
        &[
            PropertySpec {
                name: "pins",
                kind: ValueKind::Uint,
                required: false,
                summary: "number of bonded pads from pin zero",
            },
            PropertySpec {
                name: "touch",
                kind: ValueKind::Str,
                required: false,
                summary: "QTouch host port name, empty for none",
            },
            PropertySpec {
                name: "sns",
                kind: ValueKind::Uint,
                required: false,
                summary: "QTouch SNS pin index",
            },
            PropertySpec {
                name: "snsk",
                kind: ValueKind::Uint,
                required: false,
                summary: "QTouch SNSK pin index",
            },
            PropertySpec {
                name: "idle-cycles",
                kind: ValueKind::Uint,
                required: false,
                summary: "transfers to threshold without a finger",
            },
            PropertySpec {
                name: "held-cycles",
                kind: ValueKind::Uint,
                required: false,
                summary: "transfers to threshold with a finger",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x200)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let count = p.or_range("pins", 32u64, 1..=32)?;
        let touch = Sensor::new(props, &mut p, count)?;
        p.finish()?;
        let mask = u32::MAX >> (32 - count);
        Ok(Arc::new(Self {
            lines: Lines::default(),
            mask,
            touch,
            state: Mutex::with_rank(LockRank::DEVICE, State::new(mask)),
            pins: Mutex::with_rank(LockRank::LEAF, [const { None }; 32]),
        }))
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn accessible(&self, _: u32) -> bool {
        true
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.port_bank("in", PortDir::In, 32)
            .port_bank("out", PortDir::Out, 32)
    }
    fn input_index(&self, port: &str) -> Option<u32> {
        let i = port_index(port, "in", self.mask.count_ones())?;
        self.state.lock().wired |= 1 << i;
        Some(i)
    }
    fn input(&self, n: u32, level: Level) {
        let mut s = self.state.lock();
        s.inputs = merge(s.inputs, u32::from(level.is_high()) << n, 1 << n);
    }
    fn output(&self, port: &str, src: WireSource) -> bool {
        let Some(i) = port_index(port, "out", self.mask.count_ones()) else {
            return false;
        };
        self.pins.lock()[i as usize] = Some(src);
        let mut s = self.state.lock();
        s.outputs |= 1 << i;
        s.dirty |= 1 << i;
        true
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        if off == 0x4c {
            let value = s.pending();
            if !debug {
                s.r[ISR] = 0;
            }
            return value;
        }
        s.r.get(off as usize / 4).copied().unwrap_or(0)
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut s = self.state.lock();
        let r = &mut s.r;
        let i = off as usize / 4;
        let v = v & self.mask;
        let affected = if off == 0x38 { m & r[OWSR] } else { v };
        match off {
            0x00 | 0x10 | 0x20 | 0x30 | 0x40 | 0x50 | 0x60 | 0x90 | 0xa0 | 0xb0 => r[i + 2] |= v,
            0x04 | 0x14 | 0x24 | 0x34 | 0x44 | 0x54 | 0xa4 | 0xb4 => r[i + 1] &= !v,
            0x38 => r[ODSR] = merge(r[ODSR], v, m & r[OWSR]),
            0x64 => r[PUSR] &= !(v & r[PPDSR]),
            0x94 => r[PPDSR] &= !(v & r[PUSR]),
            0x70 | 0x74 | 0x100 => r[i] = merge(r[i], v, m),
            0x8c => r[i] = merge(r[i], v, m & 0x3fff),
            0x80 | 0xc0 | 0xd0 => r[i + 2] &= !v,
            0x84 | 0xc4 | 0xd4 => r[i + 1] |= v,
            _ => {}
        }
        s.dirty |= affected & s.outputs;
        if let Some(t) = &self.touch
            && affected & t.mask() != 0
        {
            if s.owns(t.mask()) {
                let (sns, snsk) = (s.drive(t.sns), s.drive(t.snsk));
                t.drive(&mut s.burst, sns, snsk);
            } else {
                s.burst = Burst::default();
            }
        }
    }
    fn refresh(&self) {
        let (irq, changes) = {
            let mut s = self.state.lock();
            let enabled = self.lines.enabled();
            if enabled {
                s.sample(self.mask, self.touch.as_ref());
            }
            let irq = enabled && s.pending() & s.r[IMR] != 0;
            let moved = s.irq.replace(irq) != Some(irq);
            let changes = (s.dirty != 0).then(|| *s);
            s.dirty = 0;
            (moved.then_some(irq), changes)
        };
        if let Some(irq) = irq {
            self.lines.drive(irq);
        }
        // A PDSR poll and accesses to unrelated pads need no wire locks.
        // Drive changes only after dropping all device locks.
        if let Some(s) = changes {
            let mut dirty = s.dirty & s.outputs;
            while dirty != 0 {
                let i = dirty.trailing_zeros();
                let pin = self.pins.lock()[i as usize].clone();
                if let Some(pin) = pin {
                    pin.drive(s.drive(1 << i));
                }
                dirty &= dirty - 1;
            }
        }
    }
    fn reset(&self, _: ResetKind) {
        let mut s = self.state.lock();
        *s = State {
            wired: s.wired,
            inputs: s.inputs,
            outputs: s.outputs,
            ..State::new(self.mask)
        };
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        save_words(w, &s.r)?;
        w.write_u32(s.inputs)?;
        w.write_u32(s.burst.charge)?;
        w.write_bool(s.burst.armed)?;
        w.write_bool(self.touch.as_ref().is_some_and(|t| t.contact.down()))
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock();
        s.irq = None;
        s.dirty = self.mask;
        load_words(r, &mut s.r)?;
        s.inputs = r.read_u32()?;
        s.burst.charge = r.read_u32()?;
        s.burst.armed = r.read_bool()?;
        let down = r.read_bool()?;
        if let Some(t) = &self.touch {
            t.contact.set(down);
        }
        Ok(())
    }
}

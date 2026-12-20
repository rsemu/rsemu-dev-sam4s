//! Power management, reset and identification for a rev B SAM4S4A.
//! Atmel-11100K §§14, 17–19, 29–30. Oscillators settle synchronously.
//! MCK changes take effect through the scheduler's rational clock tree.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::{
    string::{String, ToString},
    sync::Arc,
};
use rsemu_core::clock::{ClockControl, DomainId, Rational};
use rsemu_core::device::{DeviceClass, MachineReset, PropertySpec, RealizeCtx, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::BindCtx;
use rsemu_core::machine::validate::{ClassSchema, PortDir, port_index};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::wire::{Level, WireSource};

const RESET_HZ: u64 = 4_000_000;
const SLOW: u64 = 32_768;
const GATES: usize = 36;
const UDPCK: usize = 35;

#[derive(Debug, Clone, Copy)]
struct Registers {
    pmc: [u32; 69],
    sys: [u32; 44],
}

impl Default for Registers {
    fn default() -> Self {
        let mut s = Self {
            pmc: [0; 69],
            sys: [0; 44],
        };
        s.pmc[2] = 1;
        s.pmc[8] = 8;
        s.pmc[10] = 0x3f00;
        s.pmc[11] = 0x3f00;
        s.pmc[12] = 1;
        s.pmc[68] = 0x0040_4040;
        s.sys[1] = 1 << 16; // NRST high
        s.sys[2] = 1;
        s.sys[0x54 / 4] = 0x3fff_2fff;
        s
    }
}

impl Registers {
    fn main(&self, crystal: u64) -> Option<u64> {
        let mor = self.pmc[8];
        if mor & (1 << 24) != 0 {
            (mor & 3 != 0).then_some(crystal)
        } else {
            let rc = (mor >> 4) & 7;
            (mor & 8 != 0 && rc < 3).then_some(RESET_HZ * (u64::from(rc) + 1))
        }
    }
    fn pll(&self, crystal: u64, n: usize) -> Option<(u64, u64)> {
        let pll = self.pmc[10 + n];
        let mul = (pll >> 16) & 0x7ff;
        let div = pll & 0xff;
        if mul == 0 || div == 0 {
            return None;
        }
        Some((self.main(crystal)? * u64::from(mul + 1), u64::from(div)))
    }
    fn mck(&self, crystal: u64) -> Option<Rational> {
        let r = self.pmc[12];
        let (num, den) = match r & 3 {
            0 => (SLOW, 1),
            1 => (self.main(crystal)?, 1),
            src => {
                let n = (src - 2) as usize;
                let (num, den) = self.pll(crystal, n)?;
                (num, den << ((r >> (12 + n)) & 1))
            }
        };
        let pres = match (r >> 4) & 7 {
            7 => 3,
            n => 1u64 << n,
        };
        Rational::new(num, den * pres * RESET_HZ).ok()
    }
    fn status(&self, crystal: u64) -> u32 {
        u32::from(self.pmc[8] & 3 != 0)
            | (u32::from(self.pll(crystal, 0).is_some()) << 1)
            | (u32::from(self.pll(crystal, 1).is_some()) << 2)
            | (u32::from(self.mck(crystal).is_some()) << 3)
            | (self.sys[0x24 / 4] & 0x80)
            | (self.pmc[2] & 0x700)
            | (u32::from(self.main(crystal).is_some()) << 16)
            | (u32::from(self.pmc[8] & 8 != 0) << 17)
    }
    fn gates(&self) -> u64 {
        let mut mask = u64::from(self.pmc[6]) | u64::from(self.pmc[0x108 / 4]) << 32;
        if self.pmc[2] & (1 << 7) != 0 {
            mask |= 1 << UDPCK;
        }
        mask
    }
    fn write(&mut self, off: u32, v: u32, m: u32) {
        let i = off as usize / 4;
        match off {
            0 => self.pmc[2] |= v & 0x780,
            4 => self.pmc[2] &= !(v & 0x780),
            0x10 => self.pmc[6] |= v & 0xfffe_ff00,
            0x14 => self.pmc[6] &= !v,
            0x100 => self.pmc[66] |= v & 7,
            0x104 => self.pmc[66] &= !v,
            0x20 if (v >> 16) & 0xff == 0x37 => {
                self.pmc[8] = merge(self.pmc[8], v, m & 0x0300_ff7b);
                self.pmc[9] = 1;
            }
            0x24 if v & (1 << 20) != 0 => self.pmc[9] = 1,
            0x28 if v & (1 << 29) != 0 => self.pmc[i] = v & 0x07ff_3fff,
            0x2c => self.pmc[i] = merge(self.pmc[i], v, m & 0x07ff_3fff),
            0x30 => self.pmc[i] = merge(self.pmc[i], v, m & 0x3073),
            0x38 => self.pmc[i] = merge(self.pmc[i], v, m & 0xf01),
            0x40 | 0x44 | 0x48 => self.pmc[i] = merge(self.pmc[i], v, m & 0x77),
            0x60 => self.pmc[27] |= v & 0x17078f,
            0x64 => self.pmc[27] &= !v,
            0x70 | 0x74 => self.pmc[i] = merge(self.pmc[i], v, m),
            0x208 if v >> 24 == 0xa5 => self.sys[2] = v & 0xf11,
            0x210 if v >> 24 == 0xa5 && v & 8 != 0 => self.sys[9] |= 0x80,
            0x218 if v >> 24 == 0xa5 => self.sys[6] = v & 0xffffff,
            0x214 | 0x21c | 0x220 | 0x290..=0x2ac => {
                self.sys[i - 128] = merge(self.sys[i - 128], v, m)
            }
            // WDT_MR is write-once. The unused control word remembers the write.
            0x254 if self.sys[20] == 0 => {
                self.sys[20] = 1;
                self.sys[21] = merge(self.sys[21], v, m & 0x3fff_ffff);
            }
            _ => {}
        }
    }
}

#[derive(Debug)]
struct Outputs {
    reset: Option<Arc<MachineReset>>,
    clock: Option<Arc<ClockControl>>,
    domain: Option<DomainId>,
    ratio: Option<Rational>,
    gates: Option<u64>,
    pins: [Option<WireSource>; GATES],
}

#[derive(Debug)]
pub(crate) struct System {
    lines: Lines,
    state: Mutex<Registers>,
    out: Mutex<Outputs>,
    cpu_clock: Option<String>,
    crystal: u64,
}
impl Block for System {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.system",
        "SAM4S PMC, CHIPID and system controller",
        &[
            PropertySpec {
                name: "cpu-clock",
                kind: ValueKind::Str,
                required: false,
                summary: "MCK clock object driven from the 4 MHz reset clock",
            },
            PropertySpec {
                name: "crystal-hz",
                kind: ValueKind::Uint,
                required: false,
                summary: "main crystal frequency in hertz",
            },
        ],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[
        ("pmc", 0, 0x114),
        ("chipid", 0x180, 8),
        ("sysc", 0x200, 0xb0),
    ];
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let cpu_clock = p.optional_str("cpu-clock")?.map(ToString::to_string);
        let crystal = p.or_range("crystal-hz", 12_000_000u64, 3_000_000..=20_000_000)?;
        p.finish()?;
        Ok(Arc::new(Self {
            lines: Lines::default(),
            state: Mutex::with_rank(LockRank::DEVICE, Registers::default()),
            out: Mutex::with_rank(
                LockRank::LEAF,
                Outputs {
                    reset: None,
                    clock: None,
                    domain: None,
                    ratio: None,
                    gates: None,
                    pins: [const { None }; GATES],
                },
            ),
            cpu_clock,
            crystal,
        }))
    }
    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let reset = ctx.machine_reset()?;
        self.out.lock().reset = Some(reset);
        Ok(())
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.port_bank("pid", PortDir::Out, UDPCK as u32)
            .port("udpck", PortDir::Out)
    }
    fn output(&self, port: &str, src: WireSource) -> bool {
        let Some(n) = port_index(port, "pid", UDPCK as u32)
            .or_else(|| (port == "udpck").then_some(UDPCK as u32))
        else {
            return false;
        };
        let mut out = self.out.lock();
        out.pins[n as usize] = Some(src);
        out.gates = None;
        true
    }
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(name) = &self.cpu_clock {
            let domain = ctx
                .peer(name)?
                .domain()
                .ok_or_else(|| Error::Property("cpu-clock requires a clock domain".into()))?;
            self.out.lock().domain = Some(domain);
        }
        Ok(())
    }
    fn clock(&self, clock: Arc<ClockControl>) {
        self.out.lock().clock = Some(clock);
        self.refresh();
    }
    fn read(&self, off: u32, _: u32, _: bool) -> u32 {
        let s = self.state.lock();
        match off {
            0x24 if s.pmc[9] != 0 => s
                .main(self.crystal)
                .map_or(0, |hz| 1 << 16 | ((hz * 16 / SLOW) as u32 & 0xffff)),
            0x68 => s.status(self.crystal),
            0..=0x110 => s.pmc[off as usize / 4],
            0x180 => 0x288b_09e1,
            0x250 => 0,
            0x200..=0x2ac => s.sys[(off as usize - 0x200) / 4],
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        if off == 0x200 && v >> 24 == 0xa5 && v & 1 != 0 {
            let reset = self.out.lock().reset.clone();
            if let Some(reset) = reset {
                reset.request();
            }
        } else {
            self.state.lock().write(off, v, m);
        }
    }
    fn refresh(&self) {
        let s = *self.state.lock();
        let mask = s.gates();
        let ratio = s.mck(self.crystal);
        let mut out = self.out.lock();
        let target = if out.ratio != ratio {
            let t = out.clock.clone().zip(out.domain).zip(ratio);
            if t.is_some() {
                out.ratio = ratio;
            }
            t
        } else {
            None
        };
        let pins = (out.gates != Some(mask)).then(|| out.pins.clone());
        out.gates = Some(mask);
        drop(out);
        if let Some(((clk, domain), ratio)) = target {
            clk.request_ratio(domain, ratio);
        }
        if let Some(pins) = pins {
            for (i, src) in pins.iter().enumerate() {
                if let Some(src) = src {
                    src.set(Level::from_bool(mask & (1 << i) != 0));
                }
            }
        }
        self.lines.drive(s.status(self.crystal) & s.pmc[27] != 0);
    }
    fn reset(&self, kind: ResetKind) {
        let mut s = self.state.lock();
        let mut init = Registers::default();
        if kind == ResetKind::Warm {
            init.sys[1] |= 3 << 8;
            init.sys[2] = s.sys[2];
            init.sys[36..].copy_from_slice(&s.sys[36..]);
        }
        *s = init;
        drop(s);
        self.out.lock().gates = None;
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        save_words(w, &s.pmc)?;
        save_words(w, &s.sys)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock();
        load_words(r, &mut s.pmc)?;
        load_words(r, &mut s.sys)?;
        drop(s);
        let mut out = self.out.lock();
        out.ratio = None;
        out.gates = None;
        Ok(())
    }
}

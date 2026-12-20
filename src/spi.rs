//! SPI master (Atmel-11100K §33), a word at a time on the shared bus.
//! CSAAT keeps the same slave selected until a different PCS or LASTXFER.
use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::Arc;
use rsemu_bus::spi::{ChipSelect, SpiBus, buses};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const ENABLED: u32 = 1 << 16;
const RDRF: u32 = 1;
const OVRES: u32 = 8;
const IDLE: u32 = 0xf0;
const READY: u32 = ENABLED | IDLE | 0x202;
const LAST: u32 = 1 << 24;
const RESET: [u32; 8] = [0, 0, IDLE, 0, 0, 0, 0, 0];

#[derive(Debug)]
pub(crate) struct Spi {
    lines: Lines,
    bus: Arc<SpiBus>,
    // MR, RDR, SR, IMR, CSR0-3
    regs: Mutex<[u32; 8]>,
}

impl Spi {
    fn transfer(&self, v: u32) {
        let r = *self.regs.lock();
        let mr = r[0];
        if r[2] & ENABLED == 0 || mr & 1 == 0 {
            return;
        }
        let variable = mr & 2 != 0;
        let pcs = ((if variable { v } else { mr }) >> 16) & 15;
        if pcs == 15 {
            return;
        }
        let (cs, npc, csr) = if mr & 4 != 0 {
            (pcs, pcs, r[4 + (pcs >> 2) as usize])
        } else {
            let cs = pcs.trailing_ones();
            (cs, 15 ^ (1 << cs), r[4 + cs as usize])
        };
        let bits = 8 + ((csr >> 4) & 15).min(8);
        let mask = (1 << bits) - 1;
        self.bus.select(Some(ChipSelect(cs as u8)));
        let incoming = if mr & 0x80 != 0 {
            v
        } else {
            self.bus.transfer(v & mask)
        };
        if csr & 8 == 0 || (variable && v & LAST != 0) {
            self.bus.select(None);
        }
        let mut r = self.regs.lock();
        if r[2] & RDRF != 0 {
            r[2] |= OVRES;
        }
        r[1] = incoming & mask | npc << 16;
        r[2] |= RDRF;
    }
}
impl Block for Spi {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.spi",
        "Serial Peripheral Interface master",
        &[PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "named SPI fabric",
        }],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 0x128)];
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let name = p.optional_str("bus")?.unwrap_or("spi");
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
            4 => r[0],
            8 => {
                if !debug {
                    r[2] &= !RDRF;
                }
                r[1]
            }
            0x10 => {
                let sr = r[2];
                if !debug {
                    r[2] &= !OVRES;
                }
                sr
            }
            0x1c => r[3],
            0x30..=0x3c => r[4 + (off as usize - 0x30) / 4],
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        match off {
            0 if v & 0x80 != 0 => self.reset(ResetKind::Bus),
            0 => {
                if v & 2 != 0 {
                    self.regs.lock()[2] = IDLE;
                } else if v & 1 != 0 {
                    self.regs.lock()[2] |= READY;
                }
                if v & (2 | LAST) != 0 {
                    self.bus.select(None);
                }
            }
            4 => {
                let mut r = self.regs.lock();
                r[0] = merge(r[0], v, m & 0xff0f_00b7);
            }
            0xc => self.transfer(v),
            0x14 => self.regs.lock()[3] |= v & 0x7ff,
            0x18 => self.regs.lock()[3] &= !v,
            0x30..=0x3c => {
                let mut r = self.regs.lock();
                let i = 4 + (off as usize - 0x30) / 4;
                r[i] = merge(r[i], v, m);
            }
            _ => {}
        }
    }
    fn refresh(&self) {
        let r = *self.regs.lock();
        self.lines.drive(r[2] & r[3] != 0);
    }
    fn reset(&self, _: ResetKind) {
        *self.regs.lock() = RESET;
        self.bus.select(None);
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        save_words(w, &*self.regs.lock())?;
        w.write_u8(self.bus.selected().map_or(255, |s| s.0))
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        load_words(r, &mut *self.regs.lock())?;
        let cs = r.read_u8()?;
        self.bus.restore_select((cs < 15).then_some(ChipSelect(cs)));
        Ok(())
    }
}

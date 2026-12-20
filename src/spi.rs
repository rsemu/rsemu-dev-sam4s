//! SPI master (Atmel-11100K §33) and its two PDC channels (§27).
//! Transfers complete synchronously. CSAAT keeps the same slave selected
//! until a different PCS or LASTXFER.
use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::sync::{Arc, Weak};
use rsemu_bus::spi::{ChipSelect, SpiBus, buses};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::Result;
use rsemu_core::machine::realize::BindCtx;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::space::{AddressSpace, MemAttrs, RequesterId};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::value::Width;

const MR: usize = 0;
const RDR: usize = 1;
const SR: usize = 2;
const IMR: usize = 3;

const ENABLED: u32 = 1 << 16;
const RDRF: u32 = 1;
const OVRES: u32 = 8;
const WDRBT: u32 = 1 << 5;
const PDC_FLAGS: u32 = 0xf0;
const READY: u32 = ENABLED | 0x202;
const LAST: u32 = 1 << 24;
const RESET: [u32; 8] = [0, 0, PDC_FLAGS, 0, 0, 0, 0, 0];
const RX: usize = 0;
const TX: usize = 2;
const PTSR: usize = 8;

#[derive(Debug, Default)]
struct Registers {
    // The four CSR registers follow MR, RDR, SR and IMR.
    spi: [u32; 8],
    // RPR, RCR, TPR, TCR, RNPR, RNCR, TNPR, TNCR, PTSR
    pdc: [u32; 9],
    pumping: bool,
}

impl Registers {
    fn receive(&mut self, word: u32) {
        if self.spi[SR] & RDRF != 0 {
            self.spi[SR] |= OVRES;
        }
        self.spi[RDR] = word;
        self.spi[SR] |= RDRF;
    }

    fn configure(&mut self, off: u32, v: u32, m: u32) {
        if off == 0x120 {
            // PTCR. Disable wins when both bits are set.
            self.pdc[PTSR] = (self.pdc[PTSR] | v) & !(v >> 1) & 0x101;
            return;
        }
        let i = (off as usize - 0x100) / 4;
        if i & 1 == 0 {
            self.pdc[i] = merge(self.pdc[i], v, m);
            return;
        }
        if m & 0xffff == 0 {
            return;
        }
        self.pdc[i] = merge(self.pdc[i], v, m) & 0xffff;
        let ch = i & 2;
        let end = 0x10 << (ch / 2);
        if self.pdc[i] != 0 {
            self.spi[SR] &= !(end | end << 2);
        } else if self.pdc[ch + 1] == 0 && self.pdc[ch + 5] == 0 {
            self.spi[SR] |= end | end << 2;
        }
    }

    fn reload(&mut self, ch: usize) {
        if self.pdc[ch + 1] == 0 && self.pdc[ch + 5] != 0 {
            self.pdc[ch] = core::mem::take(&mut self.pdc[ch + 4]);
            self.pdc[ch + 1] = core::mem::take(&mut self.pdc[ch + 5]);
        }
    }

    fn request(&mut self, ch: usize) -> bool {
        let enable = if ch == RX { 1 } else { 0x100 };
        if self.pdc[PTSR] & enable == 0 {
            return false;
        }
        self.reload(ch);
        self.pdc[ch + 1] != 0
    }

    fn advance(&mut self, ch: usize, width: Width) {
        self.pdc[ch] = self.pdc[ch].wrapping_add(width.bytes() as u32);
        self.pdc[ch + 1] = self.pdc[ch + 1].saturating_sub(1);
        if self.pdc[ch + 1] == 0 {
            let end = 0x10 << (ch / 2);
            self.spi[SR] |= end;
            self.reload(ch);
            if self.pdc[ch + 1] == 0 {
                self.spi[SR] |= end << 2;
            }
        }
    }

    // §33.7.3.6. Variable select reserves a word for the PCS and data fields.
    fn width(&self) -> Width {
        if self.spi[MR] & 2 != 0 {
            return Width::U32;
        }
        let (_, _, csr) = select(&self.spi, 0).unwrap_or_default();
        if csr & 0xf0 == 0 {
            Width::U8
        } else {
            Width::U16
        }
    }
}

fn select(r: &[u32; 8], v: u32) -> Option<(u32, u32, u32)> {
    let mr = r[MR];
    let pcs = ((if mr & 2 != 0 { v } else { mr }) >> 16) & 15;
    if pcs == 15 {
        return None;
    }
    Some(if mr & 4 != 0 {
        (pcs, pcs, r[4 + (pcs >> 2) as usize])
    } else {
        let cs = pcs.trailing_ones();
        (cs, 15 ^ (1 << cs), r[4 + cs as usize])
    })
}

#[derive(Debug)]
pub(crate) struct Spi {
    lines: Lines,
    bus: Arc<SpiBus>,
    regs: Mutex<Registers>,
    dma: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
}

impl Spi {
    fn exchange(&self, r: &[u32; 8], v: u32, more: bool) -> Option<u32> {
        let (cs, npc, csr) = select(r, v)?;
        let bits = 8 + ((csr >> 4) & 15).min(8);
        let mask = (1 << bits) - 1;
        self.bus.select(Some(ChipSelect(cs as u8)));
        let incoming = if r[MR] & 0x80 != 0 {
            v
        } else {
            self.bus.transfer(v & mask)
        };
        // Treat consecutive PDC words as back-to-back reloads (§33.7.3.9).
        if (csr & 8 == 0 && (!more || csr & 4 != 0)) || (r[MR] & 2 != 0 && v & LAST != 0) {
            self.bus.select(None);
        }
        Some(incoming & mask | npc << 16)
    }

    // Service receive first, including bytes from a CPU write to TDR.
    // Only the SAM4S4A's internal memory windows are DMA buffers. Never
    // recurse into MMIO. An inaccessible buffer leaves its request pending.
    fn pump(&self) {
        let Some((space, requester)) = self.dma.lock().clone() else {
            return;
        };
        let Some(space) = space.upgrade() else {
            return;
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        let mut r = self.regs.lock();
        if r.pumping {
            return;
        }
        r.pumping = true;
        while r.spi[SR] & ENABLED != 0 && r.spi[MR] & 1 != 0 {
            let width = r.width();
            if r.spi[SR] & RDRF != 0 {
                if r.request(RX) {
                    let addr = u64::from(r.pdc[RX]);
                    if !in_sram(addr, width) {
                        break;
                    }
                    let word = r.spi[RDR];
                    drop(r);
                    let result = space.write(addr, width, word.into(), attrs);
                    r = self.regs.lock();
                    if result.is_err() {
                        break;
                    }
                    r.spi[SR] &= !RDRF;
                    r.advance(RX, width);
                    continue;
                }
                if r.spi[MR] & WDRBT != 0 {
                    break;
                }
            }
            if !r.request(TX) {
                break;
            }
            let addr = u64::from(r.pdc[TX]);
            if !in_sram(addr, width) && !in_flash(addr, width) {
                break;
            }
            let more = (r.pdc[TX + 1] > 1 || r.pdc[TX + 5] != 0)
                && (r.spi[MR] & WDRBT == 0 || r.request(RX));
            let spi = r.spi;
            drop(r);
            let result = space
                .read(addr, width, attrs)
                .ok()
                .and_then(|v| self.exchange(&spi, v as u32, more));
            r = self.regs.lock();
            let Some(word) = result else { break };
            r.advance(TX, width);
            r.receive(word);
        }
        r.pumping = false;
    }
}

fn in_sram(addr: u64, width: Width) -> bool {
    addr >= 0x2000_0000 && addr + width.bytes() <= 0x2001_0000
}

fn in_flash(addr: u64, width: Width) -> bool {
    let end = addr + width.bytes();
    end <= 0x40000 || (addr >= 0x0040_0000 && end <= 0x0044_0000)
}

impl Block for Spi {
    const VERSION: u32 = 2;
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
            regs: Mutex::with_rank(
                LockRank::DEVICE,
                Registers {
                    spi: RESET,
                    ..Registers::default()
                },
            ),
            dma: Mutex::with_rank(LockRank::LEAF, None),
        }))
    }
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(space) = ctx.space() {
            *self.dma.lock() = Some((Arc::downgrade(space), ctx.requester()));
        }
        Ok(())
    }
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut r = self.regs.lock();
        match off {
            4 => r.spi[MR],
            8 => {
                let word = r.spi[RDR];
                if !debug && r.spi[SR] & RDRF != 0 {
                    r.spi[SR] &= !RDRF;
                    if r.pdc[PTSR] != 0 {
                        drop(r);
                        self.pump();
                    }
                }
                word
            }
            0x10 => {
                let sr = r.spi[SR];
                if !debug {
                    r.spi[SR] &= !OVRES;
                }
                sr
            }
            0x1c => r.spi[IMR],
            0x30..=0x3c => r.spi[4 + (off as usize - 0x30) / 4],
            0x100..=0x11c => r.pdc[(off as usize - 0x100) / 4],
            0x124 => r.pdc[PTSR],
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut r = self.regs.lock();
        match off {
            0 if v & 0x80 != 0 => {
                // SPI software reset leaves the PDC untouched (§33.8.1).
                r.spi = [0, 0, r.spi[SR] & PDC_FLAGS, 0, 0, 0, 0, 0];
                drop(r);
                self.bus.select(None);
                return;
            }
            0 => {
                if v & 2 != 0 {
                    r.spi[SR] &= PDC_FLAGS;
                } else if v & 1 != 0 {
                    r.spi[SR] |= READY;
                }
                if v & (2 | LAST) != 0 {
                    drop(r);
                    self.bus.select(None);
                    r = self.regs.lock();
                }
            }
            4 => r.spi[MR] = merge(r.spi[MR], v, m & 0xff0f_00b7),
            0xc => {
                if r.spi[SR] & ENABLED == 0 || r.spi[MR] & 1 == 0 {
                    return;
                }
                let spi = r.spi;
                drop(r);
                let Some(word) = self.exchange(&spi, v, false) else {
                    return;
                };
                r = self.regs.lock();
                r.receive(word);
            }
            0x14 => r.spi[IMR] |= v & 0x7ff,
            0x18 => r.spi[IMR] &= !v,
            0x30..=0x3c => {
                let i = 4 + (off as usize - 0x30) / 4;
                r.spi[i] = merge(r.spi[i], v, m);
            }
            0x100..=0x120 => r.configure(off, v, m),
            _ => {}
        }
        if r.pdc[PTSR] != 0 {
            drop(r);
            self.pump();
        }
    }
    fn refresh(&self) {
        let r = self.regs.lock().spi;
        self.lines.drive(r[SR] & r[IMR] != 0);
    }
    fn reset(&self, _: ResetKind) {
        *self.regs.lock() = Registers {
            spi: RESET,
            ..Registers::default()
        };
        self.bus.select(None);
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let (spi, pdc) = {
            let r = self.regs.lock();
            (r.spi, r.pdc)
        };
        save_words(w, &spi)?;
        w.write_u8(self.bus.selected().map_or(255, |s| s.0))?;
        save_words(w, &pdc)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = self.regs.lock();
        load_words(r, &mut state.spi)?;
        let cs = r.read_u8()?;
        load_words(r, &mut state.pdc)?;
        for i in [1, 3, 5, 7] {
            state.pdc[i] &= 0xffff;
        }
        state.pdc[PTSR] &= 0x101;
        drop(state);
        self.bus.restore_select((cs < 15).then_some(ChipSelect(cs)));
        Ok(())
    }
}

//! SAM4S4 single-plane flash, Atmel-11100K §§8.1, 20.4 and 20.5.
//! Writes hit a 512-byte latch. Reads and instruction fetches see only the
//! programmed array, shared by the boot alias and the physical map.

use crate::peripheral::{Block, Lines, class, load_words, merge, save_words};
use alloc::{sync::Arc, vec};
use rsemu_core::device::{DeviceClass, PropertySpec, ResetKind};
use rsemu_core::error::{BusError, Error, Result};
use rsemu_core::machine::validate::ClassSchema;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::space::{Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region, RegionRef};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};

const SIZE: u64 = 256 << 10;
const PAGE: u64 = 512;
const PAGES: u32 = (SIZE / PAGE) as u32;
const COMMAND_ERROR: u32 = 2;
const LOCK_ERROR: u32 = 4;
const FLASH_ERROR: u32 = 8;

#[derive(Debug)]
struct Buffer(Mutex<[u32; 128]>);
impl MemOps for Buffer {
    fn read(&self, _: u64, _: &mut [u8], _: MemAttrs) -> MemResult {
        Err(BusError::BadAccess)
    }
    fn write(&self, at: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug || !at.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        let word = src.try_into().map_err(|_| BusError::BadAccess)?;
        self.0.lock()[(at % PAGE) as usize / 4] = u32::from_le_bytes(word);
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct Regs {
    mode: u32,
    status: u32,
    locked: u32,
    result: u32,
    index: u32,
}
impl Default for Regs {
    fn default() -> Self {
        Self {
            mode: 0x0400_0000,
            status: 1,
            locked: 0,
            result: 0,
            index: 0,
        }
    }
}
impl Regs {
    fn result(self) -> u32 {
        match (self.result, self.index) {
            (1, 0) => 0, // FL_ID is implementation-specific.
            (1, 1 | 4) => SIZE as u32,
            (1, 2) => PAGE as u32,
            (1, 3) => 1,
            (1, 5) => 32,
            (1, 6..=37) => 8192,
            (2, 0) => self.locked,
            (3, 0) => 2, // configured for flash boot
            _ => 0,
        }
    }
}

#[derive(Debug)]
pub(crate) struct Eefc {
    lines: Lines,
    regs: Mutex<Regs>,
    array: Arc<RamStore>,
    latch: Arc<Buffer>,
    flash: RegionRef,
}

impl Eefc {
    fn erase(&self, r: &Regs, first: u32, count: u32) -> u32 {
        if first + count > PAGES {
            return COMMAND_ERROR;
        }
        if (first..first + count).any(|page| r.locked & (1 << (page / 16)) != 0) {
            return LOCK_ERROR;
        }
        self.array
            .fill(u64::from(first) * PAGE, u64::from(count) * PAGE, 0xff)
            .map_or(FLASH_ERROR, |_| 0)
    }
    fn program(&self, page: u32, erase: bool) -> u32 {
        let at = u64::from(page) * PAGE;
        let mut bytes = [0xff; PAGE as usize];
        if !erase && self.array.read_at(at, &mut bytes).is_err() {
            return FLASH_ERROR;
        }
        let latch = {
            let mut l = self.latch.0.lock();
            core::mem::replace(&mut *l, [u32::MAX; 128])
        };
        for (word, mask) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(latch) {
            for (byte, new) in word.iter_mut().zip(mask.to_le_bytes()) {
                *byte &= new;
            }
        }
        self.array.write_at(at, &bytes).map_or(FLASH_ERROR, |_| 0)
    }
    fn command(&self, r: &mut Regs, v: u32) -> u32 {
        let cmd = v & 0xff;
        let page = (v >> 8) & 0xffff;
        if v >> 24 != 0x5a {
            return COMMAND_ERROR;
        }
        r.result = 0;
        r.index = 0;
        match cmd {
            0 => r.result = 1,
            1..=4 if page < PAGES => {
                let bit = 1 << (page / 16);
                if r.locked & bit != 0 {
                    return LOCK_ERROR;
                }
                let status = self.program(page, cmd >= 3);
                if status == 0 && cmd & 1 == 0 {
                    r.locked |= bit;
                }
                return status;
            }
            5 => return self.erase(r, 0, PAGES),
            7 if page < PAGES => {
                let count = 4 << (page & 3);
                let first = page & !3;
                if (count == 4 && first >= 32)
                    || (count == 32 && first < 32)
                    || !first.is_multiple_of(count)
                {
                    return COMMAND_ERROR;
                }
                return self.erase(r, first, count);
            }
            8 if page < PAGES => r.locked |= 1 << (page / 16),
            9 if page < PAGES => r.locked &= !(1 << (page / 16)),
            10 => r.result = 2,
            13 => r.result = 3,
            17 if page < PAGES => {
                let (first, count) = match page {
                    0..=31 => (page & !15, 16),
                    32..=127 => (32, 96),
                    _ => (page & !127, 128),
                };
                return self.erase(r, first, count);
            }
            _ => return COMMAND_ERROR,
        }
        0
    }
}
impl Block for Eefc {
    const CLASS: &'static DeviceClass = &class::<Self>(
        "sam4s.eefc",
        "Enhanced embedded flash controller",
        &[PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "initial SAM4S4 flash image",
        }],
    );
    const MAP: &'static [(&'static str, u32, u32)] = &[("regs", 0, 16)];
    fn lines(&self) -> &Lines {
        &self.lines
    }
    fn new(props: &Props) -> Result<Arc<Self>> {
        let mut p = props.reader();
        let image = p
            .optional_media("image")?
            .map(rsemu_core::props::Media::to_bytes);
        p.finish()?;
        let array = Arc::new(RamStore::try_new(SIZE)?);
        array.fill(0, SIZE, 0xff)?;
        if let Some(image) = image {
            if image.len() as u64 > SIZE {
                return Err(Error::Property("SAM4S4 flash image exceeds 256 KiB".into()));
            }
            array.write_at(0, &image)?;
        }
        let latch = Arc::new(Buffer(Mutex::with_rank(LockRank::LEAF, [u32::MAX; 128])));
        let flash = Arc::new(Region::container(
            "flash",
            SIZE,
            vec![
                Mapping::new(Arc::new(Region::ram("array", array.clone())), 0)
                    .with_perms(Perms::RX),
                Mapping::new(Arc::new(Region::io("latch", SIZE, latch.clone())), 0)
                    .with_perms(Perms::WRITE),
            ],
        ));
        Ok(Arc::new(Self {
            lines: Lines::default(),
            regs: Mutex::with_rank(LockRank::DEVICE, Regs::default()),
            array,
            latch,
            flash,
        }))
    }
    fn schema(s: ClassSchema) -> ClassSchema {
        s.region("flash")
    }
    fn extra_region(&self, name: &str) -> Option<RegionRef> {
        (name == "flash").then(|| self.flash.clone())
    }
    fn read(&self, off: u32, _: u32, debug: bool) -> u32 {
        let mut r = self.regs.lock();
        match off {
            0 => r.mode,
            8 => {
                let v = r.status;
                if !debug {
                    r.status &= !(COMMAND_ERROR | LOCK_ERROR);
                }
                v
            }
            12 => {
                let v = r.result();
                if !debug {
                    r.index = r.index.saturating_add(1);
                }
                v
            }
            _ => 0,
        }
    }
    fn write(&self, off: u32, v: u32, m: u32) {
        let mut r = self.regs.lock();
        match off {
            0 => r.mode = merge(r.mode, v, m & 0x0501_0f01),
            4 => {
                let status = self.command(&mut r, v);
                r.status = 1 | status;
            }
            _ => {}
        }
    }
    fn reset(&self, _: ResetKind) {
        let mut r = self.regs.lock();
        *r = Regs {
            locked: r.locked,
            ..Regs::default()
        };
        self.latch.0.lock().fill(u32::MAX);
    }
    fn refresh(&self) {
        let enabled = self.regs.lock().mode & 1 != 0;
        self.lines.drive(enabled);
    }
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let r = *self.regs.lock();
        save_words(w, &[r.mode, r.status, r.locked, r.result, r.index])?;
        save_words(w, &*self.latch.0.lock())?;
        let mut bytes = vec![0; SIZE as usize];
        self.array.read_at(0, &mut bytes)?;
        w.write_bytes(&bytes)
    }
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut words = [0; 5];
        load_words(r, &mut words)?;
        let [mode, status, locked, result, index] = words;
        *self.regs.lock() = Regs {
            mode,
            status,
            locked,
            result,
            index,
        };
        load_words(r, &mut *self.latch.0.lock())?;
        let bytes = r.read_bytes()?;
        if bytes.len() as u64 != SIZE {
            return Err(Error::Property("incorrect SAM4S4 array size".into()));
        }
        self.array.write_at(0, bytes)?;
        Ok(())
    }
}

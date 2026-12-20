//! A single capacitive contact on a SAM4S PIO bank.
//!
//! Hold Space through the catalog's input hook, or post `[1]` to
//! [`channel`] and `[0]` to release. The Digital Bitbox port is named
//! `touch`. The host controls the electrode capacitance. The guest
//! drives both pads and measures the number of transfers in a burst.

use alloc::sync::Arc;
use core::any::Any;
use rsemu_core::error::{Error, Result};
use rsemu_core::host::input::{self, InputEvent, InputHook, Keysym};
use rsemu_core::hosts::{HostKind, HostObjects};
use rsemu_core::props::{Props, Reader};
use rsemu_core::record::{Channel, InputSink};
use rsemu_core::sync::{AtomicBool, Ordering};
use rsemu_core::wire::Drive;

/// Kind of the single-electrode QTouch host port.
pub const KIND: HostKind = HostKind::door("qtouch", |object: &Arc<dyn Any + Send + Sync>| {
    Some(Arc::clone(object).downcast::<Contact>().ok()?)
});

/// Get a port opened by the board, or `None` for an absent contact.
///
/// # Errors
///
/// Returns an error if another host object has this name.
pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Contact>>> {
    hosts.get(KIND, name)
}

/// The record/replay channel for a named contact. Each payload byte
/// sets its level. Zero releases and any other value presses the pad.
#[must_use]
pub fn channel(name: &str) -> Channel {
    Channel::new(KIND, name)
}

/// Host contact level. A processor reset leaves a held finger in place.
#[derive(Debug, Default)]
pub struct Contact(AtomicBool);

impl Contact {
    /// Whether the host is currently touching the electrode.
    #[must_use]
    pub fn down(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }
    pub(crate) fn set(&self, down: bool) {
        self.0.store(down, Ordering::Relaxed);
    }
}

impl InputSink for Contact {
    fn deliver(&self, payload: &[u8]) {
        if let Some(&last) = payload.last() {
            self.set(last != 0);
        }
    }
}

impl input::InputSink for Contact {
    fn deliver(&self, event: InputEvent) {
        if let InputEvent::Key { keysym, down } = event
            && keysym == Keysym::from_ascii(b' ')
        {
            self.set(down);
        }
    }
}

pub(crate) const HOOK: InputHook = InputHook::new("sam4s-qtouch", InputHook::BUTTONS, |hosts| {
    let name = hosts.names(KIND).into_iter().next()?;
    Some(get(hosts, &name).ok()??)
});

#[derive(Debug)]
pub(crate) struct Sensor {
    pub(crate) contact: Arc<Contact>,
    pub(crate) sns: u32,
    pub(crate) snsk: u32,
    idle: u32,
    held: u32,
}

#[derive(Debug, Default, Clone, Copy)]
pub(crate) struct Burst {
    pub(crate) charge: u32,
    pub(crate) armed: bool,
}

impl Sensor {
    pub(crate) fn new(props: &Props, p: &mut Reader<'_>, count: u64) -> Result<Option<Self>> {
        let Some(name) = p.optional_str("touch")? else {
            return Ok(None);
        };
        let sns = p.or_range("sns", 0u64, 0..=count - 1)?;
        let snsk = p.or_range("snsk", 1u64, 0..=count - 1)?;
        let idle = p.or_range("idle-cycles", 128u64, 2..=65535)?;
        let held = p.or_range("held-cycles", 96u64, 1..=idle - 1)?;
        if name.is_empty() {
            return Ok(None);
        }
        if sns == snsk {
            return Err(Error::Property("SNS and SNSK must be distinct pins".into()));
        }
        Ok(Some(Self {
            contact: props.host(KIND, name, Contact::default)?,
            sns: 1 << sns,
            snsk: 1 << snsk,
            idle: idle as u32,
            held: held as u32,
        }))
    }

    pub(crate) fn mask(&self) -> u32 {
        self.sns | self.snsk
    }

    pub(crate) fn threshold(&self) -> u32 {
        self.idle * self.held
    }

    // A simplified charge transfer model. SNS high charges the electrode
    // through Cs. Releasing SNS and pulling SNSK low transfers the charge
    // to Cs. Both pins low discharge it for the next burst. Floating both
    // pins between phases preserves the charge.
    pub(crate) fn drive(&self, burst: &mut Burst, sns: Drive, snsk: Drive) {
        match (sns, snsk) {
            (Drive::Low, Drive::Low) => *burst = Burst::default(),
            (Drive::High, Drive::HiZ) => burst.armed = true,
            (Drive::HiZ, Drive::HiZ) => {}
            (Drive::HiZ, Drive::Low) if burst.armed => {
                // Units of 1/(idle * held) of the digital threshold.
                // Changing contact mid-burst affects future transfers.
                let step = if self.contact.down() {
                    self.idle
                } else {
                    self.held
                };
                burst.charge = burst.charge.saturating_add(step).min(self.threshold());
                burst.armed = false;
            }
            _ => burst.armed = false,
        }
    }
}

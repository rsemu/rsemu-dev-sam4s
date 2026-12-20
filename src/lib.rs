//! Microchip SAM4S microcontrollers for rsemu.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

/// Package version recorded with machine snapshots.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(feature = "dev-sam4s")]
extern crate alloc;
#[cfg(feature = "dev-sam4s")]
mod eefc;
#[cfg(feature = "dev-sam4s")]
mod peripheral;
#[cfg(feature = "dev-sam4s")]
mod pio;
#[cfg(feature = "dev-sam4s")]
mod spi;
#[cfg(feature = "dev-sam4s")]
mod system;
#[cfg(feature = "dev-sam4s")]
pub mod touch;
#[cfg(feature = "dev-sam4s")]
mod twi;
#[cfg(feature = "dev-sam4s")]
mod udp;

/// The 48-pin SAM4S4A rev B in flash boot mode.
#[cfg(feature = "machine-sam4s4a")]
pub static SAM4S4A: rsemu_core::machine::CatalogEntry = rsemu_core::machine::CatalogEntry {
    name: "sam4s4a",
    summary: "ATSAM4S4A Cortex-M4 with 256 KiB of flash and 64 KiB of SRAM",
    media: &["firmware"],
    source: include_str!("../machines/sam4s4a.machine"),
};

/// Digital Bitbox with SPI EEPROM and microSD.
#[cfg(feature = "machine-bitbox01")]
pub static BITBOX01: rsemu_core::machine::CatalogEntry = rsemu_core::machine::CatalogEntry {
    name: "bitbox01",
    summary: "Digital Bitbox with ATSAM4S4A, SPI ATAES132A and microSD",
    media: &["firmware"],
    source: include_str!("../machines/bitbox01.machine"),
};

/// Digital Bitbox variant with the EEPROM on TWI0.
#[cfg(feature = "machine-bitbox01")]
pub static BITBOX01_I2C: rsemu_core::machine::CatalogEntry = rsemu_core::machine::CatalogEntry {
    name: "bitbox01-i2c",
    summary: "Digital Bitbox with ATSAM4S4A, I²C ATAES132A and microSD",
    media: &["firmware"],
    source: include_str!("../machines/bitbox01-i2c.machine"),
};

/// Sample the active-low status LED on either Digital Bitbox board.
///
/// `Some(true)` means PA16 is low. The LED is off when the pad is
/// released. Returns `None` if the board has no LED or PA16 net.
/// This observes the output wire even when the PIO sample clock is off.
#[cfg(feature = "machine-bitbox01")]
#[must_use]
pub fn bitbox01_led(machine: &rsemu_core::machine::Machine) -> Option<bool> {
    machine.device("led")?;
    let pioa = machine.device_index("pioa")?;
    let net = machine.nets().iter().find(|net| {
        net.sources()
            .iter()
            .any(|p| p.device == pioa && p.port == "out16")
    })?;
    Some(!net.wire().resolve_net().is_high())
}

/// Add this family to a machine catalog. Repeated calls are harmless.
///
/// # Errors
///
/// Returns an error if the catalog contains conflicting registrations.
#[cfg(feature = "dev-sam4s")]
pub fn register(catalog: &mut rsemu_core::machine::Catalog) -> rsemu_core::Result<()> {
    use alloc::sync::Arc;
    use peripheral::{Block, Unit};
    macro_rules! classes {
        ($c:ident, $($ty:ty),+ $(,)?) => {
            $c.add_classes(
                |r| { $(r.add(<$ty>::CLASS)?;)+ Ok(()) },
                |b| { $(b.bind(<$ty>::CLASS.name, |props| Ok(Arc::new(Unit::<$ty>::new(props)?)))?;)+ Ok(()) },
                alloc::vec![$(Unit::<$ty>::schema()),+],
            )?
        };
    }
    catalog.versioned_family("dev-sam4s", VERSION, |catalog| {
        classes!(
            catalog,
            system::System,
            eefc::Eefc,
            pio::Pio,
            spi::Spi,
            twi::Twi,
            udp::Udp
        );
        catalog.add_input_hook(touch::HOOK);
        catalog
            .migrations_mut()
            .register("sam4s.pio", 1, |r, out| {
                use rsemu_core::state::Source;
                out.extend_from_slice(r.take(r.remaining())?);
                // No accumulated charge, pending transfer or contact in v1.
                out.extend_from_slice(&[0; 6]);
                Ok(())
            })?;
        catalog
            .migrations_mut()
            .register("sam4s.spi", 1, |r, out| {
                use rsemu_core::state::Source;
                out.extend_from_slice(r.take(r.remaining())?);
                // Idle PDC channels with no buffers programmed.
                out.extend_from_slice(&[0; 9 * 4]);
                Ok(())
            })?;
        #[cfg(feature = "machine-sam4s4a")]
        {
            rsemu_cpu_arm::register(catalog)?;
            rsemu_bus::register(catalog)?;
            catalog.add_machine(&SAM4S4A)?;
        }
        #[cfg(feature = "machine-bitbox01")]
        {
            rsemu_dev_secure::register(catalog)?;
            rsemu_dev_storage::register(catalog)?;
            catalog.add_machine(&BITBOX01)?;
            catalog.add_machine(&BITBOX01_I2C)?;
        }
        Ok(())
    })
}

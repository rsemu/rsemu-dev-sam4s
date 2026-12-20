//! Synthetic Cortex-M4 firmware and register-level tests.
#![cfg(all(feature = "std", feature = "machine-sam4s4a"))]
use rsemu_core::{
    clock::GlobalTime,
    machine::{Catalog, Machine},
    space::MemAttrs,
    value::Width,
};

const PMC: u64 = 0x400e_0400;
const EEFC: u64 = 0x400e_0a00;
const PIO: u64 = 0x400e_0e00;
const RSTC: u64 = 0x400e_1400;
const FLASH: u64 = 0x0040_0000;

fn firmware() -> Vec<u8> {
    // LDR r0,[pc,#8]; MOVS r1,#42; STR r1,[r0]; B .
    [
        0x2001_0000u32,
        0x0040_0009,
        0x212a_4802,
        0xe7fe_6001,
        0,
        0x2000_0000,
    ]
    .into_iter()
    .flat_map(u32::to_le_bytes)
    .collect()
}
fn board() -> Machine {
    attached(|_| {})
}
fn attached(attach: impl FnOnce(&rsemu_core::hosts::HostObjects)) -> Machine {
    with_image(firmware(), attach)
}
fn with_image(image: Vec<u8>, attach: impl FnOnce(&rsemu_core::hosts::HostObjects)) -> Machine {
    let mut c = Catalog::new();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    let d = c.machine("sam4s4a").unwrap();
    let opts = c.build_options().with_media("firmware", image);
    attach(&opts.realize.hosts);
    rsemu_core::machine::build(d.name, d.source, c.registry(), &opts).unwrap()
}
fn read(m: &Machine, a: u64, attrs: MemAttrs) -> u32 {
    m.space("mem").unwrap().read(a, Width::U32, attrs).unwrap() as u32
}
fn peek(m: &Machine, a: u64) -> u32 {
    read(m, a, MemAttrs::DEBUG)
}
fn get(m: &Machine, a: u64) -> u32 {
    read(m, a, MemAttrs::DEFAULT)
}
fn put(m: &Machine, a: u64, v: u32) {
    m.space("mem")
        .unwrap()
        .write(a, Width::U32, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}
fn run(m: &mut Machine) {
    m.step_until(m.now().saturating_add(GlobalTime::from_nanos(25_000)))
        .unwrap();
}
fn roundtrip(m: &mut Machine, mutate: impl FnOnce(&Machine)) {
    let hash = m.state_hash().unwrap();
    let snapshot = m.save().unwrap();
    mutate(m);
    assert_ne!(hash, m.state_hash().unwrap());
    m.load(&snapshot).unwrap();
    assert_eq!(hash, m.state_hash().unwrap());
}
#[test]
fn thumb_boots_at_flash_and_executes_again_after_reset() {
    let mut m = board();
    assert_eq!(peek(&m, 0), 0x2001_0000);
    assert_eq!(peek(&m, FLASH + 4), 0x0040_0009);
    assert_eq!(peek(&m, 0x400e_0740), 0x288b_09e1);
    run(&mut m);
    assert_eq!(peek(&m, 0x2000_0000), 42);
    put(&m, 0x2000_0000, 0);
    put(&m, RSTC + 0x90, 99);
    put(&m, RSTC, 5);
    run(&mut m);
    assert_eq!(peek(&m, 0x2000_0000), 0);
    put(&m, RSTC, 0xa500_0005);
    run(&mut m);
    run(&mut m);
    assert_eq!(peek(&m, RSTC + 4) & 0x700, 0x300);
    assert_eq!(peek(&m, RSTC + 0x90), 99);
    assert_eq!(peek(&m, 0x2000_0000), 42);
}
#[test]
fn oscillator_pll_and_watchdog_write_once() {
    let mut m = board();
    assert_eq!(peek(&m, PMC + 0x68), 0x30008);
    put(&m, PMC + 0x20, 1);
    assert_eq!(peek(&m, PMC + 0x20), 8);
    put(&m, PMC + 0x20, 0x0137_0009);
    assert_eq!(peek(&m, PMC + 0x68) & 1, 1);
    put(&m, PMC + 0x28, 0x2009_3f01);
    assert_eq!(peek(&m, PMC + 0x68) & 2, 2);
    put(&m, PMC + 0x30, 2);
    run(&mut m);
    let domain = m.device("cpu").unwrap().domain().unwrap();
    assert_eq!(
        m.clocks().domain_frequency(domain).unwrap(),
        rsemu_core::clock::Rational::new(120_000_000, 1).unwrap()
    );
    put(&m, RSTC + 0x54, 0x8000);
    put(&m, RSTC + 0x54, 0);
    assert_eq!(peek(&m, RSTC + 0x54), 0x8000);
    roundtrip(&mut m, |m| put(m, PMC + 0x30, 1));
}
#[test]
fn pio_output_interrupt_pulls_and_frozen_input() {
    let mut m = board();
    let pin = 1 << 7;
    put(&m, PMC + 0x10, 1 << 11);
    put(&m, PIO + 0x30, pin);
    put(&m, PIO + 0x10, pin);
    put(&m, PIO + 0x40, pin);
    put(&m, PIO + 0x34, pin);
    assert_eq!(peek(&m, PIO + 0x3c) & pin, 0);
    assert_eq!(peek(&m, PIO + 0x4c) & pin, pin);
    roundtrip(&mut m, |m| {
        get(m, PIO + 0x4c);
    });
    assert_eq!(get(&m, PIO + 0x4c) & pin, pin);
    assert_eq!(get(&m, PIO + 0x4c) & pin, 0);
    put(&m, PMC + 0x14, 1 << 11);
    put(&m, PIO + 0x30, pin);
    assert_eq!(peek(&m, PIO + 0x3c) & pin, 0);
    put(&m, PMC + 0x10, 1 << 11);
    assert_eq!(peek(&m, PIO + 0x3c) & pin, pin);
    put(&m, PIO + 0x14, pin);
    put(&m, PIO + 0x94, pin);
    assert_eq!(peek(&m, PIO + 0x98) & pin, pin);
    put(&m, PIO + 0x60, pin);
    put(&m, PIO + 0x94, pin);
    assert_eq!(peek(&m, PIO + 0x98) & pin, 0);
}
#[test]
fn latch_descriptor_program_and_sector_erase_are_snapshotted() {
    let mut m = board();
    let addr = FLASH + 0x4000;
    put(&m, EEFC + 4, 0x5a00_0000);
    get(&m, EEFC + 12);
    assert_eq!(peek(&m, EEFC + 12), 256 << 10);
    assert_eq!(get(&m, EEFC + 12), 256 << 10);
    assert_eq!(get(&m, EEFC + 12), 512);
    put(&m, addr, 0xdead_beef);
    assert_eq!(peek(&m, addr), u32::MAX);
    put(&m, EEFC + 4, 0x2001);
    assert_eq!(peek(&m, EEFC + 8), 3);
    assert_eq!(get(&m, EEFC + 8), 3);
    assert_eq!(get(&m, EEFC + 8), 1);
    roundtrip(&mut m, |m| put(m, EEFC + 4, 0x5a00_2001));
    put(&m, EEFC + 4, 0x5a00_2001);
    assert_eq!(peek(&m, addr), 0xdead_beef);
    assert_eq!(peek(&m, 0x4000), 0xdead_beef);
    put(&m, EEFC + 4, 0x5a00_2008);
    put(&m, EEFC + 4, 0x5a00_2011);
    assert_eq!(get(&m, EEFC + 8), 5);
    put(&m, EEFC + 4, 0x5a00_2009);
    roundtrip(&mut m, |m| put(m, EEFC + 4, 0x5a00_2011));
    assert_eq!(peek(&m, addr), 0xdead_beef);
    put(&m, EEFC + 4, 0x5a00_2011);
    assert_eq!(peek(&m, addr), u32::MAX);
    assert_eq!(peek(&m, FLASH), 0x2001_0000);
}

use rsemu_bus::{i2c, spi};
use std::sync::{Arc, Mutex};

#[derive(Debug)]
struct Inverter;
impl spi::SpiSlave for Inverter {
    fn format(&self) -> spi::Format {
        spi::Format::default()
    }
    fn select(&self, _: bool) {}
    fn transfer(&self, word: u32) -> u32 {
        !word
    }
}

const SPI: u64 = 0x4000_8000;
const TWI: u64 = 0x4001_8000;

fn spi_irq(m: &Machine) -> bool {
    let spi = m.device_index("spi").unwrap();
    m.nets()
        .iter()
        .find(|net| {
            net.sources()
                .iter()
                .any(|p| p.device == spi && p.port == "irq")
        })
        .unwrap()
        .wire()
        .resolve_net()
        .is_high()
}

#[test]
fn spi_irq_follows_data_ready_across_gating_reset_and_restore() {
    let mut m = board();
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0xd0081); // Local loopback.
    put(&m, SPI, 1);
    put(&m, SPI + 0x14, 1);
    assert!(!spi_irq(&m));
    put(&m, SPI + 12, 0x6d);
    assert!(spi_irq(&m));
    put(&m, PMC + 0x14, 1 << 21);
    assert!(!spi_irq(&m));
    put(&m, PMC + 0x10, 1 << 21);
    assert!(spi_irq(&m));
    roundtrip(&mut m, |m| {
        assert_eq!(get(m, SPI + 8), 0xd006d);
        assert!(!spi_irq(m));
    });
    assert!(spi_irq(&m));
    m.reset(rsemu_core::device::ResetKind::Warm);
    assert!(!spi_irq(&m));
}

#[test]
fn spi_drives_fixed_and_variable_select_and_holds_it_across_restore() {
    let mut bus = None;
    let mut m = attached(|hosts| {
        let link = spi::buses::open(hosts, "spi").unwrap();
        link.attach(spi::ChipSelect(1), Arc::new(Inverter)).unwrap();
        bus = Some(link);
    });
    let bus = bus.unwrap();
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0xd0001);
    put(&m, SPI + 0x34, 0x10a);
    put(&m, SPI, 1);
    put(&m, SPI + 12, 0x6d);
    assert_eq!(peek(&m, SPI + 8), 0xd0092);
    assert_eq!(bus.selected(), Some(spi::ChipSelect(1)));
    roundtrip(&mut m, |m| put(m, SPI, 1 << 24));
    assert_eq!(bus.selected(), Some(spi::ChipSelect(1)));
    assert_eq!(peek(&m, SPI + 16) & 1, 1);
    assert_eq!(get(&m, SPI + 8), 0xd0092);
    assert_eq!(peek(&m, SPI + 16) & 1, 0);
    put(&m, SPI + 4, 0x23);
    put(&m, SPI + 12, 0x010d_0033);
    assert_eq!(get(&m, SPI + 8), 0xd00cc);
    assert_eq!(bus.selected(), None);
}

#[derive(Debug, Default)]
struct Sensor {
    writes: Mutex<Vec<u8>>,
    responses: Mutex<Vec<i2c::Ack>>,
}
impl i2c::I2cSlave for Sensor {
    fn address(&self, a: i2c::Address, _: i2c::Direction) -> i2c::Ack {
        if a == i2c::Address::Seven(0x3c) {
            i2c::Ack::Ack
        } else {
            i2c::Ack::Nack
        }
    }
    fn write(&self, b: u8) -> i2c::Ack {
        self.writes.lock().unwrap().push(b);
        i2c::Ack::Ack
    }
    fn read(&self) -> u8 {
        0xa0 + self.responses.lock().unwrap().len() as u8
    }
    fn read_ack(&self, ack: i2c::Ack) {
        self.responses.lock().unwrap().push(ack);
    }
    fn stop(&self) {}
}

#[test]
fn twi_holds_an_open_transaction_and_reads_a_multi_byte_sensor_register() {
    let sensor = Arc::new(Sensor::default());
    let mut m = attached(|hosts| {
        i2c::buses::open(hosts, "twi0")
            .unwrap()
            .attach(sensor.clone())
            .unwrap()
    });
    put(&m, PMC + 0x10, 1 << 19);
    put(&m, TWI, 4);
    put(&m, TWI + 4, 0x3c0000);
    put(&m, TWI + 0x34, 0x99);
    roundtrip(&mut m, |m| put(m, TWI, 2));
    put(&m, TWI + 0x34, 0x77);
    put(&m, TWI, 2);
    put(&m, TWI + 4, 0x3c1200);
    put(&m, TWI + 0xc, 0x1234);
    put(&m, TWI, 1);
    assert_eq!(*sensor.writes.lock().unwrap(), [0x99, 0x77, 0x12, 0x34]);
    assert_eq!(peek(&m, TWI + 0x30), 0xa0);
    assert_eq!(get(&m, TWI + 0x30), 0xa0);
    assert_eq!(get(&m, TWI + 0x30), 0xa1);
    put(&m, TWI, 2);
    assert_eq!(get(&m, TWI + 0x30), 0xa2);
    assert_eq!(
        *sensor.responses.lock().unwrap(),
        [i2c::Ack::Ack, i2c::Ack::Ack, i2c::Ack::Nack]
    );
    assert_eq!(get(&m, TWI + 0x20) & 3, 1);
    put(&m, TWI + 4, 0x3d1000);
    put(&m, TWI, 3);
    assert_eq!(peek(&m, TWI + 0x20) & 0x101, 0x101);
    assert_eq!(get(&m, TWI + 0x20) & 0x101, 0x101);
    assert_eq!(get(&m, TWI + 0x20) & 0x101, 1);
}

use rsemu_bus::usb::{self, Completion, DeviceAddress, SetupPacket, Status, UsbBus};
const UDP: u64 = 0x4003_4000;
const CSR: u64 = UDP + 0x30;
const FDR: u64 = UDP + 0x50;

fn usb_board() -> (Machine, Arc<UsbBus>) {
    let mut bus = None;
    let m = attached(|hosts| bus = Some(usb::buses::open(hosts, "usb", 1).unwrap()));
    let bus = bus.unwrap();
    put(&m, UDP + 0x74, 0x200);
    assert!(!bus.connected(0));
    put(&m, PMC + 0x100, 4);
    assert_eq!(peek(&m, UDP + 0x74), 0x100);
    put(&m, UDP + 0x74, 0x200);
    assert!(bus.connected(0));
    put(&m, PMC, 0x80);
    bus.reset_port(0);
    bus.set_enabled(0, true);
    (m, bus)
}
#[test]
fn usb_control_setup_reply_address_and_disconnect() {
    let (mut m, bus) = usb_board();
    assert_eq!(peek(&m, UDP + 0x1c), 0x1000);
    put(&m, UDP + 0x14, 0xffff);
    assert_eq!(peek(&m, UDP + 0x18), 0x1000);
    put(&m, UDP + 0x20, 0x1000);
    put(&m, UDP + 0x10, 0x801);
    bus.start_of_frame(85);
    assert_eq!(peek(&m, UDP), 0x20055);
    assert_eq!(peek(&m, UDP + 0x1c), 0x800);
    put(&m, UDP + 0x20, 0x800);
    let a = DeviceAddress::DEFAULT;
    let setup = SetupPacket::decode(&[0x80, 6, 0, 1, 0, 0, 4, 0]);
    assert_eq!(bus.setup(a, 0, setup), Status::Ack);
    assert_eq!(peek(&m, UDP + 0x1c), 1);
    assert_eq!(peek(&m, CSR) >> 16, 8);
    assert_eq!(peek(&m, FDR), 0x80);
    roundtrip(&mut m, |m| {
        get(m, FDR);
    });
    for b in setup.encode() {
        assert_eq!(get(&m, FDR), u32::from(b));
    }
    put(&m, CSR, 0x8080);
    assert_eq!(peek(&m, UDP + 0x1c), 0);
    let mut dst = [0; 4];
    assert_eq!(bus.read(a, 0, &mut dst), Completion::nak());
    for b in [18, 1, 0, 2] {
        put(&m, FDR, b);
    }
    put(&m, CSR, 0x8090);
    assert_eq!(bus.peek(a, 0, &mut dst), Completion::ack(4));
    roundtrip(&mut m, |_| {
        assert_eq!(bus.read(a, 0, &mut dst), Completion::ack(4));
    });
    assert_eq!(bus.read(a, 0, &mut dst), Completion::ack(4));
    assert_eq!(dst, [18, 1, 0, 2]);
    assert_eq!(peek(&m, CSR) & 0x11, 1);
    put(&m, CSR, 0x8000);
    assert_eq!(bus.write(a, 0, &[]), Completion::ack(0));
    put(&m, CSR, 0x8000);
    put(&m, UDP + 8, 0x105);
    put(&m, UDP + 4, 1);
    put(&m, UDP + 4, 2);
    assert_eq!(bus.setup(a, 0, setup), Status::NoDevice);
    assert_eq!(bus.setup(DeviceAddress(5), 0, setup), Status::Ack);
    put(&m, UDP + 0x74, 0x100);
    assert!(!bus.connected(0));
}

#[test]
fn usb_bulk_uses_two_banks_and_honors_stall_and_transceiver_clock() {
    let (mut m, bus) = usb_board();
    let a = DeviceAddress::DEFAULT;
    put(&m, CSR + 4, 0x8200);
    assert_eq!(bus.write(a, 1, b"AB"), Completion::ack(2));
    assert_eq!(bus.write(a, 1, b"C"), Completion::ack(1));
    assert_eq!(bus.write(a, 1, b"D"), Completion::nak());
    assert_eq!(peek(&m, CSR + 4) & 0x07ff_0042, 0x20042);
    assert_eq!(get(&m, FDR + 4), 65);
    roundtrip(&mut m, |m| {
        get(m, FDR + 4);
    });
    assert_eq!(get(&m, FDR + 4), 66);
    put(&m, CSR + 4, 0x8240);
    assert_eq!(peek(&m, CSR + 4) & 0x07ff_0042, 0x10040);
    assert_eq!(get(&m, FDR + 4), 67);
    put(&m, CSR + 4, 0x8220);
    assert_eq!(bus.write(a, 1, b"D"), Completion::stall());
    assert_eq!(peek(&m, CSR + 4) & 8, 8);
    put(&m, CSR + 8, 0x8600);
    put(&m, FDR + 8, 0x91);
    put(&m, CSR + 8, 0x8610);
    put(&m, FDR + 8, 0x92);
    let mut dst = [0];
    put(&m, PMC + 4, 0x80);
    assert_eq!(bus.read(a, 2, &mut dst), Completion::nak());
    put(&m, PMC, 0x80);
    assert_eq!(bus.read(a, 2, &mut dst), Completion::ack(1));
    assert_eq!(dst, [0x91]);
    put(&m, CSR + 8, 0x8610);
    assert_eq!(bus.read(a, 2, &mut dst), Completion::ack(1));
    assert_eq!(dst, [0x92]);
}

#[test]
fn usb_reset_wakes_a_thumb_guest_on_irq34() {
    let mut image = vec![0u8; 0x130];
    // Initial stack, reset vector and IRQ 34 vector.
    image[..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0040_0101u32.to_le_bytes());
    image[0xc8..0xcc].copy_from_slice(&0x0040_0121u32.to_le_bytes());
    // Enable IRQ 34 in NVIC_ISER1, wait for an interrupt, then park.
    for (i, v) in [0x2104_4802u32, 0xbf30_6001, 0xbf00_e7fe, 0xe000_e104]
        .iter()
        .enumerate()
    {
        image[0x100 + i * 4..0x104 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    // The handler stores 123 in SRAM and parks.
    for (i, v) in [0x217b_4802u32, 0xe7fe_6001, 0, 0x2000_0000]
        .iter()
        .enumerate()
    {
        image[0x120 + i * 4..0x124 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    let mut bus = None;
    let mut m = with_image(image, |hosts| {
        bus = Some(usb::buses::open(hosts, "usb", 1).unwrap())
    });
    put(&m, PMC + 0x100, 4);
    put(&m, PMC, 0x80);
    put(&m, UDP + 0x74, 0x200);
    run(&mut m);
    assert_eq!(peek(&m, 0x2000_0000), 0);
    bus.unwrap().reset_port(0);
    run(&mut m);
    assert_eq!(peek(&m, 0x2000_0000), 123);
}

#[cfg(feature = "machine-bitbox01")]
mod bitbox01 {
    use super::*;

    fn boot(name: &str, size: &str) -> Machine {
        let mut c = Catalog::new();
        rsemu_dev_sam4s::register(&mut c).unwrap();
        let d = c.machine(name).unwrap();
        let opts = c
            .build_options()
            .with_media("firmware", firmware())
            .with_param("sd-size", size);
        let mut m = rsemu_core::machine::build(d.name, d.source, c.registry(), &opts).unwrap();
        run(&mut m);
        assert_eq!(peek(&m, 0x2000_0000), 42);
        put(&m, PMC + 0x10, 1 << 21 | 1 << 19);
        put(&m, SPI + 0x30, 0x10a);
        put(&m, SPI + 0x34, 0x10a);
        put(&m, SPI, 1);
        m
    }

    #[test]
    fn led_follows_the_pad_even_when_pio_sampling_is_stopped() {
        use rsemu_dev_sam4s::bitbox01_led;
        const LED: u32 = 1 << 16;
        assert_eq!(bitbox01_led(&board()), None);
        for name in ["bitbox01", "bitbox01-i2c"] {
            let mut m = boot(name, "0");
            assert_eq!(bitbox01_led(&m), Some(false));
            put(&m, PIO + 0x60, LED); // Disable the internal pull-up.
            assert_eq!(bitbox01_led(&m), Some(false));
            put(&m, PIO + 0x10, LED); // Enable output. ODSR resets low.
            assert_eq!(bitbox01_led(&m), Some(true));
            put(&m, PIO + 0xa0, LED); // Enable direct ODSR writes.
            put(&m, PIO + 0x38, LED);
            assert_eq!(bitbox01_led(&m), Some(false));
            put(&m, PIO + 0x38, 0);
            assert_eq!(bitbox01_led(&m), Some(true));
            assert_eq!(peek(&m, PIO + 0x3c) & LED, LED, "PDSR is clock-gated");
            roundtrip(&mut m, |m| {
                put(m, PIO + 0x30, LED);
                assert_eq!(bitbox01_led(m), Some(false));
            });
            assert_eq!(bitbox01_led(&m), Some(true));
            put(&m, PIO + 0x50, LED); // Open drain.
            put(&m, PIO + 0x30, LED); // Released.
            assert_eq!(bitbox01_led(&m), Some(false));
            put(&m, PIO + 0x34, LED);
            assert_eq!(bitbox01_led(&m), Some(true));
            put(&m, PIO + 0x14, LED); // Switch back to input.
            assert_eq!(bitbox01_led(&m), Some(false));
            put(&m, PIO + 0x10, LED);
            assert_eq!(bitbox01_led(&m), Some(true));
            m.reset(rsemu_core::device::ResetKind::Cold);
            assert_eq!(bitbox01_led(&m), Some(false));
        }
    }

    #[test]
    fn synthetic_guest_asserts_the_active_high_led_signal_on_a_board_extension() {
        let mut c = Catalog::new();
        rsemu_dev_sam4s::register(&mut c).unwrap();
        // Test-only probe. No extra input connection on the stock boards.
        let source = r#"
            include "bitbox01.machine"
            machine "probe" extends "bitbox01" {
                wire led.out -> piob.in0
            }"#;
        // LDR r0,=PIOA; MOVS r1,#1; LSLS r1,#16; STR r1,[r0,#16]; B .
        let image: Vec<u8> = [
            0x2001_0000u32,
            0x0040_0009,
            0x2101_4802,
            0x6101_0409,
            0xe7fe,
            PIO as u32,
        ]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect();
        let opts = c.build_options().with_media("firmware", image);
        let mut m = rsemu_core::machine::build("probe", source, c.registry(), &opts).unwrap();
        const PIOB: u64 = 0x400e_1000;
        put(&m, PMC + 0x10, 1 << 12);
        assert_eq!(peek(&m, PIOB + 0x3c) & 1, 0);
        run(&mut m);
        assert_eq!(peek(&m, PIOB + 0x3c) & 1, 1);
        assert_eq!(rsemu_dev_sam4s::bitbox01_led(&m), Some(true));
        put(&m, PIO + 0x30, 1 << 16);
        assert_eq!(peek(&m, PIOB + 0x3c) & 1, 0);
    }

    fn spi(m: &Machine, cs: u32, request: &[u8]) -> u8 {
        put(m, SPI + 4, ((15 ^ (1 << cs)) << 16) | 1);
        let mut byte = 0;
        for b in request {
            put(m, SPI + 12, u32::from(*b));
            byte = get(m, SPI + 8) as u8;
        }
        put(m, SPI, 1 << 24);
        byte
    }

    fn cmd0(m: &Machine, cs: u32) -> u8 {
        spi(m, cs, &[0x40, 0, 0, 0, 0, 0x95, 0xff, 0xff])
    }

    #[test]
    fn spi_eeprom_and_card_have_independent_chip_selects() {
        let m = boot("bitbox01", "8M");
        spi(&m, 0, &[6]);
        spi(&m, 0, &[2, 0, 0x44, 0x37]);
        assert_eq!(cmd0(&m, 1), 1);
        assert_eq!(spi(&m, 0, &[3, 0, 0x44, 0xff]), 0x37);
        let empty = boot("bitbox01", "0");
        assert_eq!(cmd0(&empty, 1), 0xff);
    }

    #[test]
    fn twi_eeprom_leaves_first_select_for_card() {
        let m = boot("bitbox01-i2c", "8M");
        put(&m, TWI, 4);
        put(&m, TWI + 4, 0x500200);
        put(&m, TWI + 0xc, 0x203);
        put(&m, TWI + 0x34, 0x43);
        put(&m, TWI, 2);
        assert_eq!(cmd0(&m, 0), 1);
        put(&m, TWI + 4, 0x501200);
        put(&m, TWI, 3);
        assert_eq!(get(&m, TWI + 0x30), 0x43);
    }

    fn block_transfer(m: &Machine, bytes: &[u8]) -> Vec<u8> {
        let mem = m.space("mem").unwrap();
        mem.write_bytes(SRC, bytes, MemAttrs::DEFAULT).unwrap();
        put(m, PDC + 0x20, 0x202);
        buffers(m, SRC, DST, bytes.len() as u32);
        put(m, PDC + 0x20, 0x101);
        assert_eq!(get(m, SPI + 0x10) & 0xf9, 0xf0);
        let mut rx = vec![0; bytes.len()];
        mem.read_bytes(DST, &mut rx, MemAttrs::DEFAULT).unwrap();
        rx
    }

    #[test]
    fn pdc_writes_and_reads_a_synthetic_sector_on_both_spi_layouts() {
        for (name, cs) in [("bitbox01", 1), ("bitbox01-i2c", 0)] {
            let m = boot(name, "8M");
            assert_eq!(cmd0(&m, cs), 1);
            assert_eq!(spi(&m, cs, &[0x48, 0, 0, 1, 0xaa, 0x87, 255, 255]), 1);
            assert_eq!(spi(&m, cs, &[0x77, 0, 0, 0, 0, 1, 255, 255]), 1);
            assert_eq!(spi(&m, cs, &[0x69, 0x40, 0, 0, 0, 1, 255, 255]), 0);

            // CMD24, then the token and one block. CSAAT retains selection
            // between the command and data descriptors.
            let response = block_transfer(&m, &[0x58, 0, 0, 0, 0, 1, 255, 255]);
            assert_eq!(response[7], 0);
            let mut write = vec![0xfe];
            write.extend((0..512).map(|i| (i ^ (i >> 3)) as u8));
            write.extend([255; 4]); // CRC off, data response and busy.
            assert_eq!(block_transfer(&m, &write)[515] & 0x1f, 5);
            put(&m, SPI, 1 << 24);

            let response = block_transfer(&m, &[0x51, 0, 0, 0, 0, 1, 255, 255]); // CMD17
            assert_eq!(response[7], 0);
            let read = block_transfer(&m, &[255; 516]);
            assert_eq!(read[..2], [0xff, 0xfe]); // One filler byte before the token.
            assert_eq!(read[2..514], write[1..513]);
            put(&m, SPI, 1 << 24);
        }
    }
}

const PDC: u64 = SPI + 0x100;
const SRC: u64 = 0x2000_0100;
const DST: u64 = 0x2000_0800;

fn buffers(m: &Machine, tx: u64, rx: u64, count: u32) {
    put(m, PDC, rx as u32);
    put(m, PDC + 4, count);
    put(m, PDC + 8, tx as u32);
    put(m, PDC + 12, count);
}

#[test]
fn spi_pdc_chains_buffers_and_finishes_with_interrupt() {
    let mut m = board();
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0xd0081); // Local loopback, CS1.
    put(&m, SRC, 0x44332211);
    buffers(&m, SRC, DST, 2);
    put(&m, PDC + 0x10, DST as u32 + 8);
    put(&m, PDC + 0x14, 2);
    put(&m, PDC + 0x18, SRC as u32 + 2);
    put(&m, PDC + 0x1c, 0xffff_0002);
    assert_eq!(peek(&m, PDC + 0x1c), 2);
    put(&m, SPI + 0x14, 0xf0);
    assert_eq!(get(&m, SPI + 16) & 0xf0, 0);
    put(&m, PDC + 0x20, 0x303); // Disable wins.
    assert_eq!(get(&m, PDC + 0x24), 0);
    put(&m, PDC + 0x20, 0x101);
    assert_eq!(get(&m, PDC + 0x24), 0x101);
    assert!(!spi_irq(&m));
    assert_eq!(peek(&m, DST), 0);
    roundtrip(&mut m, |m| put(m, SPI, 1));
    put(&m, SPI, 1);
    assert_eq!(peek(&m, DST), 0x2211);
    assert_eq!(peek(&m, DST + 8), 0x4433);
    assert_eq!(peek(&m, PDC), DST as u32 + 10);
    assert_eq!(peek(&m, PDC + 8), SRC as u32 + 4);
    for offset in [4, 12, 16, 20, 24, 28] {
        assert_eq!(peek(&m, PDC + offset), 0);
    }
    assert!(spi_irq(&m));
    assert_eq!(get(&m, SPI + 16) & 0xf9, 0xf0); // All complete, no overrun.
    put(&m, PDC + 0x20, 0x202);
    buffers(&m, SRC, DST, 1);
    assert!(!spi_irq(&m));
}

#[test]
fn spi_pdc_receive_honors_wait_for_read_and_can_resume_after_restore() {
    let mut m = board();
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0xd00a1); // Loopback with WDRBT.
    put(&m, SPI, 1);
    put(&m, SRC, 0x44332211);
    buffers(&m, SRC, DST, 1);
    put(&m, PDC + 0x18, SRC as u32 + 1);
    put(&m, PDC + 0x1c, 2);
    put(&m, PDC + 0x20, 0x100); // No receive channel yet.
    assert_eq!(get(&m, PDC + 12), 2);
    assert_eq!(get(&m, SPI + 16) & 0xa0, 0x20); // ENDTX without TXBUFE.
    assert_eq!(peek(&m, SPI + 8), 0xd0011); // Debug read leaves TX stalled.
    assert_eq!(get(&m, PDC + 12), 2);
    assert_eq!(get(&m, SPI + 8), 0xd0011);
    assert_eq!(get(&m, PDC + 12), 1);
    put(&m, PDC + 4, 2);
    roundtrip(&mut m, |m| put(m, PDC + 0x20, 1));
    put(&m, PDC + 0x20, 1);
    assert_eq!(peek(&m, DST), 0x3322);
    assert_eq!(get(&m, SPI + 16) & 0xf9, 0xf0);
    // No dummy TX words when only a receive descriptor is available.
    put(&m, PDC + 4, 1);
    assert_eq!(get(&m, PDC + 4), 1);
    put(&m, SPI + 12, 0x44);
    assert_eq!(peek(&m, DST), 0x443322);
}

#[test]
fn spi_pdc_fixed_halfwords_variable_words_and_flash_alias() {
    let m = board();
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0xd0081);
    put(&m, SPI + 0x34, 0x40); // 12-bit data in halfwords.
    put(&m, SPI, 1);
    put(&m, SRC, 0xf123_f456);
    buffers(&m, SRC, DST, 2);
    put(&m, PDC + 0x20, 0x101);
    assert_eq!(peek(&m, DST), 0x0123_0456);
    assert_eq!(get(&m, PDC + 8), SRC as u32 + 4);
    put(&m, PDC + 0x20, 0x202);
    put(&m, SPI + 4, 0x83); // Variable chip select, local loopback.
    put(&m, SRC, 0x010d_f456);
    put(&m, SRC + 4, 0x010e_f123);
    buffers(&m, SRC, DST, 2);
    put(&m, PDC + 0x20, 0x101);
    assert_eq!(peek(&m, DST), 0x000d_0456);
    assert_eq!(peek(&m, DST + 4), 0x000e_0023);
    assert_eq!(get(&m, PDC + 8), SRC as u32 + 8);
    for tx in [0, FLASH] {
        put(&m, PDC + 0x20, 0x202);
        put(&m, SPI + 4, 0xe0081);
        buffers(&m, tx, DST, 4);
        put(&m, PDC + 0x20, 0x101);
        assert_eq!(peek(&m, DST), 0x2001_0000);
    }
}

#[test]
fn spi_pdc_honors_clock_gate_and_survives_spi_only_reset() {
    let mut m = board();
    put(&m, PMC + 0x10, 1 << 21);
    buffers(&m, SPI + 8, DST, 2); // Outside target memory. Never access MMIO.
    put(&m, PDC + 0x20, 0x101);
    put(&m, SPI, 0x80);
    assert_eq!(get(&m, PDC + 0x24), 0x101);
    put(&m, SPI + 4, 0x81);
    put(&m, SPI, 1);
    assert_eq!(get(&m, PDC + 12), 2);
    put(&m, PMC + 0x14, 1 << 21);
    put(&m, PDC + 8, SRC as u32);
    assert_eq!(get(&m, PDC + 12), 0);
    put(&m, PMC + 0x10, 1 << 21);
    assert_eq!(get(&m, PDC + 8), SPI as u32 + 8);
    put(&m, SRC, 0xabcd);
    put(&m, PDC + 8, SRC as u32);
    assert_eq!(peek(&m, DST), 0xabcd);
    m.reset(rsemu_core::device::ResetKind::Warm);
    put(&m, PMC + 0x10, 1 << 21);
    assert_eq!(get(&m, PDC + 0x24), 0);
    assert_eq!(get(&m, PDC), 0);
}

#[test]
fn spi_legacy_snapshot_keeps_selection_with_idle_pdc() {
    let m = board();
    let mut old = vec![0; 1 + 8 * 4 + 1]; // Clock gate, eight SPI registers and CS.
    old[0] = 1;
    old[9..13].copy_from_slice(&0x102f3u32.to_le_bytes());
    old[33] = 1;
    let upgraded = m
        .migrations()
        .upgrade("sam4s.spi", 1, 2, old.as_slice().into())
        .unwrap();
    assert_eq!(upgraded[..old.len()], old);
    assert_eq!(upgraded[old.len()..], [0; 36]);
}

#[test]
fn thumb_starts_spi_dma_and_irq21_handler_observes_received_data() {
    let mut image = vec![0u32; 64];
    image[0] = 0x2001_0000;
    image[1] = 0x0040_0101;
    image[16 + 21] = 0x0040_0121;
    // Enable IRQ21 in NVIC_ISER0, enable both channels in PTCR and park.
    image.extend([
        0x2101_4804,
        0x6001_0549,
        0xf240_4803,
        0x6001_1101,
        0xbf00_e7fe,
        0xe000_e100,
        PDC as u32 + 0x20,
        0,
    ]);
    // The RXBUFF handler copies the received word and parks.
    image.extend([0x6801_4801, 0xe7fe_6041, DST as u32]);
    let mut m = with_image(
        image.into_iter().flat_map(u32::to_le_bytes).collect(),
        |_| {},
    );
    put(&m, PMC + 0x10, 1 << 21);
    put(&m, SPI + 4, 0x81);
    put(&m, SPI, 1);
    put(&m, SRC, 0x1234_5678);
    buffers(&m, SRC, DST, 4);
    put(&m, SPI + 0x14, 0x40);
    run(&mut m);
    assert_eq!(peek(&m, DST + 4), 0x1234_5678);
}

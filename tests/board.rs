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
    let mut c = Catalog::new();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    let d = c.machine("sam4s4a").unwrap();
    let opts = c.build_options().with_media("firmware", firmware());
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

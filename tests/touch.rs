//! Single-electrode QTouch scans with synthetic pulses and a Thumb loop.
#![cfg(all(feature = "std", feature = "machine-bitbox01"))]

use rsemu_core::{
    clock::GlobalTime,
    host::input::{InputEvent, Keysym, open_sinks},
    hosts::HostObjects,
    machine::{Catalog, Machine},
    record::Recorder,
    space::MemAttrs,
    value::Width,
};
use rsemu_dev_sam4s::touch;
use std::sync::Arc;

const PMC: u64 = 0x400e_0400;
const PIO: u64 = 0x400e_0e00;
const SNS: u32 = 1 << 18;
const SNSK: u32 = 1 << 19;

fn write(m: &Machine, a: u64, v: u32) {
    m.space("mem")
        .unwrap()
        .write(a, Width::U32, v.into(), MemAttrs::DEFAULT)
        .unwrap();
}

fn read(m: &Machine, a: u64, attrs: MemAttrs) -> u32 {
    m.space("mem").unwrap().read(a, Width::U32, attrs).unwrap() as u32
}

fn prepare(m: &Machine, sns: u32, snsk: u32) {
    let pair = sns | snsk;
    write(m, PMC + 0x10, 1 << 11);
    write(m, PIO + 0x60, pair); // Disable pull-ups.
    write(m, PIO + 0x34, pair);
    write(m, PIO + 0x10, pair); // Discharge both pads.
    write(m, PIO + 0x14, pair);
    write(m, PIO + 0x30, sns); // Latch SNS high, leave SNSK low.
}

fn pulse(m: &Machine, sns: u32, snsk: u32) -> bool {
    write(m, PIO + 0x14, snsk);
    write(m, PIO + 0x10, sns);
    write(m, PIO + 0x14, sns);
    write(m, PIO + 0x10, snsk);
    read(m, PIO + 0x3c, MemAttrs::DEFAULT) & sns != 0
}

fn build(name: &str, params: &[(&str, &str)]) -> (Machine, Arc<HostObjects>, Catalog) {
    // Load PIOA, SNS, SNSK and clear the count. Repeat the four writes
    // above and increment the count until SNS reads high. Store in SRAM.
    let program: Vec<u8> = [
        0x2001_0000u32,
        0x0040_0009,
        0x2101_4808,
        0x004a_0489,
        0x6142_2300,
        0x6141_6101,
        0x3301_6102,
        0x420c_6bc4,
        0xf04f_d0f7,
        0x6003_5000,
        0xbf00_e7fe,
        PIO as u32,
    ]
    .into_iter()
    .flat_map(u32::to_le_bytes)
    .collect();
    let mut c = Catalog::new();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    let d = c.machine(name).unwrap();
    let mut opts = c.build_options().with_media("firmware", program);
    for &(key, value) in params {
        opts = opts.with_param(key, value);
    }
    let m = rsemu_core::machine::build(d.name, d.source, c.registry(), &opts).unwrap();
    (m, opts.realize.hosts, c)
}

#[test]
fn thumb_scan_measures_a_shorter_burst_with_contact_and_replays_it() {
    for name in ["bitbox01", "bitbox01-i2c"] {
        let scan = |rec: Arc<Recorder>| {
            let (mut m, hosts, _) = build(name, &[]);
            hosts.seal(rec.clone()).unwrap();
            m.set_recorder(rec).unwrap();
            prepare(&m, SNS, SNSK);
            m
        };
        let count = |m: &mut Machine| {
            m.step_until(GlobalTime::from_nanos(2_000_000)).unwrap();
            read(m, 0x2000_0000, MemAttrs::DEBUG)
        };
        let channel = touch::channel("touch");
        assert_eq!(count(&mut scan(Arc::new(Recorder::recording()))), 128);
        let rec = Arc::new(Recorder::recording());
        let mut held = scan(rec.clone());
        assert!(rec.post(&channel, &[1]).unwrap());
        assert_eq!(count(&mut held), 96);
        let replay = Arc::new(Recorder::replaying(rec.log()));
        let mut copy = scan(replay.clone());
        assert!(!replay.post(&channel, &[0]).unwrap());
        assert_eq!(count(&mut copy), 96);
        assert_eq!(copy.state_hash().unwrap(), held.state_hash().unwrap());
    }
}

#[test]
fn mixed_contact_and_mid_pulse_restore_use_the_configured_pads() {
    let (mut m, hosts, c) = build(
        "bitbox01",
        &[
            ("touch-sns", "3"),
            ("touch-snsk", "6"),
            ("touch-idle", "8"),
            ("touch-held", "4"),
        ],
    );
    let sinks = open_sinks(c.hooks().input(), &hosts);
    assert_eq!(sinks.len(), 1);
    let key = |ch, down| {
        sinks[0].deliver(InputEvent::Key {
            keysym: Keysym::from_ascii(ch),
            down,
        })
    };
    let contact = touch::get(&hosts, "touch").unwrap().unwrap();
    let (sns, snsk) = (1 << 3, 1 << 6);
    prepare(&m, SNS, SNSK);
    assert!(!(0..10).any(|_| pulse(&m, SNS, SNSK)));
    prepare(&m, sns, snsk);
    key(b'x', true);
    assert!(!contact.down());
    assert!(!(0..4).any(|_| pulse(&m, sns, snsk))); // 4/8
    key(b' ', true);
    assert!(!pulse(&m, sns, snsk)); // 4/8 + 1/4
    write(&m, PIO + 0x14, snsk);
    write(&m, PIO + 0x10, sns);
    write(&m, PIO + 0x14, sns);
    let hash = m.state_hash().unwrap();
    let snapshot = m.save().unwrap();
    key(b' ', false);
    assert!(!contact.down());
    write(&m, PIO + 0x10, snsk);
    assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEBUG) & sns, 0);
    prepare(&m, sns, snsk);
    m.load(&snapshot).unwrap();
    assert_eq!(hash, m.state_hash().unwrap());
    assert!(contact.down());
    for _ in 0..12 {
        assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEFAULT) & sns, 0);
    }
    write(&m, PMC + 0x14, 1 << 11); // Gate PIO sampling only.
    write(&m, PIO + 0x10, snsk); // Complete last pending transfer.
    assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEFAULT) & sns, 0);
    write(&m, PMC + 0x10, 1 << 11);
    assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEBUG) & sns, sns);
    prepare(&m, sns, snsk);
    assert!(!pulse(&m, sns, snsk));
    m.reset(rsemu_core::device::ResetKind::Warm);
    assert!(contact.down());
    prepare(&m, sns, snsk);
    assert!(!(0..3).any(|_| pulse(&m, sns, snsk)));
    assert!(pulse(&m, sns, snsk));
}

#[test]
fn bare_and_disabled_boards_leave_pio_inputs_unchanged() {
    for (mut m, hosts, c) in [build("sam4s4a", &[]), build("bitbox01", &[("touch", "")])] {
        assert!(touch::get(&hosts, "touch").unwrap().is_none());
        assert!(open_sinks(c.hooks().input(), &hosts).is_empty());
        prepare(&m, SNS, SNSK);
        assert!(!(0..150).any(|_| pulse(&m, SNS, SNSK)));
        m.step_until(GlobalTime::from_nanos(2_000_000)).unwrap();
        assert_eq!(read(&m, 0x2000_0000, MemAttrs::DEBUG), 0);
    }
}

#[test]
fn legacy_pio_state_starts_discharged_and_released() {
    let mut c = Catalog::new();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    let mut v1 = vec![0u8; 1 + 4 * 66]; // enabled, register file, input sample
    v1[0] = 1;
    v1[264] = 0x14;
    let migrated = c
        .migrations()
        .upgrade("sam4s.pio", 1, 2, v1.as_slice().into())
        .unwrap();
    assert_eq!(migrated[..v1.len()], v1);
    assert_eq!(migrated[v1.len()..], [0; 6]);
}

#[test]
fn only_gpio_transfers_count_and_the_sample_reaches_pio_edge_detection() {
    let (m, _, _) = build("bitbox01", &[("touch-idle", "3"), ("touch-held", "2")]);
    prepare(&m, SNS, SNSK);
    write(&m, PIO + 0x04, SNSK); // A peripheral owns one pad.
    assert!(!(0..4).any(|_| pulse(&m, SNS, SNSK)));
    write(&m, PIO, SNSK);
    assert!(!pulse(&m, SNS, SNSK));
    // Reasserting the low clamp without recharging transfers nothing.
    for _ in 0..8 {
        write(&m, PIO + 0x10, SNSK);
    }
    assert!(!pulse(&m, SNS, SNSK));
    write(&m, PIO + 0x14, SNSK);
    write(&m, PIO + 0x10, SNS);
    write(&m, PIO + 0x14, SNS);
    read(&m, PIO + 0x4c, MemAttrs::DEFAULT); // Clear earlier pad edges.
    write(&m, PIO + 0x10, SNSK);
    assert_eq!(read(&m, PIO + 0x4c, MemAttrs::DEFAULT) & SNS, SNS);
    assert_eq!(read(&m, PIO + 0x4c, MemAttrs::DEFAULT) & SNS, 0);
    // The charged electrode cannot override the output driver's low.
    write(&m, PIO + 0x34, SNS);
    write(&m, PIO + 0x10, SNS);
    assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEFAULT) & SNS, 0);
    write(&m, PIO + 0x14, SNS);
    assert_eq!(read(&m, PIO + 0x3c, MemAttrs::DEFAULT) & SNS, 0);
}

#[test]
fn invalid_touch_pads_and_cycle_counts_are_rejected() {
    let mut c = Catalog::new();
    rsemu_dev_sam4s::register(&mut c).unwrap();
    let d = c.machine("bitbox01").unwrap();
    for (param, value) in [
        ("touch-sns", "19"),
        ("touch-snsk", "21"),
        ("touch-idle", "65536"),
        ("touch-held", "0"),
        ("touch-held", "128"),
    ] {
        let opts = c
            .build_options()
            .with_media("firmware", vec![0; 64])
            .with_param(param, value);
        assert!(
            rsemu_core::machine::build(d.name, d.source, c.registry(), &opts).is_err(),
            "{param} = {value}"
        );
    }
}

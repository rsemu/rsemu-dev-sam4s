# rsemu-dev-sam4s

Microchip SAM4S microcontrollers for [rsemu](https://github.com/rsemu/rsemu).

This is an unreleased Rust library. Its default features are `std` and
`dev-sam4s`. Disable default features and enable `dev-sam4s` for a
`no_std` build with `alloc`.

Run `cargo test --all-features` to exercise the device family.
See [CLAUDE.md](CLAUDE.md) for the development conventions.

## ATSAM4S4A rev B

Enable `machine-sam4s4a`, register this crate with `rsemu_dev_sam4s::register`
and supply a raw image in `sam4s4a`'s `firmware` slot. The Cortex-M4 reads
its initial stack and reset vector from flash mapped at zero. The same
256 KiB array is at 0x00400000 and 64 KiB SRAM starts at 0x20000000.
The 4 MHz RC oscillator drives the CPU at reset. `crystal-hz` defaults to
12 MHz and the PMC can switch to the main crystal, PLLA or PLLB.

`sam4s.system` models the PMC, CHIPID, keyed software reset and backup
registers. A processor reset requests a warm machine reset. `sam4s.eefc`
models the word latch, descriptor, page programming, erase and region locks.
`sam4s.pio` exposes `inN`, `outN` and `irq`. The A and B banks expose
PA0–20 and PB0–12. Disabling the peripheral clock holds the last pad sample.

Attach transactional SPI slaves to the named `spi` fabric and I²C slaves
to `twi0` and `twi1`. The SPI master supports fixed and variable select,
loopback and holding selection across transfers. TWI handles seven-bit
addresses, internal addressing, repeated START and multi-byte reads. The
controllers use programmed I/O, without PDC or slave mode. The serial
models follow chapters 33–34 of the datasheet.

This model assumes flash boot. Oscillator and flash operations complete
synchronously. The boot ROM, watchdog expiry, external reset pulse, analog
peripherals, pin mux routing, debounce timing and parallel capture are outside
the present model. The 48-pin part has no HSMCI and the family lists no TRNG.
Tests use synthetic firmware and require no downloads.

Register definitions and the device map follow Microchip's
[SAM4S Series datasheet, Atmel-11100K](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-11100-32-bit%20Cortex-M4-Microcontroller-SAM4S_Datasheet.pdf),
especially Tables 1-2, 4-7, 11-1 and chapters 8, 14, 20 and 29–31.

## License

MIT. See [LICENSE](LICENSE).

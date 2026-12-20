# rsemu-dev-sam4s

Microchip SAM4S microcontrollers for [rsemu](https://github.com/rsemu/rsemu).

## Using it

Add these dependencies to `Cargo.toml`.

```toml
[dependencies]
rsemu-core = "0.2.8"
rsemu-dev-sam4s = { version = "0.1", features = ["machine-sam4s4a"] }
```

Put this in `src/main.rs` and run `cargo run` to check the catalog.

```rust
use rsemu_core::machine::Catalog;

fn main() -> rsemu_core::Result<()> {
    let mut catalog = Catalog::new();
    rsemu_dev_sam4s::register(&mut catalog)?;
    assert!(catalog.registry().get("sam4s.pio").is_some());
    assert!(catalog.machine("sam4s4a").is_some());
    Ok(())
}
```

The default features are `std` and `dev-sam4s`. The `machine-sam4s4a`
feature adds the Cortex-M4 and board description. For a `no_std` build
with `alloc`, set `default-features = false` on both dependencies and
enable `dev-sam4s` or `machine-sam4s4a`.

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
addresses, internal addressing, repeated START and multi-byte reads.
TWI uses programmed I/O. Both serial controllers are master-only.

The SPI master also supports the Peripheral DMA Controller (PDC). Set
the current and optional next buffer pointers and counts at SPI offsets
0x100–0x11c, then enable the receive and transmit channels in SPI_PTCR
(0x120). For a full-duplex transfer enable RX first or both together.
A receive buffer alone supplies no clocks. Fixed chip select uses one byte
per 8-bit frame or one halfword per 9–16-bit frame. Variable chip select
uses one word per frame. SPI_SR reports ENDRX, ENDTX, RXBUFF and TXBUFE.
SPI software reset leaves the PDC intact. A machine reset clears it.
Older snapshots restore with idle PDC channels.

Boards bind the SPI master to its DMA address space with `space = mem`.
Both directions support internal SRAM. Transmit can also use internal
flash at either mapping. An inaccessible buffer leaves a pending request.
Transfers run synchronously to completion or until blocked, for example
by WDRBT waiting for a read of SPI_RDR. Adjacent PDC transfers assume
back-to-back reloads. The model omits clock delays and bus arbitration.
See chapters 27 and 33–34 of the datasheet.

The full-speed USB device controller `sam4s.udp` attaches to port zero
of the `usb` bus when firmware enables the pull-up. The PMC controls the
register and USB clocks separately. The controller handles control,
bulk and interrupt packets with per-endpoint FIFOs. USB transfers run
at the packet level. Isochronous timing, suspend detection and remote
wakeup are outside the model.

This model assumes flash boot. Oscillator and flash operations complete
synchronously. The boot ROM, watchdog expiry, external reset pulse, analog
peripherals, pin mux routing, debounce timing and parallel capture are outside
the present model. The 48-pin part has no HSMCI and the family lists no TRNG.
Tests use synthetic firmware and require no downloads.

Register definitions and the device map follow Microchip's
[SAM4S Series datasheet, Atmel-11100K](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-11100-32-bit%20Cortex-M4-Microcontroller-SAM4S_Datasheet.pdf),
especially Tables 1-2, 4-7 and 11-1 and chapters 8, 14, 20, 29–31, 33–34
and 40.

## Digital Bitbox

Enable `machine-bitbox01` for two SAM4S4A boards. Supply a raw application
in `firmware`. The optional `sd` drive holds a microSD image. Without
a drive the socket starts empty, or set `sd-size = 8M` for a blank card.

| Machine | ATAES132A | microSD |
| --- | --- | --- |
| `bitbox01` | SPI CS0 | SPI CS1 |
| `bitbox01-i2c` | TWI0 address 0x50 | SPI CS0 |

Both variants inherit the USB device port on `usb`. The LED is active-low
on PA16 (pin 14 on the 48-pin part). A host can sample it with
`rsemu_dev_sam4s::bitbox01_led(&machine)`. The result is `Some(true)` when
the pad is low, `Some(false)` when high, and `None` on the bare SAM4S4A.
An extending machine can wire the active-high `led.out` to an observer.
The indicator follows the pad even while the PIO sampling clock is off.
A released line defaults high. The model tracks the digital level only,
without LED current or brightness. The added `led` object changes the
machine shape, so snapshots made before the LED was wired require the
earlier board definition.

The wiring follows the
[board definitions](https://github.com/BitBoxSwiss/mcu/blob/3b1d88338aef50f98d9bacead3063ba8a5fb97bd/src/board_com.h#L38-L80)
and [SPI controller setup](https://github.com/BitBoxSwiss/mcu/blob/3b1d88338aef50f98d9bacead3063ba8a5fb97bd/src/board_com.c#L148-L161).

The ATAES132A starts with 4 KiB of synthetic user EEPROM. Its standard
serial reads and writes work. Key storage and authenticated commands
are outside this model. Synthetic Thumb code drives the LED and scans
the touch electrode. Register-level tests exercise the LED, EEPROM reads
and writes, and SD sector transfers on both variants. Running original firmware
remains unverified.

### Touch input

Hold **Space** in a frontend using the catalog's button input hooks.
The named contact also accepts record/replay events. Seal the build's
host objects with the machine's recorder and post a byte to
`rsemu_dev_sam4s::touch::channel("touch")` (`[1]` to hold, `[0]` to
release). The host port is `qtouch:touch`. A reset clears the accumulated
charge and keeps a held contact. A snapshot preserves both the contact
and the charge, including a pulse in progress.

The [board channel setting](https://github.com/BitBoxSwiss/mcu/blob/3b1d88338aef50f98d9bacead3063ba8a5fb97bd/src/touch.h#L38-L41)
selects QTouch channel 9. The model **infers** PA18 for SNS and PA19 for
SNSK from the 16-channel, same-port SAM mapping in the
[Atmel QTouch Library User Guide, §5.7.1.5.1](https://ww1.microchip.com/downloads/en/DeviceDoc/doc8207.pdf#page=82).
These are pins 10 and 11 in the SAM4S datasheet's Table 4-7. The actual
board traces and channel layout remain unconfirmed. Set `touch-sns`
and `touch-snsk` to distinct PIOA indices for another layout or set
`touch = ""` to disable the sensor. Bare `sam4s4a` has no electrode.

The digital approximation follows the
[charge transfer principle](https://ww1.microchip.com/downloads/en/DeviceDoc/doc8207.pdf#page=13)
and [two-pin circuit](https://ww1.microchip.com/downloads/en/AppNotes/Atmel-42094-QTouch-Schematic-and-Layout-Checklist_ApplicationNote_AT02259.pdf#page=3).
Disable both pulls and drive both pins low to discharge the sample
capacitor. For each transfer, release SNSK and drive SNS high. Then
release SNS, drive SNSK low and read SNS in PIO_PDSR. The input goes
high when enough charge has accumulated. Holding the electrode increases
the charge per transfer. The synthetic defaults are 128 transfers with
no contact and 96 with contact. Adjust `touch-idle` and `touch-held`
for other sensitivities (1 ≤ held < idle ≤ 65535). The model omits
analog settling, leakage and noise. The guest handles detection and
debouncing.

## Developing

Run `cargo test --all-features` to exercise the device family and the
synthetic guest. See [CLAUDE.md](CLAUDE.md) for the development conventions.

## License

MIT. See [LICENSE](LICENSE).

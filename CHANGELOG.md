# Changelog

## [Unreleased]
## [0.1.3](https://github.com/rsemu/rsemu-dev-sam4s/compare/v0.1.2...v0.1.3) - 2026-12-20
### Added

- *(sam4s)* transfer SPI buffers through the PDC
- *(bitbox01)* measure QTouch contact through PIO charge transfers

### Other

- *(sam4s)* avoid publishing unchanged peripheral interrupt levels
- *(sam4s)* skip redundant PIO wire updates while polling pads
## [0.1.2](https://github.com/rsemu/rsemu-dev-sam4s/compare/v0.1.1...v0.1.2) - 2026-12-20
### Added

- *(bitbox01)* expose the active-low PA16 status LED on both board layouts
## [0.1.1](https://github.com/rsemu/rsemu-dev-sam4s/compare/v0.1.0...v0.1.1) - 2026-12-20
### Added

- *(sam4s)* wire both Digital Bitbox EEPROM and microSD layouts

### Other

- require the SPI card socket release
## [0.1.0](https://github.com/rsemu/rsemu-dev-sam4s/releases/tag/v0.1.0) - 2026-12-20
### Added

- *(sam4s)* implement the full-speed USB device port and its interrupt
- *(sam4s)* connect SPI and both two-wire masters to the bus fabrics
- *(sam4s)* boot the SAM4S4A with programmable clocks, flash and GPIO

### Other

- initialize the SAM4S device family

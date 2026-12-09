# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

<!-- next-header -->

## [Unreleased] - ReleaseDate

## [0.1.0] - 2026-12-09

## [0.1.0]

### Added

- Initial release of the EERAM driver for the 47L04/47C04/47L16/47C16 devices
- Blocking I2C support (default) and async I2C support (`async` feature)
- Random and sequential SRAM reads and writes with bounds checking
- Typed `STATUS` register access (`AM`, `BP2`..`BP0`, `ASE`, `EVENT`)
- Software Store/Recall commands, `DelayNs` helpers and acknowledge polling
- Optional `log` and `defmt` logging support

<!-- next-url -->
[Unreleased]: https://github.com/liebman/eeram47x-rs/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/liebman/eeram47x-rs/compare/v0.1.0...v0.1.0
[0.1.0]: https://github.com/liebman/eeram47x-rs/releases/tag/v0.1.0

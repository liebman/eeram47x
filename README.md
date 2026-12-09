# EERAM 47L04/47C04/47L16/47C16 Driver

[![Crates.io](https://img.shields.io/crates/v/eeram47x.svg)](https://crates.io/crates/eeram47x)
[![Documentation](https://docs.rs/eeram47x/badge.svg)](https://docs.rs/eeram47x)
[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](README.md)

A platform-agnostic Rust driver for the Microchip Technology 47L04/47C04/47L16/47C16
(47XXX) family of I2C serial EERAM devices, built on the `embedded-hal` ecosystem.

The 47XXX combines a 4 Kbit (512 x 8) or 16 Kbit (2,048 x 8) SRAM array with an
EEPROM shadow. Reads and writes go to the SRAM (zero cycle delay, infinite
endurance); the EEPROM is only written by *Store* operations and read by *Recall*
operations.

- Both blocking and async I2C operation support
- Random and sequential reads and writes of the SRAM array
- Typed `STATUS` access (array modified, block protect, auto-store, event)
- Software Store/Recall commands, `DelayNs` helpers and acknowledge polling
- Optional logging support via `log` or `defmt`
- No `unsafe` code

## Usage

Add this to your `Cargo.toml`:

```toml
[dependencies]
eeram47x = "0.1.0"
```

### Blocking Example

```rust
use eeram47x::{Address, BlockProtect, Density, Eeram47x};

// 47L04 with the A2 and A1 pins strapped low (SRAM at 0x50, control registers at 0x18).
let mut eeram = Eeram47x::new(i2c, Address::A2LowA1Low, Density::Kbit4);

// Write and read the SRAM array.
eeram.write(0x0000, &[0xDE, 0xAD, 0xBE, 0xEF])?;
let mut buffer = [0u8; 4];
eeram.read(0x0000, &mut buffer)?;

// Protect the upper half of the array and enable Auto-Store.
eeram.modify_status(|status| {
    status.set_block_protect(BlockProtect::Upper1_2);
    status.set_auto_store(true);
})?;

// Persist the SRAM contents to EEPROM and wait out TSTORE (8 ms for the 47X04).
eeram.store_and_wait(&mut delay)?;
```

### Async Example

Enable the async feature in your `Cargo.toml`:

```toml
[dependencies]
eeram47x = { version = "0.1.0", features = ["async"] }
```

and use it with `async`/`await`:

```rust
use eeram47x::{Address, Density, Eeram47x};

let mut eeram = Eeram47x::new(i2c, Address::A2LowA1Low, Density::Kbit16);

eeram.write(0x0000, &[0xCA, 0xFE]).await?;
let mut buffer = [0u8; 2];
eeram.read(0x0000, &mut buffer).await?;

// Store to EEPROM, then poll for completion (datasheet section 2.6).
eeram.store().await?;
eeram.wait_ready(&mut delay, 100).await?;
```

## Addressing

The device answers on two different 7-bit I2C addresses derived from the `A2`/`A1`
chip-select pins:

| Strapping | SRAM array | Control registers |
| --------- | ---------- | ----------------- |
| `A2` low, `A1` low | `0x50` | `0x18` |
| `A2` low, `A1` high | `0x52` | `0x1A` |
| `A2` high, `A1` low | `0x54` | `0x1C` |
| `A2` high, `A1` high | `0x56` | `0x1E` |

Density is passed separately (`Density::Kbit4` for the 47L04/47C04 and
`Density::Kbit16` for the 47L16/47C16) and is used for bounds checking and for the
Store/Recall timings.

## Store and Recall timing

| Operation | 47X04 | 47X16 |
| --------- | ----- | ----- |
| Store (`TSTORE`) | 8 ms | 25 ms |
| Recall (`TRECALL`) | 2 ms | 5 ms |
| `STATUS` write (`TWC`) | 1 ms | 1 ms |

The device does not acknowledge its address while these operations are in
progress, so `Eeram47x::wait_ready` can be used instead of the fixed `*_and_wait`
delays.

## Features

The crate can be compiled with the following features:

- `async`: Enables async I2C support (the whole API becomes `async`)
- `log`: Enables logging via the `log` crate
- `defmt`: Enables logging via the `defmt` crate

## License

Licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

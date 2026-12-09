//! # 47L04/47C04/47L16/47C16 I2C Serial EERAM Driver
//!
//! A platform-agnostic Rust driver for the Microchip Technology
//! 47L04/47C04/47L16/47C16 (47XXX) family of I2C serial EERAM devices, built on
//! the [`embedded-hal`](https://docs.rs/embedded-hal) ecosystem.
//!
//! The 47XXX combines a 4 Kbit (512 x 8) or 16 Kbit (2,048 x 8) SRAM array with
//! an EEPROM shadow. All reads and writes go to the SRAM, which has infinite
//! endurance; the EEPROM is only touched by *Store* (SRAM to EEPROM) and
//! *Recall* (EEPROM to SRAM) operations. With a capacitor on the `VCAP` pin and
//! the Auto-Store enable bit set, a Store is performed automatically on
//! power-down, and a Recall is performed automatically on power-up.
//!
//! ## Features
//!
//! - Both blocking and async I2C operation support (`async` feature)
//! - Random and sequential reads and writes of the SRAM array
//! - Typed access to the `STATUS` register (`AM`, `BP2`..`BP0`, `ASE`, `EVENT`)
//! - Software Store/Recall commands, `DelayNs` helpers and acknowledge polling
//! - Optional logging support via `log` or `defmt`
//! - No `unsafe` code
//!
//! ## Addressing
//!
//! The device answers on two different 7-bit I2C addresses, derived from the
//! `A2`/`A1` chip-select strapping ([`Address`]):
//!
//! | Strapping | SRAM array | Control registers |
//! | --------- | ---------- | ----------------- |
//! | `A2` low, `A1` low | `0x50` | `0x18` |
//! | `A2` low, `A1` high | `0x52` | `0x1A` |
//! | `A2` high, `A1` low | `0x54` | `0x1C` |
//! | `A2` high, `A1` high | `0x56` | `0x1E` |
//!
//! ## Blocking usage
//!
//! ```rust,ignore
//! use eeram47x::{Address, BlockProtect, Density, Eeram47x};
//!
//! // 47L04 with A2 and A1 strapped low.
//! let mut eeram = Eeram47x::new(i2c, Address::A2LowA1Low, Density::Kbit4);
//!
//! // Write and read the SRAM array (zero cycle delay, infinite endurance).
//! eeram.write(0x0000, &[0xDE, 0xAD, 0xBE, 0xEF])?;
//! let mut buffer = [0u8; 4];
//! eeram.read(0x0000, &mut buffer)?;
//! assert_eq!(buffer, [0xDE, 0xAD, 0xBE, 0xEF]);
//!
//! // Protect the upper half of the array and enable Auto-Store.
//! eeram.modify_status(|status| {
//!     status.set_block_protect(BlockProtect::Upper1_2);
//!     status.set_auto_store(true);
//! })?;
//!
//! // Persist the SRAM contents to EEPROM and wait out TSTORE.
//! eeram.store_and_wait(&mut delay)?;
//! ```
//!
//! ## Async usage
//!
//! Enable the `async` feature of this crate and use it with `async`/`await`:
//!
//! ```rust,ignore
//! use eeram47x::{Address, Density, Eeram47x};
//!
//! let mut eeram = Eeram47x::new(i2c, Address::A2LowA1Low, Density::Kbit16);
//!
//! eeram.write(0x0000, &[0xCA, 0xFE]).await?;
//!
//! let mut buffer = [0u8; 2];
//! eeram.read(0x0000, &mut buffer).await?;
//!
//! // Store to EEPROM, then poll for completion instead of waiting blindly.
//! eeram.store().await?;
//! eeram.wait_ready(&mut delay, 100).await?;
//! ```
//!
//! ## Crate features
//!
//! - `async` - Enables async I2C support (the whole API becomes `async`)
//! - `log` - Enables logging via the `log` crate
//! - `defmt` - Enables logging via the `defmt` crate
//!
//! ## Store and Recall timing
//!
//! | Operation | 47X04 | 47X16 |
//! | --------- | ----- | ----- |
//! | Store (`TSTORE`) | 8 ms | 25 ms |
//! | Recall (`TRECALL`) | 2 ms | 5 ms |
//! | STATUS write (`TWC`) | 1 ms | 1 ms |
//!
//! The `*_and_wait` methods take a [`DelayNs`] implementation and wait for the
//! respective maximum duration. Alternatively [`Eeram47x::wait_ready`] uses
//! acknowledge polling (datasheet section 2.6) to detect completion, which is
//! usually faster.
//!
//! ## Error Handling
//!
//! The driver uses a custom [`Error`] type that wraps:
//! - I2C communication errors
//! - Requested address ranges that fall outside the SRAM array
//! - Acknowledge polling timeouts
//!
//! ## Safety
//!
//! This driver uses no `unsafe` code and ensures type safety through:
//! - Strong typing for the write protection and status register bits
//! - Bounds checking of every SRAM access before any bus traffic

#![no_std]
#![warn(missing_docs)]
#![warn(clippy::all)]
#![warn(clippy::pedantic)]
// MUST be the first module
mod fmt;

mod registers;

#[cfg(not(feature = "async"))]
use embedded_hal::delay::DelayNs;
#[cfg(not(feature = "async"))]
use embedded_hal::i2c::I2c;
#[cfg(feature = "async")]
use embedded_hal_async::delay::DelayNs;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::I2c;

pub use crate::registers::{
    Address, BlockProtect, Density, Status, COMMAND_ADDRESS, COMMAND_RECALL, COMMAND_STORE,
    OP_CONTROL, OP_SRAM, STATUS_ADDRESS, STATUS_WRITE_TIME_MS,
};

/// Number of data bytes transferred per I2C write transaction.
///
/// The device itself places no limit on the number of bytes in a sequential
/// write, so this only bounds the size of the internal stack buffer.
const WRITE_CHUNK: usize = 32;

/// Number of address bytes transmitted before each SRAM access.
const ADDRESS_BYTES: usize = 2;

/// Delay between acknowledge polls in [`Eeram47x::wait_ready`], in milliseconds.
const READY_POLL_INTERVAL_MS: u32 = 1;

/// Error type for EERAM operations.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// I2C bus error.
    I2c(E),
    /// The requested address range is not contained in the SRAM array.
    OutOfBounds {
        /// First SRAM address of the rejected access.
        address: u16,
        /// Number of bytes of the rejected access.
        length: usize,
        /// Capacity of the SRAM array in bytes.
        capacity: u16,
    },
    /// The device did not acknowledge its address within the allowed number of
    /// acknowledge polls.
    Timeout,
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Self::I2c(error)
    }
}

impl<E> embedded_hal::i2c::Error for Error<E>
where
    E: embedded_hal::i2c::Error,
{
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        match self {
            Self::I2c(error) => error.kind(),
            Self::OutOfBounds { .. } | Self::Timeout => embedded_hal::i2c::ErrorKind::Other,
        }
    }
}

/// 47L04/47C04/47L16/47C16 I2C serial EERAM driver.
///
/// See the [crate level documentation](crate) for usage examples.
pub struct Eeram47x<I2C> {
    i2c: I2C,
    address: Address,
    density: Density,
}

impl<I2C> Eeram47x<I2C> {
    /// Creates a new driver instance.
    ///
    /// No bus traffic is generated until the first read or write.
    ///
    /// # Arguments
    /// * `i2c` - The I2C bus implementation
    /// * `address` - The `A2`/`A1` chip-select strapping of the device
    /// * `density` - The density of the device (4 Kbit or 16 Kbit)
    #[must_use]
    pub fn new(i2c: I2C, address: Address, density: Density) -> Self {
        Self {
            i2c,
            address,
            density,
        }
    }

    /// Releases the I2C bus and returns it to the caller.
    #[must_use]
    pub fn release(self) -> I2C {
        self.i2c
    }

    /// Returns the chip-select strapping this driver was created with.
    #[must_use]
    pub fn address(&self) -> Address {
        self.address
    }

    /// Returns the density this driver was created with.
    #[must_use]
    pub fn density(&self) -> Density {
        self.density
    }

    /// Returns the capacity of the SRAM array in bytes.
    #[must_use]
    pub fn capacity(&self) -> u16 {
        self.density.capacity()
    }
}

/// Returns `true` if the error was caused by the device not acknowledging its
/// address, which is how the device signals that it is busy.
fn is_not_acknowledged<E>(error: &E) -> bool
where
    E: embedded_hal::i2c::Error,
{
    matches!(error.kind(), embedded_hal::i2c::ErrorKind::NoAcknowledge(_))
}

/// Verifies that `length` bytes starting at `address` are contained in the array.
fn check_bounds<E>(density: Density, address: u16, length: usize) -> Result<(), Error<E>> {
    let capacity = density.capacity();
    match usize::from(address).checked_add(length) {
        Some(end) if end <= usize::from(capacity) => Ok(()),
        _ => Err(Error::OutOfBounds {
            address,
            length,
            capacity,
        }),
    }
}

#[maybe_async_cfg::maybe(
    sync(cfg(not(feature = "async")), keep_self),
    async(feature = "async", keep_self)
)]
impl<I2C, E> Eeram47x<I2C>
where
    I2C: I2c<Error = E>,
    E: embedded_hal::i2c::Error,
{
    /// Reads `buffer.len()` bytes from the SRAM array, starting at `address`.
    ///
    /// This performs a random read followed by a sequential read, so the whole
    /// range is transferred in a single I2C transaction. The transfer wraps
    /// around to address `0x000` when the end of the array is reached.
    ///
    /// # Arguments
    /// * `address` - First SRAM array address to read
    /// * `buffer` - Buffer that receives the data
    ///
    /// # Errors
    /// * [`Error::OutOfBounds`] if the range is not contained in the SRAM array
    /// * [`Error::I2c`] if there is an I2C communication error
    pub async fn read(&mut self, address: u16, buffer: &mut [u8]) -> Result<(), Error<E>> {
        if buffer.is_empty() {
            return Ok(());
        }
        check_bounds(self.density, address, buffer.len())?;

        debug!(
            "EERAM: read from address {:?} len {:?}",
            address,
            buffer.len()
        );
        self.i2c
            .write_read(self.address.sram(), &address.to_be_bytes(), buffer)
            .await?;
        Ok(())
    }

    /// Writes `data` to the SRAM array, starting at `address`.
    ///
    /// The device has no page boundaries in its SRAM array, so the write is
    /// transferred as one or more sequential write transactions (each holding
    /// up to 32 data bytes) and wraps around to address `0x000` when the end of
    /// the array is reached. Data is latched into the SRAM on the acknowledge
    /// of each byte, so a partially completed write still stores its leading
    /// bytes.
    ///
    /// # Arguments
    /// * `address` - First SRAM array address to write
    /// * `data` - Bytes to write
    ///
    /// # Errors
    /// * [`Error::OutOfBounds`] if the range is not contained in the SRAM array
    /// * [`Error::I2c`] if there is an I2C communication error. Writing to a
    ///   write-protected region (see [`BlockProtect`]) is rejected by the device
    ///   with a NACK, which is reported this way.
    #[allow(clippy::cast_possible_truncation)] // chunks are bounded by WRITE_CHUNK
    pub async fn write(&mut self, address: u16, data: &[u8]) -> Result<(), Error<E>> {
        if data.is_empty() {
            return Ok(());
        }
        check_bounds(self.density, address, data.len())?;

        debug!("EERAM: write to address {:?} len {:?}", address, data.len());
        let mut buffer = [0_u8; WRITE_CHUNK + ADDRESS_BYTES];
        let mut written = 0;
        while written < data.len() {
            let chunk = (data.len() - written).min(WRITE_CHUNK);
            let chunk_address = address + written as u16;
            buffer[..ADDRESS_BYTES].copy_from_slice(&chunk_address.to_be_bytes());
            buffer[ADDRESS_BYTES..ADDRESS_BYTES + chunk]
                .copy_from_slice(&data[written..written + chunk]);
            self.i2c
                .write(self.address.sram(), &buffer[..ADDRESS_BYTES + chunk])
                .await?;
            written += chunk;
        }
        Ok(())
    }

    /// Reads a single byte from the SRAM array.
    ///
    /// # Errors
    /// * [`Error::OutOfBounds`] if `address` is not contained in the SRAM array
    /// * [`Error::I2c`] if there is an I2C communication error
    pub async fn read_byte(&mut self, address: u16) -> Result<u8, Error<E>> {
        let mut buffer = [0_u8; 1];
        self.read(address, &mut buffer).await?;
        Ok(buffer[0])
    }

    /// Writes a single byte to the SRAM array.
    ///
    /// # Errors
    /// * [`Error::OutOfBounds`] if `address` is not contained in the SRAM array
    /// * [`Error::I2c`] if there is an I2C communication error
    pub async fn write_byte(&mut self, address: u16, value: u8) -> Result<(), Error<E>> {
        self.write(address, &[value]).await
    }

    /// Reads the `STATUS` register.
    ///
    /// The control register space is read **without** transmitting a register
    /// address: per datasheet section 2.4.4, "For read operations, the register
    /// address is not transmitted", and because the `COMMAND` register is
    /// write-only, every control register read returns the `STATUS` register.
    /// The register address (`00h`) is only ever sent for a *write*
    /// (Table 2-2), which is why this uses `read` and not `write_read`.
    ///
    /// The resulting bus sequence is `S, 0011 A2 A1 0 1, <STATUS byte>, NACK,
    /// P` (Figure 2-10). If the host acknowledges the data byte, the device
    /// simply retransmits the same `STATUS` value.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error, which
    /// includes the device not acknowledging its address while a Store, Recall
    /// or `STATUS` write cycle is in progress.
    pub async fn status(&mut self) -> Result<Status, Error<E>> {
        let mut buffer = [0_u8; 1];
        // No register pointer is transmitted: a control register read always
        // returns STATUS (datasheet section 2.4.4).
        self.i2c.read(self.address.control(), &mut buffer).await?;
        Ok(Status::from(buffer[0]))
    }

    /// Writes the `STATUS` register.
    ///
    /// Only one data byte is transmitted, so `ASE`, `BP2`..`BP0` and `EVENT` are
    /// written while the read-only `AM` bit is ignored by the device.
    ///
    /// The device is busy for `TWC` (1 ms) after the stop condition while the
    /// nonvolatile bits are stored; use [`Self::write_status_and_wait`] to wait
    /// for the write cycle, or [`Self::wait_ready`] to poll for it.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn write_status(&mut self, status: Status) -> Result<(), Error<E>> {
        debug!("EERAM: writing status {:?}", status);
        self.i2c
            .write(self.address.control(), &[STATUS_ADDRESS, status.bits()])
            .await?;
        Ok(())
    }

    /// Reads the `STATUS` register, applies `modify` and writes it back.
    ///
    /// The device is busy for `TWC` (1 ms) after the write; use
    /// [`Self::wait_ready`] to poll for completion.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn modify_status(
        &mut self,
        modify: impl FnOnce(&mut Status),
    ) -> Result<(), Error<E>> {
        let mut status = self.status().await?;
        modify(&mut status);
        self.write_status(status).await
    }

    /// Initiates a Software Store of the SRAM array into the EEPROM.
    ///
    /// The command executes regardless of the `AM` and `ASE` bits. The device
    /// does not acknowledge its address for `TSTORE` (8 ms for the 47X04, 25 ms
    /// for the 47X16) after the command has been received; use
    /// [`Self::store_and_wait`] to wait, or [`Self::wait_ready`] to poll.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn store(&mut self) -> Result<(), Error<E>> {
        self.command(COMMAND_STORE).await
    }

    /// Initiates a Software Recall of the EEPROM into the SRAM array.
    ///
    /// The device does not acknowledge its address for `TRECALL` (2 ms for the
    /// 47X04, 5 ms for the 47X16) after the command has been received; use
    /// [`Self::recall_and_wait`] to wait, or [`Self::wait_ready`] to poll.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn recall(&mut self) -> Result<(), Error<E>> {
        self.command(COMMAND_RECALL).await
    }

    /// Writes the `STATUS` register and waits for the `TWC` write cycle.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn write_status_and_wait<D>(
        &mut self,
        status: Status,
        delay: &mut D,
    ) -> Result<(), Error<E>>
    where
        D: DelayNs,
    {
        self.write_status(status).await?;
        delay.delay_ms(STATUS_WRITE_TIME_MS).await;
        Ok(())
    }

    /// Initiates a Software Store and waits for `TSTORE` to expire.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn store_and_wait<D>(&mut self, delay: &mut D) -> Result<(), Error<E>>
    where
        D: DelayNs,
    {
        self.store().await?;
        delay.delay_ms(self.density.store_time_ms()).await;
        Ok(())
    }

    /// Initiates a Software Recall and waits for `TRECALL` to expire.
    ///
    /// # Errors
    /// Returns [`Error::I2c`] if there is an I2C communication error.
    pub async fn recall_and_wait<D>(&mut self, delay: &mut D) -> Result<(), Error<E>>
    where
        D: DelayNs,
    {
        self.recall().await?;
        delay.delay_ms(self.density.recall_time_ms()).await;
        Ok(())
    }

    /// Waits until the device acknowledges its address again.
    ///
    /// The device stops acknowledging its address while a Store, Recall or
    /// `STATUS` write cycle is in progress, so this uses acknowledge polling
    /// (datasheet section 2.6) to detect completion. Up to `attempts` polls are
    /// performed, `1` ms apart.
    ///
    /// # Arguments
    /// * `delay` - Delay provider used between polls
    /// * `attempts` - Maximum number of acknowledge polls before giving up
    ///
    /// # Errors
    /// * [`Error::I2c`] if there is an I2C communication error other than the
    ///   device not acknowledging its address
    /// * [`Error::Timeout`] if the device is still busy after `attempts` polls
    pub async fn wait_ready<D>(&mut self, delay: &mut D, attempts: u32) -> Result<(), Error<E>>
    where
        D: DelayNs,
    {
        for _ in 0..attempts {
            match self.status().await {
                Ok(_) => return Ok(()),
                Err(Error::I2c(error)) if is_not_acknowledged(&error) => {}
                Err(error) => return Err(error),
            }
            delay.delay_ms(READY_POLL_INTERVAL_MS).await;
        }
        Err(Error::Timeout)
    }

    /// Writes a command to the write-only `COMMAND` register.
    async fn command(&mut self, command: u8) -> Result<(), Error<E>> {
        debug!("EERAM: command {:?}", command);
        self.i2c
            .write(self.address.control(), &[COMMAND_ADDRESS, command])
            .await?;
        Ok(())
    }
}

#[maybe_async_cfg::maybe(
    sync(cfg(not(feature = "async")), keep_self),
    async(feature = "async", keep_self)
)]
#[cfg(test)]
mod tests {
    extern crate alloc;

    use alloc::vec;

    use embedded_hal::i2c::{Error as _, ErrorKind as I2cErrorKind, NoAcknowledgeSource};
    use embedded_hal_mock::eh1::delay::{CheckedDelay, Transaction as DelayTrans};
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTrans};

    use super::*;

    /// SRAM array address of a device with `A2` and `A1` strapped low.
    const SRAM: u8 = 0x50;
    /// Control register address of a device with `A2` and `A1` strapped low.
    const CONTROL: u8 = 0x18;

    /// Creates a 4 Kbit driver instance using the given mock expectations.
    fn device(expectations: &[I2cTrans]) -> Eeram47x<I2cMock> {
        Eeram47x::new(
            I2cMock::new(expectations),
            Address::A2LowA1Low,
            Density::Kbit4,
        )
    }

    /// Creates a 16 Kbit driver instance using the given mock expectations.
    fn device_16(expectations: &[I2cTrans]) -> Eeram47x<I2cMock> {
        Eeram47x::new(
            I2cMock::new(expectations),
            Address::A2LowA1Low,
            Density::Kbit16,
        )
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_new_device() {
        let mut dev = device(&[]);
        assert_eq!(dev.address(), Address::A2LowA1Low);
        assert_eq!(dev.density(), Density::Kbit4);
        assert_eq!(dev.capacity(), 512);
        // No I2C operations happen during initialization.
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_release() {
        let dev = device(&[]);
        let mut i2c = dev.release();
        i2c.done();
    }

    #[test]
    fn test_addresses() {
        assert_eq!(Address::A2LowA1Low.sram(), 0x50);
        assert_eq!(Address::A2LowA1Low.control(), 0x18);
        assert_eq!(Address::A2LowA1High.sram(), 0x52);
        assert_eq!(Address::A2LowA1High.control(), 0x1A);
        assert_eq!(Address::A2HighA1Low.sram(), 0x54);
        assert_eq!(Address::A2HighA1Low.control(), 0x1C);
        assert_eq!(Address::A2HighA1High.sram(), 0x56);
        assert_eq!(Address::A2HighA1High.control(), 0x1E);

        assert_eq!(Address::from_pins(false, false), Address::A2LowA1Low);
        assert_eq!(Address::from_pins(false, true), Address::A2LowA1High);
        assert_eq!(Address::from_pins(true, false), Address::A2HighA1Low);
        assert_eq!(Address::from_pins(true, true), Address::A2HighA1High);
        assert_eq!(Address::default(), Address::A2LowA1Low);
    }

    #[test]
    fn test_density() {
        assert_eq!(Density::Kbit4.capacity(), 512);
        assert_eq!(Density::Kbit4.max_address(), 511);
        assert_eq!(Density::Kbit4.store_time_ms(), 8);
        assert_eq!(Density::Kbit4.recall_time_ms(), 2);
        assert_eq!(Density::Kbit16.capacity(), 2048);
        assert_eq!(Density::Kbit16.max_address(), 2047);
        assert_eq!(Density::Kbit16.store_time_ms(), 25);
        assert_eq!(Density::Kbit16.recall_time_ms(), 5);
        assert_eq!(Density::default(), Density::Kbit4);
    }

    #[test]
    fn test_status_bits() {
        let mut status = Status::new();
        assert_eq!(status.bits(), 0x00);
        assert!(!status.array_modified());
        assert_eq!(status.block_protect(), BlockProtect::None);
        assert!(!status.auto_store());
        assert!(!status.event());

        status.set_block_protect(BlockProtect::Upper1_8);
        status.set_auto_store(true);
        status.set_event(true);
        assert_eq!(status.bits(), 0b0001_0011);
        assert_eq!(status.block_protect(), BlockProtect::Upper1_8);
        assert!(status.auto_store());
        assert!(status.event());

        status.set_block_protect(BlockProtect::None);
        status.set_auto_store(false);
        status.set_event(false);
        assert_eq!(status.bits(), 0x00);

        // The AM bit is read-only and is decoded from the raw register value.
        let status = Status::from(0b1000_0000);
        assert!(status.array_modified());
        assert_eq!(status.bits(), 0x80);
        assert_eq!(u8::from(status), 0x80);
    }

    #[test]
    fn test_block_protect_bits() {
        assert_eq!(BlockProtect::default(), BlockProtect::None);
        for bits in 0..=7 {
            assert_eq!(BlockProtect::from_bits(bits).bits(), bits);
        }
        assert_eq!(
            BlockProtect::from_bits(0b1111_1010),
            BlockProtect::Upper1_32
        );
    }

    #[test]
    fn test_block_protect_ranges() {
        assert_eq!(BlockProtect::None.protected_range(Density::Kbit4), None);
        for (block_protect, range) in [
            (BlockProtect::Upper1_64, 0x1F8..=0x1FF),
            (BlockProtect::Upper1_32, 0x1F0..=0x1FF),
            (BlockProtect::Upper1_16, 0x1E0..=0x1FF),
            (BlockProtect::Upper1_8, 0x1C0..=0x1FF),
            (BlockProtect::Upper1_4, 0x180..=0x1FF),
            (BlockProtect::Upper1_2, 0x100..=0x1FF),
            (BlockProtect::Whole, 0x000..=0x1FF),
        ] {
            assert_eq!(
                block_protect.protected_range(Density::Kbit4),
                Some(range.clone())
            );
            assert!(block_protect.is_protected(Density::Kbit4, *range.start()));
            assert!(block_protect.is_protected(Density::Kbit4, *range.end()));
        }

        for (block_protect, range) in [
            (BlockProtect::Upper1_64, 0x7E0..=0x7FF),
            (BlockProtect::Upper1_32, 0x7C0..=0x7FF),
            (BlockProtect::Upper1_16, 0x780..=0x7FF),
            (BlockProtect::Upper1_8, 0x700..=0x7FF),
            (BlockProtect::Upper1_4, 0x600..=0x7FF),
            (BlockProtect::Upper1_2, 0x400..=0x7FF),
            (BlockProtect::Whole, 0x000..=0x7FF),
        ] {
            assert_eq!(
                block_protect.protected_range(Density::Kbit16),
                Some(range.clone())
            );
            assert!(block_protect.is_protected(Density::Kbit16, *range.start()));
            assert!(block_protect.is_protected(Density::Kbit16, *range.end()));
        }

        assert!(!BlockProtect::Upper1_64.is_protected(Density::Kbit4, 0x1F7));
        assert!(!BlockProtect::None.is_protected(Density::Kbit4, 0x1FF));
        assert!(!BlockProtect::None.is_protected(Density::Kbit16, 0x7FF));
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read() {
        let mut dev = device(&[I2cTrans::write_read(
            SRAM,
            vec![0x01, 0x00],
            vec![0x11, 0x22, 0x33],
        )]);
        let mut buffer = [0_u8; 3];
        dev.read(0x0100, &mut buffer).await.unwrap();
        assert_eq!(buffer, [0x11, 0x22, 0x33]);
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read_16() {
        let mut dev = device_16(&[I2cTrans::write_read(SRAM, vec![0x07, 0xFF], vec![0x42])]);
        let mut buffer = [0_u8; 1];
        dev.read(0x07FF, &mut buffer).await.unwrap();
        assert_eq!(buffer, [0x42]);
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read_with_error() {
        let mut dev = device(&[I2cTrans::write_read(SRAM, vec![0x00, 0x00], vec![0x00])
            .with_error(I2cErrorKind::Other)]);
        let mut buffer = [0_u8; 1];
        let error = dev.read(0x0000, &mut buffer).await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Other)));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read_out_of_bounds() {
        let mut dev = device(&[]);
        let mut buffer = [0_u8; 2];
        let error = dev.read(0x01FF, &mut buffer).await.unwrap_err();
        assert!(matches!(
            error,
            Error::OutOfBounds {
                address: 0x01FF,
                length: 2,
                capacity: 512
            }
        ));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read_empty() {
        let mut dev = device(&[]);
        let mut buffer: [u8; 0] = [];
        dev.read(0x0200, &mut buffer).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write() {
        let mut dev = device(&[I2cTrans::write(SRAM, vec![0x00, 0x10, 0xAA, 0xBB, 0xCC])]);
        dev.write(0x0010, &[0xAA, 0xBB, 0xCC]).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_multiple_chunks() {
        // 40 bytes are transferred as a 32 byte chunk followed by an 8 byte chunk.
        let data: [u8; 40] = core::array::from_fn(|index| u8::try_from(index).unwrap());
        let mut first = vec![0x00, 0x00];
        first.extend_from_slice(&data[..32]);
        let mut second = vec![0x00, 0x20];
        second.extend_from_slice(&data[32..]);
        let mut dev = device(&[I2cTrans::write(SRAM, first), I2cTrans::write(SRAM, second)]);
        dev.write(0x0000, &data).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_with_error() {
        let mut dev =
            device(
                &[I2cTrans::write(SRAM, vec![0x00, 0x00, 0x5A]).with_error(I2cErrorKind::Other)],
            );
        let error = dev.write(0x0000, &[0x5A]).await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Other)));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_out_of_bounds() {
        let mut dev = device(&[]);
        let error = dev.write(0x01FF, &[0x00, 0x01]).await.unwrap_err();
        assert!(matches!(
            error,
            Error::OutOfBounds {
                address: 0x01FF,
                length: 2,
                capacity: 512
            }
        ));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_empty() {
        let mut dev = device(&[]);
        let data: [u8; 0] = [];
        dev.write(0x0200, &data).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_read_byte() {
        let mut dev = device(&[I2cTrans::write_read(SRAM, vec![0x00, 0x2A], vec![0x99])]);
        assert_eq!(dev.read_byte(0x002A).await.unwrap(), 0x99);
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_byte() {
        let mut dev = device(&[I2cTrans::write(SRAM, vec![0x00, 0x2A, 0x42])]);
        dev.write_byte(0x002A, 0x42).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_status() {
        let mut dev = device(&[I2cTrans::read(CONTROL, vec![0b1001_1011])]);
        let status = dev.status().await.unwrap();
        assert!(status.array_modified());
        assert_eq!(status.block_protect(), BlockProtect::Upper1_2);
        assert!(status.auto_store());
        assert!(status.event());
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_status_with_error() {
        let mut dev =
            device(&[I2cTrans::read(CONTROL, vec![0x00]).with_error(I2cErrorKind::Other)]);
        let error = dev.status().await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Other)));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_status() {
        let mut status = Status::new();
        status.set_block_protect(BlockProtect::Upper1_16);
        status.set_auto_store(true);

        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x00, 0b0000_1110])]);
        dev.write_status(status).await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_status_with_error() {
        let mut dev =
            device(&[I2cTrans::write(CONTROL, vec![0x00, 0x00]).with_error(I2cErrorKind::Other)]);
        let error = dev.write_status(Status::new()).await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Other)));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_modify_status() {
        let mut dev = device(&[
            I2cTrans::read(CONTROL, vec![0x00]),
            I2cTrans::write(CONTROL, vec![0x00, 0b0000_0011]),
        ]);
        dev.modify_status(|status| {
            status.set_auto_store(true);
            status.set_event(true);
        })
        .await
        .unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_store() {
        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x55, 0x33])]);
        dev.store().await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_recall() {
        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x55, 0xDD])]);
        dev.recall().await.unwrap();
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_command_with_error() {
        let mut dev =
            device(&[I2cTrans::write(CONTROL, vec![0x55, 0x33]).with_error(I2cErrorKind::Other)]);
        let error = dev.store().await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Other)));
        dev.i2c.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_store_and_wait() {
        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x55, 0x33])]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(8)]);
        dev.store_and_wait(&mut delay).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_store_and_wait_16() {
        let mut dev = device_16(&[I2cTrans::write(CONTROL, vec![0x55, 0x33])]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(25)]);
        dev.store_and_wait(&mut delay).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_recall_and_wait() {
        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x55, 0xDD])]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(2)]);
        dev.recall_and_wait(&mut delay).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_recall_and_wait_16() {
        let mut dev = device_16(&[I2cTrans::write(CONTROL, vec![0x55, 0xDD])]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(5)]);
        dev.recall_and_wait(&mut delay).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_write_status_and_wait() {
        let mut dev = device(&[I2cTrans::write(CONTROL, vec![0x00, 0x02])]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(1)]);
        let mut status = Status::new();
        status.set_auto_store(true);
        dev.write_status_and_wait(status, &mut delay).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_wait_ready_immediate() {
        let mut dev = device(&[I2cTrans::read(CONTROL, vec![0x80])]);
        let mut delay = CheckedDelay::new(&[]);
        dev.wait_ready(&mut delay, 10).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_wait_ready_after_busy() {
        let mut dev = device(&[
            I2cTrans::read(CONTROL, vec![0x80])
                .with_error(I2cErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)),
            I2cTrans::read(CONTROL, vec![0x80]),
        ]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(1)]);
        dev.wait_ready(&mut delay, 10).await.unwrap();
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_wait_ready_timeout() {
        let mut dev = device(&[
            I2cTrans::read(CONTROL, vec![0x80])
                .with_error(I2cErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)),
            I2cTrans::read(CONTROL, vec![0x80])
                .with_error(I2cErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)),
        ]);
        let mut delay = CheckedDelay::new(&[DelayTrans::delay_ms(1), DelayTrans::delay_ms(1)]);
        let error = dev.wait_ready(&mut delay, 2).await.unwrap_err();
        assert!(matches!(error, Error::Timeout));
        dev.i2c.done();
        delay.done();
    }

    #[cfg_attr(feature = "async", tokio::test)]
    #[cfg_attr(not(feature = "async"), test)]
    async fn test_wait_ready_with_error() {
        let mut dev = device(&[I2cTrans::read(CONTROL, vec![0x80]).with_error(I2cErrorKind::Bus)]);
        let mut delay = CheckedDelay::new(&[]);
        let error = dev.wait_ready(&mut delay, 10).await.unwrap_err();
        assert!(matches!(error, Error::I2c(I2cErrorKind::Bus)));
        dev.i2c.done();
        delay.done();
    }

    /// Minimal `embedded_hal::i2c::Error` implementation used to verify that
    /// [`embedded_hal::i2c::Error::kind`] is forwarded by [`Error`].
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct TestI2cError(I2cErrorKind);

    impl embedded_hal::i2c::Error for TestI2cError {
        fn kind(&self) -> I2cErrorKind {
            self.0
        }
    }

    #[test]
    fn test_error_kind() {
        assert_eq!(
            Error::<TestI2cError>::I2c(TestI2cError(I2cErrorKind::Bus)).kind(),
            I2cErrorKind::Bus
        );
        assert_eq!(
            Error::<TestI2cError>::OutOfBounds {
                address: 0x0200,
                length: 1,
                capacity: 512
            }
            .kind(),
            I2cErrorKind::Other
        );
        assert_eq!(Error::<TestI2cError>::Timeout.kind(), I2cErrorKind::Other);
    }
}

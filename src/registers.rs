//! Register, op code and bit definitions for the 47L04/47C04/47L16/47C16 EERAM.
//!
//! The `47XXX` family is divided into two functional units that are selected by
//! the 4-bit op code embedded in the I2C control byte: the SRAM array (op code
//! `1010`) and the control registers (op code `0011`). Each unit therefore lives
//! at its own 7-bit I2C address, derived from the `A2`/`A1` chip-select pins as
//! described in [`Address`].

use core::ops::RangeInclusive;

/// Op code selecting the SRAM array in the I2C control byte.
pub const OP_SRAM: u8 = 0b1010;

/// Op code selecting the control registers in the I2C control byte.
pub const OP_CONTROL: u8 = 0b0011;

/// Address of the `STATUS` register inside the control register space.
pub const STATUS_ADDRESS: u8 = 0x00;

/// Address of the `COMMAND` register inside the control register space.
pub const COMMAND_ADDRESS: u8 = 0x55;

/// `COMMAND` register value that initiates a Software Store (SRAM to EEPROM).
pub const COMMAND_STORE: u8 = 0x33;

/// `COMMAND` register value that initiates a Software Recall (EEPROM to SRAM).
pub const COMMAND_RECALL: u8 = 0xDD;

/// Duration of a `STATUS` register write cycle (`TWC`) in milliseconds.
pub const STATUS_WRITE_TIME_MS: u32 = 1;

/// I2C chip-select strapping of the `A2` and `A1` pins.
///
/// Up to four devices can share a single bus by strapping these pins
/// differently. Both pins are pulled down internally, so `A2LowA1Low` is also
/// the strapping of a device with unconnected address pins.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Address {
    /// `A2` low, `A1` low: SRAM at `0x50`, control registers at `0x18`.
    #[default]
    A2LowA1Low = 0b00,
    /// `A2` low, `A1` high: SRAM at `0x52`, control registers at `0x1A`.
    A2LowA1High = 0b01,
    /// `A2` high, `A1` low: SRAM at `0x54`, control registers at `0x1C`.
    A2HighA1Low = 0b10,
    /// `A2` high, `A1` high: SRAM at `0x56`, control registers at `0x1E`.
    A2HighA1High = 0b11,
}

impl Address {
    /// Creates an [`Address`] from the logic levels of the address pins.
    #[must_use]
    pub const fn from_pins(a2: bool, a1: bool) -> Self {
        match (a2, a1) {
            (false, false) => Self::A2LowA1Low,
            (false, true) => Self::A2LowA1High,
            (true, false) => Self::A2HighA1Low,
            (true, true) => Self::A2HighA1High,
        }
    }

    /// Returns the 7-bit I2C address of the SRAM array for this strapping.
    #[must_use]
    pub const fn sram(self) -> u8 {
        (OP_SRAM << 3) | ((self as u8) << 1)
    }

    /// Returns the 7-bit I2C address of the control registers for this strapping.
    #[must_use]
    pub const fn control(self) -> u8 {
        (OP_CONTROL << 3) | ((self as u8) << 1)
    }
}

/// Density (SRAM array size) of the device.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Density {
    /// 47L04/47C04: 4 Kbit, organized as 512 x 8 bits.
    #[default]
    Kbit4,
    /// 47L16/47C16: 16 Kbit, organized as 2,048 x 8 bits.
    Kbit16,
}

impl Density {
    /// Returns the number of bytes in the SRAM array.
    #[must_use]
    pub const fn capacity(self) -> u16 {
        match self {
            Self::Kbit4 => 512,
            Self::Kbit16 => 2048,
        }
    }

    /// Returns the highest addressable SRAM array address.
    #[must_use]
    pub const fn max_address(self) -> u16 {
        self.capacity() - 1
    }

    /// Returns the maximum Store operation duration (`TSTORE`) in milliseconds.
    #[must_use]
    pub const fn store_time_ms(self) -> u32 {
        match self {
            Self::Kbit4 => 8,
            Self::Kbit16 => 25,
        }
    }

    /// Returns the maximum Recall operation duration (`TRECALL`) in milliseconds.
    #[must_use]
    pub const fn recall_time_ms(self) -> u32 {
        match self {
            Self::Kbit4 => 2,
            Self::Kbit16 => 5,
        }
    }
}

/// Software write protection (`BP2`..`BP0`) of the SRAM array.
///
/// The protected region always starts at the top of the array; its size depends
/// on both the code and the device density. See
/// [`BlockProtect::protected_range`].
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BlockProtect {
    /// Entire array is writable.
    #[default]
    None = 0b000,
    /// Upper 1/64 of the array is write-protected.
    Upper1_64 = 0b001,
    /// Upper 1/32 of the array is write-protected.
    Upper1_32 = 0b010,
    /// Upper 1/16 of the array is write-protected.
    Upper1_16 = 0b011,
    /// Upper 1/8 of the array is write-protected.
    Upper1_8 = 0b100,
    /// Upper 1/4 of the array is write-protected.
    Upper1_4 = 0b101,
    /// Upper 1/2 of the array is write-protected.
    Upper1_2 = 0b110,
    /// Entire array is write-protected.
    Whole = 0b111,
}

impl BlockProtect {
    /// Returns the raw `BP2`..`BP0` bit pattern.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self as u8
    }

    /// Decodes a raw `BP2`..`BP0` bit pattern, ignoring the upper five bits.
    #[must_use]
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 0b111 {
            0b001 => Self::Upper1_64,
            0b010 => Self::Upper1_32,
            0b011 => Self::Upper1_16,
            0b100 => Self::Upper1_8,
            0b101 => Self::Upper1_4,
            0b110 => Self::Upper1_2,
            0b111 => Self::Whole,
            _ => Self::None,
        }
    }

    /// Returns the inclusive range of write-protected SRAM addresses, if any.
    #[must_use]
    pub const fn protected_range(self, density: Density) -> Option<RangeInclusive<u16>> {
        let capacity = density.capacity();
        let length = match self {
            Self::None => return None,
            Self::Upper1_64 => capacity / 64,
            Self::Upper1_32 => capacity / 32,
            Self::Upper1_16 => capacity / 16,
            Self::Upper1_8 => capacity / 8,
            Self::Upper1_4 => capacity / 4,
            Self::Upper1_2 => capacity / 2,
            Self::Whole => capacity,
        };
        Some((capacity - length)..=(capacity - 1))
    }

    /// Returns `true` if `address` falls inside the write-protected region.
    #[must_use]
    pub fn is_protected(self, density: Density, address: u16) -> bool {
        self.protected_range(density)
            .is_some_and(|range| range.contains(&address))
    }
}

/// Contents of the `STATUS` register.
///
/// | Bit | Name | Description |
/// | --- | ---- | ----------- |
/// | 7 | `AM` | Array modified (read-only, volatile) |
/// | 6:5 | - | Unimplemented, read as `0` |
/// | 4:2 | `BP2`..`BP0` | Block protect (nonvolatile) |
/// | 1 | `ASE` | Auto-store enable (nonvolatile) |
/// | 0 | `EVENT` | Hardware store event detected (nonvolatile) |
///
/// The `AM` bit is set by the device whenever a data byte is written to the SRAM
/// array and is cleared when a Store or Recall operation completes. It must be
/// set for the Auto-Store and Hardware Store functions to run.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(u8);

impl Status {
    /// Mask of the `AM` (array modified) bit.
    pub const AM: u8 = 0b1000_0000;
    /// Mask of the `BP2`..`BP0` (block protect) bits.
    pub const BP_MASK: u8 = 0b0001_1100;
    /// Offset of the `BP2`..`BP0` (block protect) bits.
    pub const BP_OFFSET: u8 = 2;
    /// Mask of the `ASE` (auto-store enable) bit.
    pub const ASE: u8 = 0b0000_0010;
    /// Mask of the `EVENT` bit.
    pub const EVENT: u8 = 0b0000_0001;

    /// Creates a `STATUS` value with all writable bits cleared (`0x00`), which
    /// is the power-on reset value.
    #[must_use]
    pub const fn new() -> Self {
        Self(0)
    }

    /// Returns the raw register value.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }

    /// Returns `true` if the SRAM array has been modified since the last Store
    /// or Recall operation (`AM`).
    #[must_use]
    pub const fn array_modified(self) -> bool {
        self.0 & Self::AM != 0
    }

    /// Returns the configured software write protection (`BP2`..`BP0`).
    #[must_use]
    pub const fn block_protect(self) -> BlockProtect {
        BlockProtect::from_bits((self.0 & Self::BP_MASK) >> Self::BP_OFFSET)
    }

    /// Sets the software write protection (`BP2`..`BP0`).
    pub fn set_block_protect(&mut self, block_protect: BlockProtect) {
        self.0 = (self.0 & !Self::BP_MASK) | (block_protect.bits() << Self::BP_OFFSET);
    }

    /// Returns `true` if the Auto-Store function is enabled (`ASE`).
    #[must_use]
    pub const fn auto_store(self) -> bool {
        self.0 & Self::ASE != 0
    }

    /// Enables or disables the Auto-Store function (`ASE`).
    pub fn set_auto_store(&mut self, enabled: bool) {
        if enabled {
            self.0 |= Self::ASE;
        } else {
            self.0 &= !Self::ASE;
        }
    }

    /// Returns `true` if an external event was detected on the `HS` pin (`EVENT`).
    #[must_use]
    pub const fn event(self) -> bool {
        self.0 & Self::EVENT != 0
    }

    /// Sets or clears the `EVENT` flag.
    pub fn set_event(&mut self, detected: bool) {
        if detected {
            self.0 |= Self::EVENT;
        } else {
            self.0 &= !Self::EVENT;
        }
    }
}

impl From<u8> for Status {
    fn from(bits: u8) -> Self {
        Self(bits)
    }
}

impl From<Status> for u8 {
    fn from(status: Status) -> Self {
        status.bits()
    }
}

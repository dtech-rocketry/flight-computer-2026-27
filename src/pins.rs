//! Pin assignments for the TBeam S3 (LilyGo T-Beam Supreme).
//!
//! Verified against LilyGo's reference `utilities.h` for
//! `T_BEAM_S3_SUPREME_SX1262` (LilyGo-LoRa-Series repo, examples/PMU).

/// PMU/RTC I2C bus (AXP2101 power management IC).
pub const PMU_SDA: u8 = 42;
pub const PMU_SCL: u8 = 41;
pub const PMU_IRQ: u8 = 40;

/// AXP2101 I2C address (fixed by the chip).
pub const PMU_I2C_ADDRESS: u8 = 0x34;

/// Main peripheral I2C bus (OLED, sensors). Separate from the PMU bus.
pub const OLED_SDA: u8 = 17;
pub const OLED_SCL: u8 = 18;

/// SH1106 I2C address. T-Beam Supreme sub-variants (VHF/UHF) wire the
/// display to either 0x3D or 0x3C, with a QMC6310N magnetometer on the
/// other address -- probe both at init rather than assuming one.
pub const OLED_I2C_ADDRESS_PRIMARY: u8 = 0x3D;
pub const OLED_I2C_ADDRESS_FALLBACK: u8 = 0x3C;

/// LoRa radio BUSY signal (SX1262). Not a status LED -- the Supreme has no
/// board-level status LED exposed in LilyGo's reference pin map. If you wire
/// up your own bring-up LED, pick a free GPIO and avoid this one.
pub const LORA_BUSY: u8 = 4;

/// LoRa SX1262 SPI bus + control lines. Verified against Meshtastic's
/// `variants/esp32s3/tbeam-s3-core/variant.h`, which targets this same
/// board (confirmed by matching `I2C_SDA1`/`SCL1`/`PMU_IRQ` above).
pub const LORA_SCK: u8 = 12;
pub const LORA_MISO: u8 = 13;
pub const LORA_MOSI: u8 = 11;
pub const LORA_NSS: u8 = 10;
pub const LORA_RESET: u8 = 5;
pub const LORA_DIO1: u8 = 1;

/// Pololu DRV8838 motor driver (user-confirmed wiring from Arduino bring-up,
/// see `hardware/arduino/motor-test/motor_test.ino` and
/// `docs/project-recap.md`). Not yet wired into the Rust flight-computer
/// firmware -- the motor has not been confirmed to spin, and VCC/ground
/// continuity at the driver has not been verified. Do not add a Rust
/// motor-driver module until that bring-up is confirmed on hardware.
pub const MOTOR_EN: u8 = 38;
pub const MOTOR_PH: u8 = 39;
pub const MOTOR_NSLEEP: u8 = 21;

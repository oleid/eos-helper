use crate::types::DataType;
use thiserror::Error;
use tokio_modbus::prelude::*;

#[derive(Error, Debug)]
pub enum Error {
    #[error("Modbus communication error: {0}")]
    Modbus(String),
    #[error("Modbus protocol error: {0}")]
    ModbusException(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error("Failed to parse device configuration: {0}")]
    Config(#[from] toml::de::Error),
    #[error("Serial port error: {0}")]
    Serial(#[from] tokio_serial::Error),
    #[error("Sensor with name '{0}' was not found in the device configuration. Please check the 'sensors' or 'settings' sections.")]
    SensorNotFound(String),
    #[error("Write verification failed for register {address} of sensor '{sensor}'. The value read back did not match the written value after retries.")]
    VerificationFailed { address: u16, sensor: String },
    #[error("Required register {address} for sensor '{sensor}' is missing from the polled memory map. This usually indicates an internal logic error in block polling.")]
    MissingRegister { address: u16, sensor: String },
    #[error("Insufficient registers provided to parse sensor '{sensor}' as {data_type:?}. Expected {expected} registers, but only {actual} were provided.")]
    InsufficientRegisters {
        sensor: String,
        data_type: DataType,
        expected: usize,
        actual: usize,
    },
    #[error("Encoding error for sensor '{sensor}': {message}")]
    EncodingError { sensor: String, message: String },
    #[error("Configuration mismatch for sensor '{sensor}': {message}")]
    ConfigMismatch { sensor: String, message: String },
    #[error("Invalid connection configuration: either TTY (RTU) or Host (TCP) must be specified")]
    InvalidConnectionConfig,
    #[error("Sensor '{sensor}' has no register address to read or write. Negative addresses are placeholders for missing values and cannot be read or written.")]
    NoWritableAddress { sensor: String },
    #[error("Write address conflict: sensors '{first}' and '{second}' both write to register address {address} of the same type. Each register can take one direct write per call.")]
    WriteAddressConflict {
        address: u16,
        object_type: crate::types::ModbusObjectType,
        first: String,
        second: String,
    },
    #[error("Invalid register address {address} for sensor '{sensor}': addresses must be between 0 and 65535.")]
    AddressOutOfRange { sensor: String, address: i32 },
    #[error("Bitmask of sensor '{sensor}' is {mask:#X}, which does not fit in a 16-bit register. The mask must be 0xFFFF or smaller.")]
    BitmaskTooWide { sensor: String, mask: u64 },
    #[error("Invalid TCP address: {0}")]
    AddrParse(#[from] std::net::AddrParseError),
}

pub(crate) fn map_modbus_err(e: tokio_modbus::Error) -> Error {
    Error::Modbus(e.to_string())
}

pub(crate) fn map_exception_err(e: ExceptionCode) -> Error {
    Error::ModbusException(format!("Modbus exception: {:?}", e))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_internal_error_mapping() {
        let exc = map_exception_err(ExceptionCode::IllegalFunction);
        match exc {
            Error::ModbusException(s) => assert!(s.contains("IllegalFunction")),
            _ => panic!("Expected Modbus exception error"),
        }

        let mb_err = map_modbus_err(tokio_modbus::Error::Transport(std::io::Error::other(
            "Generic error",
        )));
        match mb_err {
            Error::Modbus(s) => assert!(s.contains("Generic error")),
            _ => panic!("Expected Modbus error"),
        }
    }
}

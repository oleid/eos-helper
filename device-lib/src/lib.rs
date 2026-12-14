pub mod adapter;
pub mod config;
pub mod device;
pub mod error;
pub mod factory;
pub mod interface;
pub mod mock;
pub mod sensor;
pub mod types;

pub use adapter::{ModbusRtuAdapter, ModbusTcpAdapter};
pub use config::{DeviceConfig, RawSensorDefinition, SensorDefaults};
pub use device::{DeviceParameters, ModbusDevice};
pub use error::Error;
pub use factory::{create_device, DeviceArgs};
pub use interface::RegisterInterface;
pub use mock::MockRegisterInterface;
pub use sensor::SensorDefinition;
pub use types::*;

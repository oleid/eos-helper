use crate::{
    DeviceConfig, Error, ModbusDevice, ModbusRtuAdapter, ModbusTcpAdapter, RegisterInterface,
};
use std::path::PathBuf;

/// Arguments for creating a `ModbusDevice`.
#[derive(Debug, Clone)]
pub struct DeviceArgs {
    /// Path to the TOML configuration file
    pub config_path: PathBuf,
    /// Modbus RTU: Serial port path (e.g. /dev/ttyUSB0)
    pub tty: Option<String>,
    /// Modbus RTU: Baud rate
    pub baud: u32,
    /// Modbus RTU: Slave ID
    pub slave: u8,
    /// Modbus TCP: Host address (e.g. 192.168.1.100)
    pub host: Option<String>,
    /// Modbus TCP: Port
    pub port: u16,
}

/// Factory function to create and initialize a `ModbusDevice`.
pub async fn create_device(args: DeviceArgs) -> Result<ModbusDevice, Error> {
    let config_content = std::fs::read_to_string(&args.config_path).map_err(|e| {
        std::io::Error::new(
            e.kind(),
            format!(
                "Failed to read config file '{}': {}",
                args.config_path.display(),
                e
            ),
        )
    })?;

    let config: DeviceConfig = toml::from_str(&config_content)?;
    let sensors = config.resolve()?;

    let interface: Box<dyn RegisterInterface> = if let Some(tty) = args.tty {
        Box::new(ModbusRtuAdapter::new(&tty, args.baud, args.slave).await?)
    } else if let Some(host) = args.host {
        let addr = format!("{}:{}", host, args.port).parse()?;
        Box::new(ModbusTcpAdapter::new(addr).await?)
    } else {
        return Err(Error::InvalidConnectionConfig);
    };

    Ok(ModbusDevice::new(interface, sensors))
}

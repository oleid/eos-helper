use async_trait::async_trait;
use device_lib::{DeviceConfig, Error, ModbusDevice, RegisterInterface, SensorValue};
use std::collections::HashMap;
use std::sync::Arc;
use tokio::sync::Mutex;

#[derive(Clone)]
struct StatefulMock {
    registers: Arc<Mutex<HashMap<u16, u16>>>,
}

#[async_trait]
impl RegisterInterface for StatefulMock {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let regs = self.registers.lock().await;
        let mut values = Vec::new();
        for i in 0..count {
            // Return 0 for registers not in the mock instead of erroring
            values.push(regs.get(&(address + i)).copied().unwrap_or(0));
        }
        Ok(values)
    }

    async fn read_input_registers(&self, _address: u16, _count: u16) -> Result<Vec<u16>, Error> {
        Ok(vec![0; _count as usize])
    }

    async fn read_coils(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }

    async fn read_discrete_inputs(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }

    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        regs.insert(address, value);
        Ok(())
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        for (i, &v) in values.iter().enumerate() {
            regs.insert(address + i as u16, v);
        }
        Ok(())
    }

    async fn write_coil(&self, _address: u16, _value: bool) -> Result<(), Error> {
        Ok(())
    }
}

#[tokio::test]
async fn test_integration_device_definition() {
    // 1. Load the configuration
    let config_content =
        std::fs::read_to_string("../eos-agent/assets/Sunsynk-3phase-device_definition.toml")
            .expect("Failed to read the Deye device definition");
    let config: DeviceConfig =
        toml::from_str(&config_content).expect("Failed to parse the Deye device definition");

    let sensors = config
        .resolve()
        .expect("Failed to resolve device configuration");
    let registers = Arc::new(Mutex::new(HashMap::new()));
    let mock = StatefulMock {
        registers: Arc::clone(&registers),
    };
    let device = ModbusDevice::new(Box::new(mock.clone()), sensors);

    // 2. Reading Tests

    // Scenario A: U16 / 0.1 scale (Inverter L1 voltage, addr 627)
    registers.lock().await.insert(627, 2305); // 230.5V

    // Scenario B: I16 / -1 scale (Inverter L1 power, addr 633)
    registers.lock().await.insert(633, 1000); // -1000W (since scale is -1)

    // Scenario C: U32 / 0.1 scale / firmware word order (Total PV Energy, addr 534)
    // The firmware places the low word at the lower register address.
    // 0x0100ABCD -> 16821197 (Decimal)
    // 16821197 * 0.1 = 1682119.7
    // low word = 0xABCD at 534, high word = 0x0100 at 535
    {
        let mut r = registers.lock().await;
        r.insert(534, 0xABCD);
        r.insert(535, 0x0100);
    }

    // Scenario D: Boolean / Bitmask (Grid Connected, addr 552, bit 2)
    registers.lock().await.insert(552, 1 << 2);

    // Scenario G: Mapped Sensor (Battery 1 Manufacturer, addr 229)
    registers.lock().await.insert(229, 5); // 5 -> Deye_HV

    let values = device.read_all().await.expect("Failed to read all sensors");

    // Assertions
    if let Some(SensorValue::Float(v)) = values.get("Inverter L1 voltage") {
        assert!((v - 230.5).abs() < 0.001);
    } else {
        panic!(
            "Missing or invalid Inverter L1 voltage: {:?}",
            values.get("Inverter L1 voltage")
        );
    }

    if let Some(SensorValue::Integer(v)) = values.get("Inverter L1 power") {
        assert_eq!(*v, -1000);
    } else {
        panic!(
            "Missing or invalid Inverter L1 power: {:?}",
            values.get("Inverter L1 power")
        );
    }

    if let Some(SensorValue::Float(v)) = values.get("Total PV Energy") {
        assert!((v - 1682119.7).abs() < 0.001);
    } else {
        panic!(
            "Missing or invalid Total PV Energy: {:?}",
            values.get("Total PV Energy")
        );
    }

    assert_eq!(
        values.get("Grid Connected"),
        Some(&SensorValue::Boolean(true))
    );
    assert_eq!(
        values.get("Battery 1 Manufacturer"),
        Some(&SensorValue::Text("Deye_HV".into()))
    );

    // Scenario H: Exercise other mock methods for coverage
    mock.read_input_registers(0, 1)
        .await
        .expect("mock call succeeds");
    mock.read_coils(0, 1).await.expect("mock call succeeds");
    mock.read_discrete_inputs(0, 1)
        .await
        .expect("mock call succeeds");
    mock.write_coil(0, true).await.expect("mock call succeeds");
    mock.write_registers(0, &[0])
        .await
        .expect("mock call succeeds");

    // 3. Writing Tests

    // Scenario E: Scaling Write (Export Limit power, addr 143, scale 10)
    device
        .write_and_verify("Export Limit power", SensorValue::Float(5000.0))
        .await
        .expect("Failed to write Export Limit power");
    assert_eq!(registers.lock().await.get(&143).copied(), Some(500)); // 5000 / 10 = 500

    // Scenario F: Direct Write (Battery Capacity, addr 102, scale 1.0)
    device
        .write_and_verify("Battery Capacity", SensorValue::Unsigned(200))
        .await
        .expect("Failed to write Battery Capacity");
    assert_eq!(registers.lock().await.get(&102).copied(), Some(200));

    // 4. Edge Cases

    // Write value too large for U16
    // Sensor "Battery Capacity" is U16.
    let result = device
        .write_and_verify("Battery Capacity", SensorValue::Unsigned(70000))
        .await;
    // A value above the range of the data type is an encoding error
    // before the write. The register keeps its previous value.
    assert!(result.is_err());
    assert!(matches!(result, Err(Error::EncodingError { .. })));
    assert_eq!(registers.lock().await.get(&102).copied(), Some(200));

    // Non-existent sensor
    let result = device
        .write_and_verify("Non Existent", SensorValue::Unsigned(100))
        .await;
    assert!(matches!(result, Err(Error::SensorNotFound(_))));
}

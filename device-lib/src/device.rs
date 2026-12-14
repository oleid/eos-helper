use crate::error::Error;
use crate::interface::RegisterInterface;
use crate::sensor::SensorDefinition;
use crate::types::{ModbusObjectType, SensorValue};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashMap};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceParameters {
    #[serde(default = "default_max_block_size")]
    pub max_block_size: u16,
    #[serde(default = "default_write_verify_delay_ms")]
    pub write_verify_delay_ms: u64,
    #[serde(default = "default_max_retries")]
    pub max_retries: u8,
}

fn default_max_block_size() -> u16 {
    100
}
fn default_write_verify_delay_ms() -> u64 {
    500
}
fn default_max_retries() -> u8 {
    3
}

impl Default for DeviceParameters {
    fn default() -> Self {
        Self {
            max_block_size: default_max_block_size(),
            write_verify_delay_ms: default_write_verify_delay_ms(),
            max_retries: default_max_retries(),
        }
    }
}

/// Represents a device that uses a RegisterInterface.
pub struct ModbusDevice {
    pub interface: Box<dyn RegisterInterface>,
    pub sensors: Vec<SensorDefinition>,
    pub parameters: DeviceParameters,
    /// The device lock: it serializes the whole write_sensors
    /// sequence, so the read-modify-write of a bitmask register is
    /// atomic. The adapter mutex serializes single frames only; two
    /// concurrent writers on one bitmask register would otherwise
    /// both read the old value and lose one bit update. Lock order
    /// stays consistent: the device lock first, the adapter lock per
    /// frame inside it. The adapter never takes the device lock, so
    /// no cycle can form.
    write_lock: tokio::sync::Mutex<()>,
}

impl ModbusDevice {
    pub fn new(interface: Box<dyn RegisterInterface>, sensors: Vec<SensorDefinition>) -> Self {
        Self {
            interface,
            sensors,
            parameters: DeviceParameters::default(),
            write_lock: tokio::sync::Mutex::new(()),
        }
    }

    pub fn with_parameters(mut self, parameters: DeviceParameters) -> Self {
        self.parameters = parameters;
        self
    }

    /// Returns true if a register with the given name exists.
    pub fn has_register(&self, name: &str) -> bool {
        self.sensors.iter().any(|s| s.name == name)
    }

    /// Returns a set of all register names available on the device.
    pub fn register_names(&self) -> BTreeSet<String> {
        self.sensors.iter().map(|s| s.name.clone()).collect()
    }

    /// Read all sensors from the device.
    pub async fn read_all(&self) -> Result<HashMap<String, SensorValue>, Error> {
        let mut results = HashMap::new();

        let mut by_type: HashMap<ModbusObjectType, Vec<&SensorDefinition>> = HashMap::new();
        for sensor in &self.sensors {
            by_type.entry(sensor.object_type).or_default().push(sensor);
        }

        for (obj_type, sensors) in by_type {
            match obj_type {
                ModbusObjectType::HoldingRegister | ModbusObjectType::InputRegister => {
                    let mut addresses_to_read: Vec<u16> = Vec::new();
                    for s in sensors.iter() {
                        for &a in s.address.iter().filter(|&&a| a >= 0) {
                            addresses_to_read.push(u16::try_from(a).map_err(|_| {
                                Error::AddressOutOfRange {
                                    sensor: s.name.clone(),
                                    address: a,
                                }
                            })?);
                        }
                    }
                    if addresses_to_read.is_empty() {
                        continue;
                    }
                    addresses_to_read.sort();
                    addresses_to_read.dedup();

                    let mut memory_map = HashMap::new();
                    let mut current_start = addresses_to_read[0];
                    let mut current_last = addresses_to_read[0];

                    for &addr in &addresses_to_read[1..] {
                        if addr - current_start < self.parameters.max_block_size {
                            current_last = addr;
                        } else {
                            self.read_registers_block(
                                obj_type,
                                current_start,
                                current_last - current_start + 1,
                                &mut memory_map,
                            )
                            .await?;
                            current_start = addr;
                            current_last = addr;
                        }
                    }
                    self.read_registers_block(
                        obj_type,
                        current_start,
                        current_last - current_start + 1,
                        &mut memory_map,
                    )
                    .await?;

                    for sensor in sensors {
                        let mut raw_values = Vec::new();
                        for &addr in &sensor.address {
                            if addr >= 0 {
                                if let Some(&val) = memory_map.get(&(addr as u16)) {
                                    raw_values.push(val);
                                } else {
                                    return Err(Error::MissingRegister {
                                        address: addr as u16,
                                        sensor: sensor.name.clone(),
                                    });
                                }
                            }
                        }
                        results.insert(sensor.name.clone(), sensor.parse(&raw_values)?);
                    }
                }
                ModbusObjectType::Coil | ModbusObjectType::DiscreteInput => {
                    for sensor in sensors {
                        let addr = first_address(sensor)?;
                        let val = match obj_type {
                            ModbusObjectType::Coil => {
                                let values = self.interface.read_coils(addr, 1).await?;
                                values.first().copied().ok_or_else(|| {
                                    Error::Modbus(
                                        "The interface returned an empty coil response".into(),
                                    )
                                })?
                            }
                            ModbusObjectType::DiscreteInput => {
                                let values = self.interface.read_discrete_inputs(addr, 1).await?;
                                values.first().copied().ok_or_else(|| {
                                    Error::Modbus(
                                        "The interface returned an empty discrete input response"
                                            .into(),
                                    )
                                })?
                            }
                            // The match above only runs for coil and
                            // discrete input types; this arm is an
                            // internal error, not a panic.
                            _ => {
                                return Err(Error::ConfigMismatch {
                                    sensor: sensor.name.clone(),
                                    message: "Object type is not a bit type".into(),
                                })
                            }
                        };
                        results.insert(sensor.name.clone(), SensorValue::Boolean(val));
                    }
                }
            }
        }
        Ok(results)
    }

    async fn read_registers_block(
        &self,
        obj_type: ModbusObjectType,
        start: u16,
        count: u16,
        memory_map: &mut HashMap<u16, u16>,
    ) -> Result<(), Error> {
        let mut retries = 0;
        loop {
            let res = match obj_type {
                ModbusObjectType::HoldingRegister => {
                    self.interface.read_registers(start, count).await
                }
                ModbusObjectType::InputRegister => {
                    self.interface.read_input_registers(start, count).await
                }
                // Block reads only run for register types; this arm
                // is an internal error, not a panic.
                _ => {
                    return Err(Error::ConfigMismatch {
                        sensor: "block read".to_string(),
                        message: format!("Object type {:?} is not a register type", obj_type),
                    })
                }
            };

            match res {
                Ok(values) => {
                    for (i, &val) in values.iter().enumerate() {
                        // The block must stay inside the address
                        // space; an overflow is an internal error.
                        let addr = start.checked_add(i as u16).ok_or_else(|| {
                            Error::AddressOutOfRange {
                                sensor: "block read".to_string(),
                                address: i32::from(start) + i as i32,
                            }
                        })?;
                        memory_map.insert(addr, val);
                    }
                    return Ok(());
                }
                Err(e) => {
                    // Only transport errors get a retry: a Modbus
                    // protocol exception (for example IllegalAddress)
                    // does not fix itself, so a retry cannot help.
                    let retriable = !matches!(e, Error::ModbusException(_));
                    if retriable && retries < self.parameters.max_retries {
                        retries += 1;
                        // The exponent saturates so a large retry
                        // count cannot overflow the delay.
                        let delay = 100u64.saturating_mul(2u64.saturating_pow(retries as u32 - 1));
                        tokio::time::sleep(std::time::Duration::from_millis(delay)).await;
                        continue;
                    }
                    return Err(e);
                }
            }
        }
    }

    pub async fn write_sensors(&self, updates: HashMap<String, SensorValue>) -> Result<(), Error> {
        // The device lock makes the whole read-modify-write sequence
        // atomic: the RMW read, the bit merge, and the write
        // run as one unit against concurrent writers. See the field
        // comment on write_lock for the lock order.
        let _write_guard = self.write_lock.lock().await;
        let mut register_updates: HashMap<u16, u16> = HashMap::new();
        let mut coil_updates: HashMap<u16, bool> = HashMap::new();
        let mut sensors_to_update = Vec::new();

        for (name, value) in updates {
            let sensor = self
                .sensors
                .iter()
                .find(|s| s.name == name)
                .ok_or_else(|| Error::SensorNotFound(name.clone()))?;
            sensors_to_update.push((sensor, value));
        }

        // Identify registers that need RMW (read-modify-write). The
        // map keeps the sensor name per address, so a direct write
        // on the same address can report a clear conflict.
        let mut rmw_sensors: HashMap<u16, String> = HashMap::new();
        for (sensor, _) in &sensors_to_update {
            if sensor.object_type == ModbusObjectType::HoldingRegister && sensor.bitmask.is_some() {
                let addr = first_address(sensor)?;
                rmw_sensors.insert(addr, sensor.name.clone());
            }
        }

        // Read current values for RMW
        let mut current_register_values = HashMap::new();
        for &addr in rmw_sensors.keys() {
            let vals = self.interface.read_registers(addr, 1).await?;
            let val = vals.first().copied().ok_or_else(|| {
                Error::Modbus("The interface returned an empty register response".to_string())
            })?;
            current_register_values.insert(addr, val);
        }

        // Direct writes are tracked per address and object type: two
        // direct writes on one address in one call are an error with
        // both sensor names, not an arbitrary overwrite that depends
        // on map order. Bitmask sensors may share an address: they
        // merge their bits.
        let mut direct_writes: HashMap<(ModbusObjectType, u16), String> = HashMap::new();

        // Apply all changes to local buffers
        for (sensor, value) in sensors_to_update {
            match sensor.object_type {
                ModbusObjectType::Coil => {
                    let b = match value {
                        SensorValue::Boolean(b) => b,
                        _ => {
                            return Err(Error::EncodingError {
                                sensor: sensor.name.clone(),
                                message: "Coil requires boolean".into(),
                            })
                        }
                    };
                    let addr = first_address(sensor)?;
                    note_direct_write(
                        &mut direct_writes,
                        &rmw_sensors,
                        (sensor.object_type, addr),
                        &sensor.name,
                    )?;
                    coil_updates.insert(addr, b);
                }
                ModbusObjectType::HoldingRegister => {
                    if let Some(mask) = sensor.bitmask {
                        if mask > u16::MAX as u64 {
                            return Err(Error::BitmaskTooWide {
                                sensor: sensor.name.clone(),
                                mask,
                            });
                        }
                        let b = match value {
                            SensorValue::Boolean(b) => b,
                            _ => {
                                return Err(Error::EncodingError {
                                    sensor: sensor.name.clone(),
                                    message: "Bitmask requires boolean".into(),
                                })
                            }
                        };
                        let addr = first_address(sensor)?;
                        // Every RMW address was read above, so the
                        // entry exists; 0 is only a safe default.
                        let current = current_register_values.entry(addr).or_insert(0);
                        if b {
                            *current |= mask as u16;
                        } else {
                            *current &= !(mask as u16);
                        }
                    } else {
                        let regs = sensor.encode(value)?;
                        let writable: Vec<u16> = sensor
                            .address
                            .iter()
                            .filter(|&&a| a >= 0)
                            .map(|&a| {
                                u16::try_from(a).map_err(|_| Error::AddressOutOfRange {
                                    sensor: sensor.name.clone(),
                                    address: a,
                                })
                            })
                            .collect::<Result<_, _>>()?;
                        if writable.is_empty() {
                            // A sensor with only tombstone addresses
                            // cannot be written: fail instead of a
                            // silent no-write.
                            return Err(Error::NoWritableAddress {
                                sensor: sensor.name.clone(),
                            });
                        }
                        if regs.len() < writable.len() {
                            return Err(Error::EncodingError {
                                sensor: sensor.name.clone(),
                                message: format!(
                                    "The value has {} register values, but the sensor has {} writable addresses",
                                    regs.len(),
                                    writable.len()
                                ),
                            });
                        }
                        for (addr, &val) in writable.iter().zip(regs.iter()) {
                            note_direct_write(
                                &mut direct_writes,
                                &rmw_sensors,
                                (sensor.object_type, *addr),
                                &sensor.name,
                            )?;
                            register_updates.insert(*addr, val);
                        }
                    }
                }
                _ => {
                    return Err(Error::EncodingError {
                        sensor: sensor.name.clone(),
                        message: format!("Writing to {:?} is not supported", sensor.object_type),
                    })
                }
            }
        }

        // Merge RMW results into register_updates. Direct writes on
        // RMW addresses are rejected above, so the merge cannot
        // overwrite a direct write.
        for (addr, val) in current_register_values {
            register_updates.insert(addr, val);
        }

        // Execute writes – batch contiguous registers into single FC 0x10 frames
        if !register_updates.is_empty() {
            let sorted: BTreeMap<u16, u16> = register_updates.into_iter().collect();
            for (start_addr, values) in group_contiguous_registers(&sorted) {
                self.interface.write_registers(start_addr, &values).await?;
            }
        }
        for (addr, val) in coil_updates {
            self.interface.write_coil(addr, val).await?;
        }

        Ok(())
    }

    /// Write a value to a sensor and verify that it was written correctly.
    pub async fn write_and_verify(
        &self,
        sensor_name: &str,
        value: SensorValue,
    ) -> Result<(), Error> {
        let sensor = self
            .sensors
            .iter()
            .find(|s| s.name == sensor_name)
            .ok_or_else(|| Error::SensorNotFound(sensor_name.to_string()))?;

        // A sensor with a mapping parses the read-back value to
        // text, and text cannot be encoded to registers. The
        // verification comparison cannot run: fail with a clear
        // error before any write happens.
        if sensor.mapping.is_some() {
            return Err(Error::EncodingError {
                sensor: sensor.name.clone(),
                message: "A mapping sensor cannot be written and verified: the read-back value is text, and text cannot be encoded. Use write_sensors to write this sensor.".into(),
            });
        }

        let mut retries = 0;
        loop {
            let mut updates = HashMap::new();
            updates.insert(sensor_name.to_string(), value.clone());
            self.write_sensors(updates).await?;

            if self.parameters.write_verify_delay_ms > 0 {
                tokio::time::sleep(std::time::Duration::from_millis(
                    self.parameters.write_verify_delay_ms,
                ))
                .await;
            }

            // Verification read
            let addr = first_address(sensor)?;
            let verified = match sensor.object_type {
                ModbusObjectType::Coil => {
                    let read_back = self.interface.read_coils(addr, 1).await?;
                    let val = read_back.first().copied().ok_or_else(|| {
                        Error::Modbus("The interface returned an empty coil response".to_string())
                    })?;
                    SensorValue::Boolean(val) == value
                }
                ModbusObjectType::HoldingRegister => {
                    let non_negative_addresses: Vec<u16> = sensor
                        .address
                        .iter()
                        .filter(|&&a| a >= 0)
                        .map(|&a| {
                            u16::try_from(a).map_err(|_| Error::AddressOutOfRange {
                                sensor: sensor.name.clone(),
                                address: a,
                            })
                        })
                        .collect::<Result<_, _>>()?;
                    if non_negative_addresses.is_empty() {
                        return Err(Error::NoWritableAddress {
                            sensor: sensor.name.clone(),
                        });
                    }
                    let min = *non_negative_addresses.iter().min().ok_or_else(|| {
                        Error::NoWritableAddress {
                            sensor: sensor.name.clone(),
                        }
                    })?;
                    let max = *non_negative_addresses.iter().max().ok_or_else(|| {
                        Error::NoWritableAddress {
                            sensor: sensor.name.clone(),
                        }
                    })?;
                    // The span must fit in one read; an overflow is
                    // an error, not a wrapped count.
                    let count = max
                        .checked_sub(min)
                        .and_then(|span| span.checked_add(1))
                        .ok_or_else(|| Error::AddressOutOfRange {
                            sensor: sensor.name.clone(),
                            address: i32::from(max),
                        })?;
                    let full_range = self.interface.read_registers(min, count).await?;
                    let read_back: Vec<u16> = non_negative_addresses
                        .iter()
                        .map(|&a| {
                            full_range
                                .get(usize::from(a - min))
                                .copied()
                                .ok_or_else(|| Error::Modbus(format!(
                                    "The interface returned {} registers for a read of {} registers",
                                    full_range.len(),
                                    count
                                )))
                        })
                        .collect::<Result<_, _>>()?;
                    // Verify at the register level: encode the parsed
                    // value again and compare the register words with
                    // the words of the written value. Scale and data
                    // type can change the decoded value (an integer
                    // instead of a float, or a minimal float rounding)
                    // while the register words stay the same. A
                    // mapping sensor never reaches this arm: the
                    // check above rejects it.
                    let expected_words = sensor.encode(value.clone())?;
                    let parsed = sensor.parse(&read_back)?;
                    let parsed_words = sensor.encode(parsed)?;
                    parsed_words == expected_words
                }
                // write_sensors rejects every other object type
                // before this point; this arm is an internal error,
                // not a panic.
                other => {
                    return Err(Error::EncodingError {
                        sensor: sensor.name.clone(),
                        message: format!("Object type {:?} cannot be written and verified", other),
                    })
                }
            };

            if verified {
                return Ok(());
            }

            if retries < self.parameters.max_retries {
                retries += 1;
                continue;
            }

            return Err(Error::VerificationFailed {
                address: addr,
                sensor: sensor.name.clone(),
            });
        }
    }
}

/// Records a direct write on one address. Two direct writes on the
/// same address and object type in one call, or a direct write on an
/// address that a bitmask sensor also uses, are errors that name
/// both sensors. The check makes the result independent of the
/// order of the input map.
fn note_direct_write(
    direct_writes: &mut HashMap<(ModbusObjectType, u16), String>,
    rmw_sensors: &HashMap<u16, String>,
    key: (ModbusObjectType, u16),
    sensor_name: &str,
) -> Result<(), Error> {
    let (obj_type, addr) = key;
    if let Some(first) = direct_writes.insert(key, sensor_name.to_string()) {
        if first != sensor_name {
            return Err(Error::WriteAddressConflict {
                address: addr,
                object_type: obj_type,
                first,
                second: sensor_name.to_string(),
            });
        }
    }
    if obj_type == ModbusObjectType::HoldingRegister {
        if let Some(rmw_name) = rmw_sensors.get(&addr) {
            if rmw_name != sensor_name {
                return Err(Error::WriteAddressConflict {
                    address: addr,
                    object_type: obj_type,
                    first: rmw_name.clone(),
                    second: sensor_name.to_string(),
                });
            }
        }
    }
    Ok(())
}

/// Returns the first real (non-tombstone) register address of a
/// sensor as u16. Negative addresses are read placeholders
/// (tombstones) and are skipped. A sensor without a real address is
/// an error: it can neither be read nor written. An address above
/// 65535 is an error too: it must not wrap around.
fn first_address(sensor: &SensorDefinition) -> Result<u16, Error> {
    match sensor.address.iter().find(|&&a| a >= 0) {
        Some(&a) => u16::try_from(a).map_err(|_| Error::AddressOutOfRange {
            sensor: sensor.name.clone(),
            address: a,
        }),
        None => Err(Error::NoWritableAddress {
            sensor: sensor.name.clone(),
        }),
    }
}

/// The most registers that one FC 0x10 (Write Multiple Registers)
/// frame may carry. A device rejects a larger frame with
/// IllegalDataValue, and the write path does not retry it. A longer
/// contiguous block splits into several frames.
const MAX_WRITE_BLOCK_LEN: usize = 123;

/// Groups a sorted map of register addresses and values into contiguous blocks
/// suitable for batch writing via FC 0x10 (Write Multiple Registers).
/// A block with more than MAX_WRITE_BLOCK_LEN registers splits into
/// several blocks, so no frame exceeds the limit.
///
/// Example: `{100: A, 101: B, 103: C}` → `[(100, [A, B]), (103, [C])]`
fn group_contiguous_registers(sorted: &BTreeMap<u16, u16>) -> Vec<(u16, Vec<u16>)> {
    let mut blocks: Vec<(u16, Vec<u16>)> = Vec::new();
    let mut iter = sorted.iter();

    if let Some((&first_addr, &first_val)) = iter.next() {
        let mut block_start = first_addr;
        let mut block_values = vec![first_val];
        // The last address of the current block; 65535 has no next
        // address, so the check must not add 1 to it.
        let mut block_last = first_addr;

        for (&addr, &val) in iter {
            let contiguous = block_last != u16::MAX && addr == block_last + 1;
            if contiguous && block_values.len() < MAX_WRITE_BLOCK_LEN {
                block_values.push(val);
            } else {
                blocks.push((block_start, block_values));
                block_start = addr;
                block_values = vec![val];
            }
            block_last = addr;
        }
        blocks.push((block_start, block_values));
    }

    blocks
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::*;
    use crate::types::*;
    use async_trait::async_trait;
    use std::collections::HashMap;
    use std::sync::Arc;
    use tokio::sync::Mutex;

    /// A holding-register sensor on the shared bitmask address 552.
    fn bitmask_sensor(name: &str) -> SensorDefinition {
        SensorDefinition {
            name: name.to_string(),
            address: vec![552],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".to_string(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }
    }

    /// A mock for the concurrency test: the register read takes
    /// time, and the register write lands late. Two concurrent RMW
    /// writers both read the old value before the first write lands:
    /// without a device-level lock, one bit update is lost. With the
    /// lock, the second writer reads the value the first writer has
    /// already written.
    #[derive(Clone)]
    struct SlowWriteMock {
        inner: MockRegisterInterface,
    }

    #[async_trait]
    impl RegisterInterface for SlowWriteMock {
        async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            tokio::time::sleep(std::time::Duration::from_millis(150)).await;
            self.inner.read_registers(address, count).await
        }
        async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            self.read_registers(address, count).await
        }
        async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            self.inner.read_coils(address, count).await
        }
        async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            self.inner.read_discrete_inputs(address, count).await
        }
        async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
            self.inner.write_register(address, value).await
        }
        async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
            // The late write makes the lost-update window large:
            // both reads finish before the first write lands.
            tokio::time::sleep(std::time::Duration::from_millis(50)).await;
            self.inner.write_registers(address, values).await
        }
        async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
            self.inner.write_coil(address, value).await
        }
    }

    /// two concurrent write_sensors calls set different bits of
    /// one bitmask register. The device lock serializes the whole
    /// read-modify-write sequence, so both bits end up set: no lost
    /// update.
    #[tokio::test]
    async fn test_concurrent_bitmask_writes_keep_all_bits() {
        let mock = SlowWriteMock {
            inner: MockRegisterInterface::new(),
        };
        let bit_a = SensorDefinition {
            bitmask: Some(0x4),
            ..bitmask_sensor("BitA")
        };
        let bit_b = SensorDefinition {
            bitmask: Some(0x8),
            ..bitmask_sensor("BitB")
        };
        let device = ModbusDevice::new(Box::new(mock.clone()), vec![bit_a, bit_b]);

        let mut updates_a = HashMap::new();
        updates_a.insert("BitA".to_string(), SensorValue::Boolean(true));
        let mut updates_b = HashMap::new();
        updates_b.insert("BitB".to_string(), SensorValue::Boolean(true));

        let (first, second) = tokio::join!(
            device.write_sensors(updates_a),
            device.write_sensors(updates_b)
        );
        first.expect("the first write succeeds");
        second.expect("the second write succeeds");

        let regs = mock.inner.registers.lock().await;
        assert_eq!(
            regs.get(&552).copied(),
            Some(0x4 | 0x8),
            "both bits must be set: a concurrent write must not lose an update"
        );
    }

    /// A mock that records the size of every FC 0x10 write frame.
    #[derive(Clone, Default)]
    struct FrameCountMock {
        frames: Arc<Mutex<Vec<(u16, u16)>>>, // start address, register count
        inner: MockRegisterInterface,
    }

    #[async_trait]
    impl RegisterInterface for FrameCountMock {
        async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            self.inner.read_registers(address, count).await
        }
        async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            self.inner.read_input_registers(address, count).await
        }
        async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            self.inner.read_coils(address, count).await
        }
        async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            self.inner.read_discrete_inputs(address, count).await
        }
        async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
            self.inner.write_register(address, value).await
        }
        async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
            self.frames
                .lock()
                .await
                .push((address, values.len() as u16));
            self.inner.write_registers(address, values).await
        }
        async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
            self.inner.write_coil(address, value).await
        }
    }

    /// The write path must not build an FC 0x10 frame with more than
    /// 123 registers: a device rejects a larger frame with
    /// IllegalDataValue, and the write path does not retry it. 130
    /// contiguous writable addresses must split into frames of at
    /// most 123 registers, and every value must land.
    #[tokio::test]
    async fn test_write_splits_blocks_over_the_frame_limit() {
        let mock = FrameCountMock::default();
        let start = 1000u16;
        let count = 130u16;
        let sensors: Vec<SensorDefinition> = (0..count)
            .map(|i| SensorDefinition {
                name: format!("Reg{i}"),
                address: vec![(start + i) as i32],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            })
            .collect();
        let device = ModbusDevice::new(Box::new(mock.clone()), sensors);

        let mut updates = HashMap::new();
        for i in 0..count {
            updates.insert(format!("Reg{i}"), SensorValue::Unsigned((1000 + i) as u64));
        }
        device.write_sensors(updates).await.unwrap();

        let frames = mock.frames.lock().await;
        assert!(
            frames.len() >= 2,
            "130 contiguous registers must split into multiple frames, got {} frames",
            frames.len()
        );
        for &(addr, len) in frames.iter() {
            assert!(
                len <= 123,
                "an FC 0x10 frame must not hold more than 123 registers: frame at {addr} holds {len}"
            );
        }
        drop(frames);
        let regs = mock.inner.registers.lock().await;
        for i in 0..count {
            assert_eq!(
                regs.get(&(start + i)).copied(),
                Some(1000 + i),
                "the value at address {} must land",
                start + i
            );
        }
    }

    #[test]
    fn test_group_contiguous_registers_multiple_blocks() {
        let mut map = BTreeMap::new();
        map.insert(100, 1);
        map.insert(101, 2);
        map.insert(103, 3);
        map.insert(104, 4);
        map.insert(200, 5);

        let blocks = group_contiguous_registers(&map);
        assert_eq!(blocks.len(), 3);
        assert_eq!(blocks[0], (100, vec![1, 2]));
        assert_eq!(blocks[1], (103, vec![3, 4]));
        assert_eq!(blocks[2], (200, vec![5]));
    }

    #[test]
    fn test_group_contiguous_registers_empty() {
        let map = BTreeMap::new();
        let blocks = group_contiguous_registers(&map);
        assert!(blocks.is_empty());
    }

    #[test]
    fn test_group_contiguous_registers_single() {
        let mut map = BTreeMap::new();
        map.insert(100, 42);
        let blocks = group_contiguous_registers(&map);
        assert_eq!(blocks.len(), 1);
        assert_eq!(blocks[0], (100, vec![42]));
    }

    #[test]
    fn test_group_contiguous_registers_splits_at_the_frame_limit() {
        // A contiguous block longer than 123 registers splits into
        // frames of at most 123 registers, and the frames stay
        // contiguous and cover all addresses.
        let map: BTreeMap<u16, u16> = (0..300u16).map(|i| (1000 + i, i)).collect();
        let blocks = group_contiguous_registers(&map);
        let lens: Vec<usize> = blocks.iter().map(|(_, v)| v.len()).collect();
        assert_eq!(lens, vec![123, 123, 54]);
        assert_eq!(blocks[0].0, 1000);
        assert_eq!(blocks[1].0, 1123);
        assert_eq!(blocks[2].0, 1246);
        assert_eq!(blocks[0].1[0], 0);
        assert_eq!(blocks[2].1.last().copied(), Some(299));
    }

    #[test]
    fn test_group_contiguous_registers_fully_contiguous() {
        let mut map = BTreeMap::new();
        map.insert(10, 1);
        map.insert(11, 2);
        map.insert(12, 3);
        map.insert(13, 4);
        let blocks = group_contiguous_registers(&map);
        assert_eq!(blocks.len(), 1);
        assert_eq!(blocks[0], (10, vec![1, 2, 3, 4]));
    }

    #[tokio::test]
    async fn test_read_all_sensors() {
        let mock_interface = MockRegisterInterface::new();
        {
            let mut regs = mock_interface.registers.lock().await;
            regs.insert(100, 2300);
            regs.insert(200, 0x0001);
            regs.insert(201, 0x0002);
        }

        let sensors = vec![
            SensorDefinition {
                name: "Voltage".to_string(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 0.1,
                unit: "V".to_string(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Power".to_string(),
                address: vec![200, 201],
                data_type: DataType::U32,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "W".to_string(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(Box::new(mock_interface), sensors);
        let results = device.read_all().await.expect("Should read all");

        assert_eq!(results.len(), 2);

        match results.get("Voltage") {
            Some(SensorValue::Float(n)) => assert!((n - 230.0).abs() < 0.001),
            _ => panic!("Missing or wrong Voltage value"),
        }

        match results.get("Power") {
            Some(SensorValue::Unsigned(n)) => assert_eq!(*n, 65538),
            _ => panic!("Missing or wrong Power value"),
        }
    }

    #[tokio::test]
    async fn test_all_modbus_object_types_read_all() {
        let mock = MockAllTypes {
            registers: Arc::new(Mutex::new(HashMap::from([(100, 123)]))),
            input_registers: Arc::new(Mutex::new(HashMap::from([(200, 456)]))),
            coils: Arc::new(Mutex::new(HashMap::from([(300, true)]))),
            discrete_inputs: Arc::new(Mutex::new(HashMap::from([(400, true)]))),
        };

        let sensors = vec![
            SensorDefinition {
                name: "Holding".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Input".into(),
                address: vec![200],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::InputRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Coil".into(),
                address: vec![300],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::Coil,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Discrete".into(),
                address: vec![400],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::DiscreteInput,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(Box::new(mock), sensors);
        let vals = device.read_all().await.unwrap();

        assert_eq!(vals.get("Holding"), Some(&SensorValue::Unsigned(123)));
        assert_eq!(vals.get("Input"), Some(&SensorValue::Unsigned(456)));
        assert_eq!(vals.get("Coil"), Some(&SensorValue::Boolean(true)));
        assert_eq!(vals.get("Discrete"), Some(&SensorValue::Boolean(true)));
    }

    #[tokio::test]
    async fn test_write_coils_and_registers() {
        let registers = Arc::new(Mutex::new(HashMap::new()));
        let coils = Arc::new(Mutex::new(HashMap::new()));
        let mock = MockAllTypes {
            registers: registers.clone(),
            input_registers: Arc::new(Mutex::new(HashMap::new())),
            coils: coils.clone(),
            discrete_inputs: Arc::new(Mutex::new(HashMap::new())),
        };

        let sensors = vec![
            SensorDefinition {
                name: "Reg".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Coil".into(),
                address: vec![300],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::Coil,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(Box::new(mock), sensors);
        let mut updates = HashMap::new();
        updates.insert("Reg".to_string(), SensorValue::Unsigned(789));
        updates.insert("Coil".to_string(), SensorValue::Boolean(true));

        device.write_sensors(updates).await.unwrap();

        assert_eq!(registers.lock().await.get(&100), Some(&789));
        assert_eq!(coils.lock().await.get(&300), Some(&true));
    }

    #[tokio::test]
    async fn test_block_polling_contiguous() {
        let calls = Arc::new(Mutex::new(Vec::new()));
        let mock = Box::new(InspectableMock {
            registers: Arc::new(Mutex::new(HashMap::new())),
            read_calls: calls.clone(),
            write_calls: Arc::new(Mutex::new(Vec::new())),
        });

        let sensors = vec![
            SensorDefinition {
                name: "S1".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "S2".into(),
                address: vec![101],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(mock, sensors).with_parameters(DeviceParameters {
            max_block_size: 10,
            ..Default::default()
        });

        device.read_all().await.expect("read succeeds");
        assert_eq!(calls.lock().await.len(), 1);
        assert_eq!(calls.lock().await[0], (100, 2));
    }

    #[tokio::test]
    async fn test_write_verify_retry() {
        let regs = Arc::new(Mutex::new(HashMap::new()));
        let stales = Arc::new(Mutex::new(HashMap::new()));
        stales.lock().await.insert(100, (0, 2));

        let mock = Box::new(StaleMock {
            registers: regs.clone(),
            stale_counts: stales.clone(),
        });
        let sensors = vec![SensorDefinition {
            name: "Setting".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];

        let device = ModbusDevice::new(mock, sensors).with_parameters(DeviceParameters {
            max_retries: 3,
            write_verify_delay_ms: 0,
            ..Default::default()
        });

        device
            .write_and_verify("Setting", SensorValue::Unsigned(1234))
            .await
            .unwrap();
        assert_eq!(*regs.lock().await.get(&100).unwrap(), 1234);
    }

    #[tokio::test]
    async fn test_batch_write_shared_register() {
        let sensors = vec![
            SensorDefinition {
                name: "Bit0".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: Some(0x01),
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "Bit1".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: Some(0x02),
                mapping: None,
                offset: 0.0,
            },
        ];

        let mock = InspectableMock::new();
        let registers = mock.registers.clone();
        let read_calls = mock.read_calls.clone();
        let write_calls = mock.write_calls.clone();

        let device = ModbusDevice::new(Box::new(mock), sensors);

        let mut updates = HashMap::new();
        updates.insert("Bit0".to_string(), SensorValue::Boolean(true));
        updates.insert("Bit1".to_string(), SensorValue::Boolean(true));

        device.write_sensors(updates).await.unwrap();

        assert_eq!(*registers.lock().await.get(&100).unwrap(), 0x03);
        assert_eq!(read_calls.lock().await.len(), 1);
        assert_eq!(write_calls.lock().await.len(), 1);
    }

    #[tokio::test]
    async fn test_bitmask_preserves_other_bits() {
        let sensor = SensorDefinition {
            name: "test_bit".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: Some(0x04),
            mapping: None,
            offset: 0.0,
        };

        let mock = MockAllTypes {
            registers: Arc::new(Mutex::new(HashMap::from([(100, 0x08)]))),
            input_registers: Arc::new(Mutex::new(HashMap::new())),
            coils: Arc::new(Mutex::new(HashMap::new())),
            discrete_inputs: Arc::new(Mutex::new(HashMap::new())),
        };
        let regs = mock.registers.clone();
        let device = ModbusDevice::new(Box::new(mock), vec![sensor]);

        device
            .write_and_verify("test_bit", SensorValue::Boolean(true))
            .await
            .unwrap();
        let val = *regs.lock().await.get(&100).unwrap();
        assert_eq!(val, 0x0C);
    }

    #[tokio::test]
    async fn test_connection_retry_success() {
        let fail_count = Arc::new(Mutex::new(2));
        let mock = FaultyMock { fail_count };

        let sensors = vec![SensorDefinition {
            name: "S1".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];

        let device = ModbusDevice::new(Box::new(mock), sensors);
        let result = device.read_all().await;
        assert!(result.is_ok());
    }

    #[tokio::test]
    async fn test_missing_register_error() {
        struct MissingMock;
        #[async_trait]
        impl RegisterInterface for MissingMock {
            async fn read_registers(&self, _address: u16, _count: u16) -> Result<Vec<u16>, Error> {
                Ok(vec![0; (_count - 1) as usize])
            }
            async fn read_input_registers(
                &self,
                _addr: u16,
                _count: u16,
            ) -> Result<Vec<u16>, Error> {
                Ok(vec![])
            }
            async fn read_coils(&self, _addr: u16, _count: u16) -> Result<Vec<bool>, Error> {
                Ok(vec![])
            }
            async fn read_discrete_inputs(
                &self,
                _addr: u16,
                _count: u16,
            ) -> Result<Vec<bool>, Error> {
                Ok(vec![])
            }
            async fn write_register(&self, _addr: u16, _val: u16) -> Result<(), Error> {
                Ok(())
            }
            async fn write_registers(&self, _addr: u16, _vals: &[u16]) -> Result<(), Error> {
                Ok(())
            }
            async fn write_coil(&self, _addr: u16, _val: bool) -> Result<(), Error> {
                Ok(())
            }
        }

        let sensors = vec![SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::U32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];

        let device = ModbusDevice::new(Box::new(MissingMock), sensors);
        let result = device.read_all().await;
        assert!(result.is_err());
        match result.unwrap_err() {
            Error::MissingRegister { address, .. } => assert_eq!(address, 101),
            _ => panic!("Wrong error"),
        }
    }

    #[tokio::test]
    async fn test_block_polling_gapped() {
        let calls = Arc::new(Mutex::new(Vec::new()));
        let mock = Box::new(InspectableMock {
            registers: Arc::new(Mutex::new(HashMap::new())),
            read_calls: calls.clone(),
            write_calls: Arc::new(Mutex::new(Vec::new())),
        });

        let sensors = vec![
            SensorDefinition {
                name: "S1".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "S2".into(),
                address: vec![105],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(mock, sensors).with_parameters(DeviceParameters {
            max_block_size: 10,
            ..Default::default()
        });

        device.read_all().await.expect("read succeeds");
        assert_eq!(calls.lock().await.len(), 1);
        assert_eq!(calls.lock().await[0], (100, 6));
    }

    #[tokio::test]
    async fn test_block_polling_max_size() {
        let calls = Arc::new(Mutex::new(Vec::new()));
        let mock = Box::new(InspectableMock {
            registers: Arc::new(Mutex::new(HashMap::new())),
            read_calls: calls.clone(),
            write_calls: Arc::new(Mutex::new(Vec::new())),
        });

        let sensors = vec![
            SensorDefinition {
                name: "S1".into(),
                address: vec![100],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
            SensorDefinition {
                name: "S2".into(),
                address: vec![110],
                data_type: DataType::U16,
                endian: Endianness::Big,
                object_type: ModbusObjectType::HoldingRegister,
                scale: 1.0,
                unit: "".into(),
                bitmask: None,
                mapping: None,
                offset: 0.0,
            },
        ];

        let device = ModbusDevice::new(mock, sensors).with_parameters(DeviceParameters {
            max_block_size: 5,
            ..Default::default()
        });

        device.read_all().await.expect("read succeeds");
        assert_eq!(calls.lock().await.len(), 2);
    }

    #[tokio::test]
    async fn test_write_verify_success() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let sensors = vec![SensorDefinition {
            name: "Setting".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        device
            .write_and_verify("Setting", SensorValue::Unsigned(1234))
            .await
            .unwrap();
        assert_eq!(*regs.lock().await.get(&100).unwrap(), 1234);
    }

    #[tokio::test]
    async fn test_write_verify_fail() {
        let stales = Arc::new(Mutex::new(HashMap::from([(100, (0, 5))])));
        let mock = Box::new(StaleMock {
            registers: Arc::new(Mutex::new(HashMap::new())),
            stale_counts: stales,
        });
        let sensors = vec![SensorDefinition {
            name: "Setting".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(mock, sensors).with_parameters(DeviceParameters {
            max_retries: 3,
            write_verify_delay_ms: 0,
            ..Default::default()
        });
        let result = device
            .write_and_verify("Setting", SensorValue::Unsigned(1234))
            .await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_write_verify_coil() {
        let mock = MockRegisterInterface::new();
        let sensors = vec![SensorDefinition {
            name: "MyCoil".into(),
            address: vec![300],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::Coil,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        device
            .write_and_verify("MyCoil", SensorValue::Boolean(true))
            .await
            .unwrap();
    }

    /// eos-agent writes a Float on a U16 sensor
    /// (scale 1.0). The parse of the read-back value returns an
    /// integer, so a value comparison always fails. The
    /// verification compares the register words instead.
    #[tokio::test]
    async fn test_write_verify_float_on_u16_scale_one() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let sensors = vec![SensorDefinition {
            name: "Current".into(),
            address: vec![108],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors).with_parameters(DeviceParameters {
            write_verify_delay_ms: 0,
            ..Default::default()
        });
        device
            .write_and_verify("Current", SensorValue::Float(38.0))
            .await
            .unwrap();
        assert_eq!(*regs.lock().await.get(&108).unwrap(), 38);
    }

    /// a scale of 0.1 breaks the float round trip
    /// (245.6 / 0.1 = 2455.999... and 2456 * 0.1 =
    /// 245.60000000000002). The register-level verification
    /// accepts the identical register words.
    #[tokio::test]
    async fn test_write_verify_scale_01_float_round_trip() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let sensors = vec![SensorDefinition {
            name: "Power".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors).with_parameters(DeviceParameters {
            write_verify_delay_ms: 0,
            ..Default::default()
        });
        device
            .write_and_verify("Power", SensorValue::Float(245.6))
            .await
            .unwrap();
        assert_eq!(*regs.lock().await.get(&100).unwrap(), 2456);
    }

    /// a mapping sensor parses the read-back value to
    /// text, and text cannot be encoded. The write attempt fails
    /// with an encoding error before any write happens.
    #[tokio::test]
    async fn test_write_verify_mapping_fails_before_write() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let mut mapping = HashMap::new();
        mapping.insert(0u64, "off".to_string());
        mapping.insert(1u64, "on".to_string());
        let sensors = vec![SensorDefinition {
            name: "Mode".into(),
            address: vec![130],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: Some(mapping),
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors).with_parameters(DeviceParameters {
            write_verify_delay_ms: 0,
            ..Default::default()
        });
        let result = device
            .write_and_verify("Mode", SensorValue::Unsigned(1))
            .await;
        assert!(matches!(result, Err(Error::EncodingError { .. })));
        // No write happened: the register is still absent.
        assert!(regs.lock().await.is_empty());
    }

    /// Float(0.1) on an F32 sensor is not exactly
    /// representable. The read-back value decodes to
    /// 0.100000001490116..., but the register bits are the same.
    #[tokio::test]
    async fn test_write_verify_f32_round_trip() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let sensors = vec![SensorDefinition {
            name: "Setting".into(),
            address: vec![100, 101],
            data_type: DataType::F32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors).with_parameters(DeviceParameters {
            write_verify_delay_ms: 0,
            ..Default::default()
        });
        device
            .write_and_verify("Setting", SensorValue::Float(0.1))
            .await
            .unwrap();
        let bits = 0.1f32.to_bits();
        assert_eq!(
            regs.lock().await.get(&100).copied(),
            Some((bits >> 16) as u16)
        );
        assert_eq!(regs.lock().await.get(&101).copied(), Some(bits as u16));
    }

    #[tokio::test]
    async fn test_write_verify_unsupported() {
        let mock = MockRegisterInterface::new();
        let sensors = vec![SensorDefinition {
            name: "Input".into(),
            address: vec![200],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::InputRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        let result = device
            .write_and_verify("Input", SensorValue::Unsigned(123))
            .await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_read_retry_failure() {
        let fail_count = Arc::new(Mutex::new(10));
        let mock = FaultyMock { fail_count };
        let sensors = vec![SensorDefinition {
            name: "test".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        let result = device.read_all().await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_write_input_register_fails() {
        let mock = MockAllTypes {
            registers: Arc::new(Mutex::new(HashMap::new())),
            input_registers: Arc::new(Mutex::new(HashMap::new())),
            coils: Arc::new(Mutex::new(HashMap::new())),
            discrete_inputs: Arc::new(Mutex::new(HashMap::new())),
        };
        let sensors = vec![SensorDefinition {
            name: "Input".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::InputRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        let mut updates = HashMap::new();
        updates.insert("Input".to_string(), SensorValue::Unsigned(123));
        let result = device.write_sensors(updates).await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_write_sensors_invalid_variants() {
        let mock = MockRegisterInterface::new();
        let sensors = vec![SensorDefinition {
            name: "Coil".into(),
            address: vec![300],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::Coil,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        let mut updates = HashMap::new();
        updates.insert("Coil".into(), SensorValue::Unsigned(1));
        let result = device.write_sensors(updates).await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_bitmask_clears_bit_preserves_others() {
        let sensor = SensorDefinition {
            name: "test_bit".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: Some(0x04),
            mapping: None,
            offset: 0.0,
        };
        let mock = MockAllTypes {
            registers: Arc::new(Mutex::new(HashMap::from([(100, 0x0C)]))),
            input_registers: Arc::new(Mutex::new(HashMap::new())),
            coils: Arc::new(Mutex::new(HashMap::new())),
            discrete_inputs: Arc::new(Mutex::new(HashMap::new())),
        };
        let regs = mock.registers.clone();
        let device = ModbusDevice::new(Box::new(mock), vec![sensor]);
        device
            .write_and_verify("test_bit", SensorValue::Boolean(false))
            .await
            .unwrap();
        let val = *regs.lock().await.get(&100).unwrap();
        assert_eq!(val, 0x08);
    }

    #[tokio::test]
    async fn test_write_bitmask_non_boolean() {
        let sensor = SensorDefinition {
            name: "test_bit".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: Some(0x04),
            mapping: None,
            offset: 0.0,
        };
        let mock = MockRegisterInterface::new();
        let device = ModbusDevice::new(Box::new(mock), vec![sensor]);
        let mut updates = HashMap::new();
        updates.insert("test_bit".into(), SensorValue::Unsigned(1));
        let result = device.write_sensors(updates).await;
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn test_write_verify_multi_register() {
        let mock = MockRegisterInterface::new();
        let regs = mock.registers.clone();
        let sensors = vec![SensorDefinition {
            name: "U32".into(),
            address: vec![200, 201],
            data_type: DataType::U32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }];
        let device = ModbusDevice::new(Box::new(mock), sensors);
        device
            .write_and_verify("U32", SensorValue::Unsigned(0x12345678))
            .await
            .unwrap();
        let r = regs.lock().await;
        assert_eq!(*r.get(&200).unwrap(), 0x1234);
        assert_eq!(*r.get(&201).unwrap(), 0x5678);
    }
}

#[cfg(test)]
mod hardening_tests {
    use super::*;
    use crate::mock::*;
    use crate::types::*;
    use async_trait::async_trait;
    use std::collections::HashMap;
    use std::sync::Arc;
    use tokio::sync::Mutex;

    fn sensor(name: &str, address: Vec<i32>, data_type: DataType) -> SensorDefinition {
        SensorDefinition {
            name: name.to_string(),
            address,
            data_type,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".to_string(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }
    }

    /// A sensor with only negative addresses has no
    /// writable register. write_sensors must return an error, not
    /// panic and not write silently.
    #[tokio::test]
    async fn test_write_negative_only_sensor_errors() {
        let mock = MockRegisterInterface::new();
        let s = sensor("TombOnly", vec![-1, -2], DataType::U32);
        let device = ModbusDevice::new(Box::new(mock), vec![s]);
        let mut updates = HashMap::new();
        updates.insert("TombOnly".to_string(), SensorValue::Unsigned(5));
        let result = device.write_sensors(updates).await;
        assert!(matches!(result, Err(Error::NoWritableAddress { .. })));
    }

    /// write_and_verify on a sensor with only negative
    /// addresses must return an error, not panic.
    #[tokio::test]
    async fn test_write_and_verify_negative_only_errors() {
        let mock = MockRegisterInterface::new();
        let s = sensor("TombOnly", vec![-1], DataType::U16);
        let device = ModbusDevice::new(Box::new(mock), vec![s]);
        let result = device
            .write_and_verify("TombOnly", SensorValue::Unsigned(1))
            .await;
        assert!(matches!(result, Err(Error::NoWritableAddress { .. })));
    }

    /// A coil sensor with only negative addresses must not
    /// write to address 0 silently.
    #[tokio::test]
    async fn test_write_negative_only_coil_errors() {
        let mock = MockRegisterInterface::new();
        let mut s = sensor("CoilTomb", vec![-1], DataType::U16);
        s.object_type = ModbusObjectType::Coil;
        let device = ModbusDevice::new(Box::new(mock), vec![s]);
        let mut updates = HashMap::new();
        updates.insert("CoilTomb".to_string(), SensorValue::Boolean(true));
        let result = device.write_sensors(updates).await;
        assert!(matches!(result, Err(Error::NoWritableAddress { .. })));
    }

    /// A Raw sensor write with a shorter array than the
    /// number of writable addresses must return an error, not panic.
    #[tokio::test]
    async fn test_raw_write_short_array_errors() {
        let mock = MockRegisterInterface::new();
        let s = sensor("RawShort", vec![10, 11], DataType::Raw);
        let device = ModbusDevice::new(Box::new(mock.clone()), vec![s]);
        let mut updates = HashMap::new();
        updates.insert("RawShort".to_string(), SensorValue::Array(vec![7]));
        let result = device.write_sensors(updates).await;
        assert!(result.is_err());
        // The mock must stay untouched: no partial write happened.
        let regs = mock.registers.lock().await;
        assert!(!regs.contains_key(&10));
    }

    /// Two direct writes on the same register address in
    /// one write_sensors call must fail with a conflict error that
    /// names both sensors.
    #[tokio::test]
    async fn test_write_address_conflict_errors() {
        let mock = MockRegisterInterface::new();
        let a = sensor("SensorA", vec![100], DataType::U16);
        let b = sensor("SensorB", vec![100], DataType::U16);
        let device = ModbusDevice::new(Box::new(mock), vec![a, b]);
        let mut updates = HashMap::new();
        updates.insert("SensorA".to_string(), SensorValue::Unsigned(1));
        updates.insert("SensorB".to_string(), SensorValue::Unsigned(2));
        let result = device.write_sensors(updates).await;
        match result {
            Err(Error::WriteAddressConflict {
                address,
                first,
                second,
                ..
            }) => {
                assert_eq!(address, 100);
                let mut names = vec![first, second];
                names.sort();
                assert_eq!(names, vec!["SensorA".to_string(), "SensorB".to_string()]);
            }
            other => panic!("Expected WriteAddressConflict, got {:?}", other),
        }
    }

    /// Two bitmask sensors on one register
    /// merge their bits and write once.
    #[tokio::test]
    async fn test_two_bitmask_sensors_merge_on_one_register() {
        let mock = MockRegisterInterface::new();
        let mut a = sensor("MaskA", vec![50], DataType::U16);
        a.bitmask = Some(0x00F0);
        let mut b = sensor("MaskB", vec![50], DataType::U16);
        b.bitmask = Some(0x0F00);
        let device = ModbusDevice::new(Box::new(mock.clone()), vec![a, b]);
        {
            let mut regs = mock.registers.lock().await;
            regs.insert(50, 0x0000);
        }
        let mut updates = HashMap::new();
        updates.insert("MaskA".to_string(), SensorValue::Boolean(true));
        updates.insert("MaskB".to_string(), SensorValue::Boolean(true));
        device.write_sensors(updates).await.expect("Should write");
        let regs = mock.registers.lock().await;
        assert_eq!(*regs.get(&50).unwrap(), 0x0FF0);
    }

    /// A Modbus protocol exception (for example
    /// IllegalAddress) never fixes itself: read_registers_block
    /// must not retry it.
    struct ExceptionMock {
        calls: Arc<Mutex<usize>>,
    }

    #[async_trait]
    impl RegisterInterface for ExceptionMock {
        async fn read_registers(&self, _address: u16, _count: u16) -> Result<Vec<u16>, Error> {
            *self.calls.lock().await += 1;
            Err(Error::ModbusException("IllegalAddress".to_string()))
        }
        async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            self.read_registers(address, count).await
        }
        async fn read_coils(&self, _address: u16, count: u16) -> Result<Vec<bool>, Error> {
            Ok(vec![false; count as usize])
        }
        async fn read_discrete_inputs(
            &self,
            _address: u16,
            count: u16,
        ) -> Result<Vec<bool>, Error> {
            self.read_coils(_address, count).await
        }
        async fn write_register(&self, _address: u16, _value: u16) -> Result<(), Error> {
            Ok(())
        }
        async fn write_registers(&self, _address: u16, _values: &[u16]) -> Result<(), Error> {
            Ok(())
        }
        async fn write_coil(&self, _address: u16, _value: bool) -> Result<(), Error> {
            Ok(())
        }
    }

    #[tokio::test]
    async fn test_protocol_exception_is_not_retried() {
        let calls = Arc::new(Mutex::new(0));
        let device = ModbusDevice::new(
            Box::new(ExceptionMock {
                calls: calls.clone(),
            }),
            vec![sensor("H", vec![10], DataType::U16)],
        );
        let result = device.read_all().await;
        assert!(matches!(result, Err(Error::ModbusException(_))));
        assert_eq!(*calls.lock().await, 1, "Exception must not be retried");
    }

    /// Transport errors keep the retry behaviour.
    #[tokio::test]
    async fn test_transport_error_is_retried() {
        let fail_count = Arc::new(Mutex::new(10));
        let faulty = FaultyMock {
            fail_count: fail_count.clone(),
        };
        let device =
            ModbusDevice::new(Box::new(faulty), vec![sensor("H", vec![10], DataType::U16)])
                .with_parameters(DeviceParameters {
                    max_block_size: 100,
                    write_verify_delay_ms: 0,
                    max_retries: 2,
                });
        let result = device.read_all().await;
        assert!(result.is_err());
        // 1 initial call + 2 retries = 3 calls.
        assert_eq!(*fail_count.lock().await, 7);
    }

    /// Panic-audit: an address above 65535 in a hand-built sensor
    /// must produce a clear error, not a wrapped address.
    #[tokio::test]
    async fn test_read_all_address_out_of_range_errors() {
        let mock = MockRegisterInterface::new();
        let s = sensor("TooBig", vec![70000], DataType::U16);
        let device = ModbusDevice::new(Box::new(mock), vec![s]);
        let result = device.read_all().await;
        assert!(matches!(result, Err(Error::AddressOutOfRange { .. })));
    }

    /// A bitmask wider than 16 bits must fail
    /// with a clear error, not truncate.
    #[tokio::test]
    async fn test_write_bitmask_too_wide_errors() {
        let mock = MockRegisterInterface::new();
        let mut s = sensor("WideMask", vec![50], DataType::U16);
        s.bitmask = Some(0x1_0000);
        let device = ModbusDevice::new(Box::new(mock), vec![s]);
        let mut updates = HashMap::new();
        updates.insert("WideMask".to_string(), SensorValue::Boolean(true));
        let result = device.write_sensors(updates).await;
        assert!(matches!(result, Err(Error::BitmaskTooWide { .. })));
    }
}

use crate::device::DeviceParameters;
use crate::error::Error;
use crate::sensor::SensorDefinition;
use crate::types::{Addresses, DataType, Endianness, ModbusObjectType};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceConfig {
    pub brand: String,
    pub model: String,
    pub parameters: Option<DeviceParameters>,
    pub presets: Option<HashMap<String, RawPreset>>,
    pub defaults: Option<SensorDefaults>,
    pub sensors: Vec<RawSensorDefinition>,
    pub settings: Option<Vec<RawSensorDefinition>>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct RawPreset {
    pub data_type: Option<String>,
    pub endian: Option<Endianness>,
    pub object_type: Option<ModbusObjectType>,
    pub scale: Option<f64>,
    pub unit: Option<String>,
    pub bitmask: Option<u64>,
    pub mapping: Option<HashMap<u64, String>>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct SensorDefaults {
    pub endian: Option<Endianness>,
    pub data_type: Option<String>,
    pub object_type: Option<ModbusObjectType>,
    pub scale: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct RawSensorDefinition {
    pub name: String,
    pub address: Addresses,
    pub data_type: Option<String>,
    pub endian: Option<Endianness>,
    pub object_type: Option<ModbusObjectType>,
    pub scale: Option<f64>,
    /// The offset that the parser adds to the raw value before it
    /// applies the scale. No entry means 0: the value stays
    /// raw * scale.
    pub offset: Option<f64>,
    pub unit: Option<String>,
    pub bitmask: Option<u64>,
    pub mapping: Option<HashMap<u64, String>>,
}

impl DeviceConfig {
    pub fn resolve(self) -> Result<Vec<SensorDefinition>, Error> {
        let presets = self.presets.unwrap_or_default();

        // Validate presets: no redefinition of built-in types
        for name in presets.keys() {
            if name.parse::<DataType>().is_ok() {
                return Err(Error::ConfigMismatch {
                    sensor: "Presets".to_string(),
                    message: format!("Preset name '{}' is a built-in DataType", name),
                });
            }
        }

        let defaults = self.defaults.unwrap_or(SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        });

        let mut resolved = Vec::new();
        for raw in self.sensors {
            resolved.push(raw.resolve(&presets, &defaults)?);
        }
        if let Some(settings) = self.settings {
            for raw in settings {
                resolved.push(raw.resolve(&presets, &defaults)?);
            }
        }

        // Duplicate sensor names are rejected. A duplicate name
        // breaks three places silently: read_all keeps only one value
        // of the name (a map insert overwrites the other),
        // write_sensors writes the first sensor of the name, and the
        // write conflict check compares names. A duplicate name is a
        // configuration error; the error names the sensor and states
        // how often the name occurs.
        let mut name_counts: HashMap<String, usize> = HashMap::new();
        for sensor in &resolved {
            *name_counts.entry(sensor.name.clone()).or_insert(0) += 1;
        }
        for sensor in &resolved {
            let count = name_counts[&sensor.name];
            if count > 1 {
                return Err(Error::ConfigMismatch {
                    sensor: sensor.name.clone(),
                    message: format!(
                        "The name occurs {count} times in the device definition. Every sensor name must be unique."
                    ),
                });
            }
        }

        Ok(resolved)
    }
}

impl RawSensorDefinition {
    pub fn resolve(
        self,
        presets: &HashMap<String, RawPreset>,
        defaults: &SensorDefaults,
    ) -> Result<SensorDefinition, Error> {
        let mut final_data_type = self.data_type.clone().or(defaults.data_type.clone());
        let mut final_endian = self.endian;
        let mut final_object_type = self.object_type;
        let mut final_scale = self.scale;
        let mut final_unit = self.unit.clone();
        let mut final_bitmask = self.bitmask;
        let mut final_mapping = self.mapping.clone();

        let mut visited = HashSet::new();

        while let Some(dt_name) = final_data_type.clone() {
            if dt_name.parse::<DataType>().is_ok() {
                break;
            }

            if visited.contains(&dt_name) {
                return Err(Error::ConfigMismatch {
                    sensor: self.name.clone(),
                    message: format!("Circular preset reference detected: {}", dt_name),
                });
            }
            visited.insert(dt_name.clone());

            if let Some(preset) = presets.get(&dt_name) {
                // A preset must state its data type: without it the
                // type chain would end silently and the register
                // would get a default type the config never asked
                // for — a misread without any error.
                if preset.data_type.is_none() {
                    return Err(Error::ConfigMismatch {
                        sensor: self.name.clone(),
                        message: format!("preset '{}' requires a data_type", dt_name),
                    });
                }
                final_data_type = preset.data_type.clone();
                final_endian = final_endian.or(preset.endian);
                final_object_type = final_object_type.or(preset.object_type);
                final_scale = final_scale.or(preset.scale);
                final_unit = final_unit.or(preset.unit.clone());
                final_bitmask = final_bitmask.or(preset.bitmask);

                if let Some(p_mapping) = &preset.mapping {
                    if let Some(f_mapping) = &mut final_mapping {
                        for (k, v) in p_mapping {
                            f_mapping.entry(*k).or_insert_with(|| v.clone());
                        }
                    } else {
                        final_mapping = Some(p_mapping.clone());
                    }
                }
            } else {
                return Err(Error::ConfigMismatch {
                    sensor: self.name.clone(),
                    message: format!("Unknown DataType or Preset: {}", dt_name),
                });
            }
        }

        let endian = final_endian.or(defaults.endian).unwrap_or(Endianness::Big);
        let object_type = final_object_type
            .or(defaults.object_type)
            .unwrap_or(ModbusObjectType::HoldingRegister);
        let scale = final_scale.or(defaults.scale).unwrap_or(1.0);
        // The offset has no preset source: only a sensor can set it.
        let offset = self.offset.unwrap_or(0.0);
        let unit = final_unit.unwrap_or_default();

        let dt_val = if let Some(dt_str) = final_data_type {
            match dt_str.parse::<DataType>() {
                Ok(dt) => dt,
                Err(_) => {
                    return Err(Error::ConfigMismatch {
                        sensor: self.name.clone(),
                        message: format!("Unknown DataType: {}", dt_str),
                    })
                }
            }
        } else {
            match self.address {
                Addresses::Single(_) => DataType::U16,
                Addresses::Multiple(_) => DataType::Raw,
            }
        };

        let (data_type, address) = match self.address {
            Addresses::Single(a) => {
                let dt = dt_val;
                let count = match dt {
                    DataType::U16 | DataType::I16 => 1,
                    DataType::U32 | DataType::I32 | DataType::F32 => 2,
                    DataType::U48 => 3,
                    DataType::U64 | DataType::I64 => 4,
                    DataType::Raw => 1,
                };
                // The expansion runs in i64 so a high start address
                // cannot overflow i32 before the range check.
                let expanded: Vec<i64> = (0..count).map(|i| a as i64 + i as i64).collect();
                (dt, expanded)
            }
            Addresses::Multiple(v) => {
                let dt = dt_val;
                if dt != DataType::Raw {
                    let expected_count = match dt {
                        DataType::U16 | DataType::I16 => 1,
                        DataType::U32 | DataType::I32 | DataType::F32 => 2,
                        DataType::U48 => 3,
                        DataType::U64 | DataType::I64 => 4,
                        // Raw skips this check above; the arm is an
                        // internal error, not a panic.
                        DataType::Raw => {
                            return Err(Error::ConfigMismatch {
                                sensor: self.name.clone(),
                                message: "Raw data type has no fixed register count".into(),
                            })
                        }
                    };
                    if v.len() != expected_count {
                        return Err(Error::ConfigMismatch {
                            sensor: self.name.clone(),
                            message: format!("Explicit address list has {} registers, but data_type {:?} requires {}", v.len(), dt, expected_count),
                        });
                    }
                }
                (dt, v.iter().map(|&a| a as i64).collect())
            }
        };

        // Every register address must fit the Modbus address space
        // (0..=65535). Negative addresses stay as tombstones for the
        // read path: they mark a missing register and parse as 0.
        // A high address must not wrap around to a low one.
        for &addr in &address {
            if addr > 65535 {
                return Err(Error::AddressOutOfRange {
                    sensor: self.name.clone(),
                    address: addr.min(i32::MAX as i64) as i32,
                });
            }
        }
        let address: Vec<i32> = address.iter().map(|&a| a as i32).collect();

        Ok(SensorDefinition {
            name: self.name,
            address,
            data_type,
            endian,
            object_type,
            scale,
            offset,
            unit,
            bitmask: final_bitmask,
            mapping: final_mapping,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use toml;

    #[test]
    fn test_load_full_config() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[defaults]
endian = "Big"
data_type = "U16"
[[sensors]]
name = "Voltage"
address = 627
scale = 0.1
[[sensors]]
name = "Energy"
address = 534
data_type = "U32"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).expect("Should deserialize TOML");
        let sensors = config.resolve().unwrap();

        assert_eq!(sensors.len(), 2);

        let v = &sensors[0];
        assert_eq!(v.name, "Voltage");
        assert_eq!(v.address, vec![627]);
        assert_eq!(v.scale, 0.1);
        assert_eq!(v.endian, Endianness::Big);

        let e = &sensors[1];
        assert_eq!(e.name, "Energy");
        assert_eq!(e.address, vec![534, 535]);
        assert_eq!(e.data_type, DataType::U32);
    }

    /// resolve rejects duplicate sensor names. A duplicate name
    /// breaks three places silently: read_all keeps only one value of
    /// the name (a map insert overwrites the other), write_sensors
    /// writes the first sensor of the name, and the write conflict
    /// check compares names. The error names the sensor and states
    /// how often the name occurs.
    #[test]
    fn test_resolve_rejects_duplicate_sensor_names() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "Grid Connected"
address = 552
[[sensors]]
name = "Grid Connected"
address = 553
"#;
        let config: DeviceConfig = toml::from_str(toml_str).expect("Should deserialize TOML");
        let result = config.resolve();
        match result {
            Err(Error::ConfigMismatch { sensor, message }) => {
                assert_eq!(sensor, "Grid Connected");
                assert!(
                    message.contains('2'),
                    "the message states the occurrence count: {message}"
                );
            }
            other => panic!("a duplicate sensor name must be rejected, got {other:?}"),
        }
    }

    /// the duplicate check covers the settings section too: a
    /// name that stands in sensors and settings once each is a
    /// duplicate as well.
    #[test]
    fn test_resolve_rejects_duplicate_names_across_sections() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "Mode"
address = 100
[[settings]]
name = "Mode"
address = 101
"#;
        let config: DeviceConfig = toml::from_str(toml_str).expect("Should deserialize TOML");
        let result = config.resolve();
        assert!(
            matches!(result, Err(Error::ConfigMismatch { .. })),
            "a duplicate name across sections must be rejected, got {result:?}"
        );
    }

    #[test]
    fn test_explicit_addresses() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "Split"
address = [100, 105]
data_type = "U32"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).expect("Should deserialize TOML");
        let sensors = config.resolve().unwrap();
        assert_eq!(sensors[0].address, vec![100, 105]);
    }

    #[test]
    fn test_raw_sensor_resolve_multi_register() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        let raw = RawSensorDefinition {
            name: "test_u32".into(),
            address: Addresses::Single(100),
            data_type: Some("U32".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };

        let resolved = raw.resolve(&presets, &defaults).unwrap();
        assert_eq!(resolved.address, vec![100, 101]);

        let raw64 = RawSensorDefinition {
            name: "test_u64".into(),
            address: Addresses::Single(200),
            data_type: Some("U64".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };
        let resolved64 = raw64.resolve(&presets, &defaults).unwrap();
        assert_eq!(resolved64.address, vec![200, 201, 202, 203]);
    }

    #[test]
    fn a_preset_without_a_data_type_is_a_clear_error() {
        // A preset must state its data type: a silent U16 fallback
        // would misread the register without any hint.
        let presets = HashMap::from([(
            "Mystery".to_string(),
            RawPreset {
                data_type: None,
                scale: Some(0.1),
                unit: Some("V".to_string()),
                ..Default::default()
            },
        )]);
        let defaults = SensorDefaults::default();
        let raw = RawSensorDefinition {
            name: "grid voltage".into(),
            address: Addresses::Single(100),
            data_type: Some("Mystery".to_string()),
            ..Default::default()
        };
        let result = raw.resolve(&presets, &defaults);
        match result {
            Err(Error::ConfigMismatch { sensor, message }) => {
                assert_eq!(sensor, "grid voltage");
                assert!(
                    message.contains("requires a data_type"),
                    "the message names the fault: {message}"
                );
            }
            other => panic!("the resolution must fail with a clear error, got {other:?}"),
        }
    }

    #[test]
    fn test_addresses_from_conversions() {
        let single: Addresses = 100u16.into();
        match single {
            Addresses::Single(a) => assert_eq!(a, 100),
            _ => panic!("Expected Single"),
        }

        let multiple: Addresses = vec![100, 101].into();
        match multiple {
            Addresses::Multiple(v) => assert_eq!(v, vec![100, 101]),
            _ => panic!("Expected Multiple"),
        }
    }

    #[test]
    fn test_device_config_resolve_with_settings() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "S1"
address = 100
[[settings]]
name = "Set1"
address = 200
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        assert_eq!(resolved.len(), 2);
        assert_eq!(resolved[0].name, "S1");
        assert_eq!(resolved[1].name, "Set1");
    }

    #[test]
    fn test_array_mode_defaults() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: None,
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        let raw = RawSensorDefinition {
            name: "test_raw".into(),
            address: Addresses::Multiple(vec![100, 101, 102]),
            data_type: None,
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };

        let resolved = raw
            .resolve(&presets, &defaults)
            .expect("Should resolve to Raw mode");
        assert_eq!(resolved.data_type, DataType::Raw);
        assert_eq!(resolved.address, vec![100, 101, 102]);
    }

    #[test]
    fn test_tombstone_resolution() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "TombstoneSensor"
address = [-1, 62, 63, 64]
data_type = "U64"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).expect("Should deserialize TOML");
        let sensors = config.resolve().expect("Should resolve tombstone");
        assert_eq!(sensors[0].data_type, DataType::U64);
        assert_eq!(sensors[0].address, vec![-1, 62, 63, 64]);
    }

    #[test]
    fn test_explicit_list_wrong_size_error() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        let raw = RawSensorDefinition {
            name: "test_size_err".into(),
            address: Addresses::Multiple(vec![100, 101]),
            data_type: Some("U16".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };

        let result = raw.resolve(&presets, &defaults);
        assert!(result.is_err());
        if let Err(crate::error::Error::ConfigMismatch { sensor, message }) = result {
            assert_eq!(sensor, "test_size_err");
            assert!(message
                .contains("Explicit address list has 2 registers, but data_type U16 requires 1"));
        } else {
            panic!("Expected ConfigMismatch error, got {:?}", result);
        }
    }

    #[test]
    fn test_u48_resolution() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        // Single address
        let raw = RawSensorDefinition {
            name: "test_u48".into(),
            address: Addresses::Single(100),
            data_type: Some("U48".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };
        let resolved = raw.resolve(&presets, &defaults).unwrap();
        assert_eq!(resolved.address, vec![100, 101, 102]);
        assert_eq!(resolved.data_type, DataType::U48);

        // Explicit list
        let raw_list = RawSensorDefinition {
            name: "test_u48_list".into(),
            address: Addresses::Multiple(vec![100, 101, 102]),
            data_type: Some("U48".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };
        let resolved_list = raw_list.resolve(&presets, &defaults).unwrap();
        assert_eq!(resolved_list.address, vec![100, 101, 102]);
    }

    #[test]
    fn test_raw_mode_single_address() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        let raw = RawSensorDefinition {
            name: "test_raw".into(),
            address: Addresses::Single(100),
            data_type: Some("Raw".to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        };
        let resolved = raw.resolve(&presets, &defaults).unwrap();
        assert_eq!(resolved.address, vec![100]);
        assert_eq!(resolved.data_type, DataType::Raw);
    }

    #[test]
    fn test_explicit_list_correct_mapping() {
        let presets = HashMap::new();
        let defaults = SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        };

        let types = vec![
            ("U16", DataType::U16, vec![100]),
            ("I16", DataType::I16, vec![100]),
            ("U32", DataType::U32, vec![100, 101]),
            ("I32", DataType::I32, vec![100, 101]),
            ("F32", DataType::F32, vec![100, 101]),
            ("U64", DataType::U64, vec![100, 101, 102, 103]),
            ("I64", DataType::I64, vec![100, 101, 102, 103]),
        ];

        for (dt_name, dt, addrs) in types {
            let raw = RawSensorDefinition {
                name: format!("test_{}", dt_name),
                address: Addresses::Multiple(addrs.clone()),
                data_type: Some(dt_name.to_string()),
                endian: None,
                object_type: None,
                scale: None,
                unit: None,
                bitmask: None,
                mapping: None,
                offset: None,
            };
            let resolved = raw
                .resolve(&presets, &defaults)
                .expect("Should resolve correctly");
            assert_eq!(resolved.address, addrs);
            assert_eq!(resolved.data_type, dt);
        }
    }

    #[test]
    fn test_preset_basic() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[presets.MyPreset]
data_type = "U32"
scale = 0.5
[[sensors]]
name = "S1"
address = 100
data_type = "MyPreset"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        assert_eq!(resolved[0].data_type, DataType::U32);
        assert_eq!(resolved[0].scale, 0.5);
        assert_eq!(resolved[0].address, vec![100, 101]);
    }

    #[test]
    fn test_preset_recursive() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[presets.Base]
data_type = "U16"
scale = 10.0
[presets.Derived]
data_type = "Base"
unit = "V"
[[sensors]]
name = "S1"
address = 100
data_type = "Derived"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        assert_eq!(resolved[0].data_type, DataType::U16);
        assert_eq!(resolved[0].scale, 10.0);
        assert_eq!(resolved[0].unit, "V");
    }

    #[test]
    fn test_preset_merging() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[presets.EnumBase]
data_type = "U16"
mapping = { 0 = "Off", 1 = "On" }
[[sensors]]
name = "S1"
address = 100
data_type = "EnumBase"
mapping = { 1 = "Active", 2 = "Error" }
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        let mapping = resolved[0].mapping.as_ref().unwrap();
        assert_eq!(mapping.get(&0).unwrap(), "Off");
        assert_eq!(mapping.get(&1).unwrap(), "Active");
        assert_eq!(mapping.get(&2).unwrap(), "Error");
    }

    #[test]
    fn test_preset_circular_error() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[presets.A]
data_type = "B"
[presets.B]
data_type = "A"
[[sensors]]
name = "S1"
address = 100
data_type = "A"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let result = config.resolve();
        assert!(result.is_err());
        assert!(format!("{:?}", result).contains("Circular preset reference"));
    }

    #[test]
    fn test_preset_builtin_conflict_error() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[presets.U16]
scale = 2.0
[[sensors]]
name = "S1"
address = 100
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let result = config.resolve();
        assert!(result.is_err());
        assert!(format!("{:?}", result).contains("is a built-in DataType"));
    }

    #[test]
    fn test_preset_inheritance_global() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[defaults]
endian = "Little"
[presets.P1]
data_type = "U32"
# No endian here, should take default
[presets.P2]
data_type = "P1"
endian = "Big"
[[sensors]]
name = "S1"
address = 100
data_type = "P1"
[[sensors]]
name = "S2"
address = 200
data_type = "P2"
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        assert_eq!(resolved[0].endian, Endianness::Little);
        assert_eq!(resolved[1].endian, Endianness::Big);
    }

    #[test]
    fn test_sensor_offset_resolution() {
        let toml_str = r#"
brand = "Test"
model = "TestModel"
[[sensors]]
name = "With offset"
address = 217
scale = 0.1
offset = -1000.0
[[sensors]]
name = "Without offset"
address = 100
scale = 0.1
"#;
        let config: DeviceConfig = toml::from_str(toml_str).unwrap();
        let resolved = config.resolve().unwrap();
        // A sensor with an offset keeps its offset and its scale.
        assert_eq!(resolved[0].offset, -1000.0);
        assert_eq!(resolved[0].scale, 0.1);
        // A sensor without an offset gets the default 0.
        assert_eq!(resolved[1].offset, 0.0);
        assert_eq!(resolved[1].scale, 0.1);
    }

    #[test]
    fn test_resolution_coverage_gaps() {
        let mut presets = HashMap::new();
        let mut mapping = HashMap::new();
        mapping.insert(1, "Value".to_string());
        presets.insert(
            "MappingPreset".to_string(),
            RawPreset {
                mapping: Some(mapping),
                data_type: Some("U16".to_string()),
                ..Default::default()
            },
        );

        let defaults = SensorDefaults::default();

        // A preset supplies its mapping when the sensor has none.
        let raw1 = RawSensorDefinition {
            name: "S1".into(),
            address: 100u16.into(),
            data_type: Some("MappingPreset".to_string()),
            offset: None,
            ..Default::default()
        };
        let res1 = raw1.resolve(&presets, &defaults).unwrap();
        assert_eq!(res1.mapping.unwrap().get(&1).unwrap(), "Value");

        // An unknown preset name is an error.
        let raw2 = RawSensorDefinition {
            name: "S2".into(),
            address: 200u16.into(),
            data_type: Some("UnknownType".to_string()),
            offset: None,
            ..Default::default()
        };
        let res2 = raw2.resolve(&presets, &defaults);
        assert!(res2.is_err());
        assert!(format!("{:?}", res2).contains("Unknown DataType or Preset: UnknownType"));

        // A single address defaults to U16 when no type is set.
        let raw3 = RawSensorDefinition {
            name: "S3".into(),
            address: 300u16.into(),
            data_type: None,
            offset: None,
            ..Default::default()
        };
        let res3 = raw3.resolve(&presets, &defaults).unwrap();
        assert_eq!(res3.data_type, DataType::U16);
    }
}

#[cfg(test)]
mod address_range_tests {
    use super::*;

    fn raw(name: &str, address: Addresses, data_type: Option<&str>) -> RawSensorDefinition {
        RawSensorDefinition {
            name: name.to_string(),
            address,
            data_type: data_type.map(|s| s.to_string()),
            endian: None,
            object_type: None,
            scale: None,
            unit: None,
            bitmask: None,
            mapping: None,
            offset: None,
        }
    }

    fn defaults() -> SensorDefaults {
        SensorDefaults {
            endian: Some(Endianness::Big),
            data_type: Some("U16".to_string()),
            object_type: Some(ModbusObjectType::HoldingRegister),
            scale: Some(1.0),
        }
    }

    /// A single address that expands beyond 65535 (multi
    /// register type) must fail, not wrap.
    #[test]
    fn test_single_address_expansion_over_65535_errors() {
        let result = raw("Over", Addresses::Single(65535), Some("U32"))
            .resolve(&HashMap::new(), &defaults());
        match result {
            Err(Error::AddressOutOfRange { sensor, address }) => {
                assert_eq!(sensor, "Over");
                assert_eq!(address, 65536);
            }
            other => panic!("Expected AddressOutOfRange, got {:?}", other.map(|_| ())),
        }
    }

    /// A single address itself above 65535 must fail.
    #[test]
    fn test_single_address_above_65535_errors() {
        let result =
            raw("Big", Addresses::Single(70000), Some("U16")).resolve(&HashMap::new(), &defaults());
        assert!(matches!(result, Err(Error::AddressOutOfRange { .. })));
    }

    /// An explicit list with an address above 65535 must fail.
    #[test]
    fn test_multiple_address_above_65535_errors() {
        let result = raw("List", Addresses::Multiple(vec![100, 70000]), Some("Raw"))
            .resolve(&HashMap::new(), &defaults());
        assert!(matches!(result, Err(Error::AddressOutOfRange { .. })));
    }

    /// Negative addresses stay tombstones
    /// for the read path; they must still resolve.
    #[test]
    fn test_negative_addresses_stay_tombstones() {
        let result = raw("Tomb", Addresses::Multiple(vec![-1, 62]), Some("Raw"))
            .resolve(&HashMap::new(), &defaults());
        match result {
            Ok(sensor) => assert_eq!(sensor.address, vec![-1, 62]),
            other => panic!("Expected tombstone resolution, got err {:?}", other.err()),
        }
    }
}

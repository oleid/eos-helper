use crate::error::Error;
use crate::types::{swap_bytes, DataType, Endianness, ModbusObjectType, SensorValue};
use serde::{Deserialize, Serialize};

/// Returns the inclusive numeric range of a data type. F32 stores a
/// bit pattern and Raw stores the words as given: they have no
/// numeric range.
fn type_range(data_type: DataType) -> Option<(i128, i128)> {
    match data_type {
        DataType::U16 => Some((0, u16::MAX as i128)),
        DataType::I16 => Some((i16::MIN as i128, i16::MAX as i128)),
        DataType::U32 => Some((0, u32::MAX as i128)),
        DataType::I32 => Some((i32::MIN as i128, i32::MAX as i128)),
        DataType::U48 => Some((0, (1i128 << 48) - 1)),
        DataType::U64 => Some((0, u64::MAX as i128)),
        DataType::I64 => Some((i64::MIN as i128, i64::MAX as i128)),
        DataType::F32 | DataType::Raw => None,
    }
}

/// The raw value for scale -1.0 and offset 0.0 on a signed type: the
/// raw value is the negated value, wrapped in the type. The most
/// negative value has no positive raw value, so it wraps to itself.
/// This keeps parse(encode(x)) == x for every value x of the type
/// range. A value outside the type range stays an encoding error.
fn encode_negated(i: i64, data_type: DataType, sensor: &str) -> Result<u64, Error> {
    check_value_range(i as i128, data_type, sensor)?;
    Ok(match data_type {
        DataType::I16 => (i as i16).wrapping_neg() as u16 as u64,
        DataType::I32 => (i as i32).wrapping_neg() as u32 as u64,
        DataType::I64 => i.wrapping_neg() as u64,
        other => {
            return Err(Error::EncodingError {
                sensor: sensor.to_string(),
                message: format!(
                    "Scale -1.0 is only supported on signed data types, not on {:?}",
                    other
                ),
            })
        }
    })
}

/// A value outside the range of the data type is an encoding error
/// with the value, the data type, and the range. The write path must
/// not turn it into a truncated register value.
fn check_value_range(value: i128, data_type: DataType, sensor: &str) -> Result<(), Error> {
    if let Some((min, max)) = type_range(data_type) {
        if value < min || value > max {
            return Err(Error::EncodingError {
                sensor: sensor.to_string(),
                message: format!(
                    "The value {} does not fit in the data type {:?} (range {} to {})",
                    value, data_type, min, max
                ),
            });
        }
    }
    Ok(())
}

/// Converts a scaled raw value (value / scale - offset) to the
/// register bit pattern. The value is rounded to the nearest whole
/// number first, so 0.3 / 0.1 gives 3 and not 2. NaN, infinity, and
/// negative results on unsigned data types are errors: the write
/// path must not turn them into a silent 0. A value outside the
/// range of the data type is an error too: the write path must not
/// truncate it. Signed data types keep negative values as two's
/// complement.
fn scale_raw_to_u64(scaled: f64, sensor: &str, data_type: DataType) -> Result<u64, Error> {
    if scaled.is_nan() || scaled.is_infinite() {
        return Err(Error::EncodingError {
            sensor: sensor.to_string(),
            message: "The value does not map to a finite register value (NaN or infinity)".into(),
        });
    }
    let rounded = scaled.round();
    let signed = matches!(data_type, DataType::I16 | DataType::I32 | DataType::I64);
    if rounded < 0.0 && !signed {
        return Err(Error::EncodingError {
            sensor: sensor.to_string(),
            message: format!(
                "The encoded value {} is negative, but the data type is unsigned",
                scaled
            ),
        });
    }
    // The cast to i128 saturates, so a value above the range of any
    // data type stays above the range and fails the check.
    check_value_range(rounded as i128, data_type, sensor)?;
    Ok(if signed {
        rounded as i64 as u64
    } else {
        rounded as u64
    })
}

/// Definition of a single sensor or setting (resolved form).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SensorDefinition {
    pub name: String,
    pub address: Vec<i32>,
    pub data_type: DataType,
    pub endian: Endianness,
    pub object_type: ModbusObjectType,
    pub scale: f64,
    /// The offset that the parser adds to the raw value before it
    /// applies the scale: value = (raw + offset) * scale. The default
    /// is 0, so definitions without an offset keep the old behaviour.
    #[serde(default)]
    pub offset: f64,
    pub unit: String,
    pub bitmask: Option<u64>,
    pub mapping: Option<std::collections::HashMap<u64, String>>,
}

impl SensorDefinition {
    /// Parse a raw Modbus register value into a SensorValue.
    pub fn parse(&self, raw_values: &[u16]) -> Result<SensorValue, Error> {
        if self.data_type == DataType::Raw {
            return Ok(SensorValue::Array(raw_values.to_vec()));
        }

        // Handle tombstones by injecting zeros
        let mut actual_raw = Vec::with_capacity(self.address.len());
        let mut raw_idx = 0;
        for &addr in &self.address {
            if addr < 0 {
                actual_raw.push(0u16);
            } else {
                if raw_idx < raw_values.len() {
                    actual_raw.push(raw_values[raw_idx]);
                    raw_idx += 1;
                } else {
                    // If we have fewer raw values than non-tombstone addresses, it's an error
                    return Err(Error::InsufficientRegisters {
                        sensor: self.name.clone(),
                        data_type: self.data_type,
                        expected: self.address.iter().filter(|&&a| a >= 0).count(),
                        actual: raw_values.len(),
                    });
                }
            }
        }
        let raw_values = &actual_raw;

        let mut combined: u64 = match self.data_type {
            DataType::U16 | DataType::I16 => {
                if raw_values.is_empty() {
                    return Err(Error::InsufficientRegisters {
                        sensor: self.name.clone(),
                        data_type: self.data_type,
                        expected: 1,
                        actual: raw_values.len(),
                    });
                }
                raw_values[0] as u64
            }
            DataType::U32 | DataType::I32 | DataType::F32 => {
                if raw_values.len() < 2 {
                    return Err(Error::InsufficientRegisters {
                        sensor: self.name.clone(),
                        data_type: self.data_type,
                        expected: 2,
                        actual: raw_values.len(),
                    });
                }
                match self.endian {
                    Endianness::Big => ((raw_values[0] as u64) << 16) | (raw_values[1] as u64),
                    Endianness::Little => ((raw_values[1] as u64) << 16) | (raw_values[0] as u64),
                    Endianness::MidBig => {
                        let word0 = swap_bytes(raw_values[0]);
                        let word1 = swap_bytes(raw_values[1]);
                        ((word0 as u64) << 16) | (word1 as u64)
                    }
                    Endianness::MidLittle => {
                        let word0 = swap_bytes(raw_values[0]);
                        let word1 = swap_bytes(raw_values[1]);
                        ((word1 as u64) << 16) | (word0 as u64)
                    }
                }
            }
            DataType::U48 => {
                if raw_values.len() < 3 {
                    return Err(Error::InsufficientRegisters {
                        sensor: self.name.clone(),
                        data_type: self.data_type,
                        expected: 3,
                        actual: raw_values.len(),
                    });
                }
                match self.endian {
                    Endianness::Big => {
                        ((raw_values[0] as u64) << 32)
                            | ((raw_values[1] as u64) << 16)
                            | (raw_values[2] as u64)
                    }
                    Endianness::Little => {
                        ((raw_values[2] as u64) << 32)
                            | ((raw_values[1] as u64) << 16)
                            | (raw_values[0] as u64)
                    }
                    Endianness::MidBig => {
                        let w0 = swap_bytes(raw_values[0]) as u64;
                        let w1 = swap_bytes(raw_values[1]) as u64;
                        let w2 = swap_bytes(raw_values[2]) as u64;
                        (w0 << 32) | (w1 << 16) | w2
                    }
                    Endianness::MidLittle => {
                        let w0 = swap_bytes(raw_values[0]) as u64;
                        let w1 = swap_bytes(raw_values[1]) as u64;
                        let w2 = swap_bytes(raw_values[2]) as u64;
                        (w2 << 32) | (w1 << 16) | w0
                    }
                }
            }
            DataType::U64 | DataType::I64 => {
                if raw_values.len() < 4 {
                    return Err(Error::InsufficientRegisters {
                        sensor: self.name.clone(),
                        data_type: self.data_type,
                        expected: 4,
                        actual: raw_values.len(),
                    });
                }
                match self.endian {
                    Endianness::Big => {
                        ((raw_values[0] as u64) << 48)
                            | ((raw_values[1] as u64) << 32)
                            | ((raw_values[2] as u64) << 16)
                            | (raw_values[3] as u64)
                    }
                    Endianness::Little => {
                        ((raw_values[3] as u64) << 48)
                            | ((raw_values[2] as u64) << 32)
                            | ((raw_values[1] as u64) << 16)
                            | (raw_values[0] as u64)
                    }
                    Endianness::MidBig => {
                        let w0 = swap_bytes(raw_values[0]) as u64;
                        let w1 = swap_bytes(raw_values[1]) as u64;
                        let w2 = swap_bytes(raw_values[2]) as u64;
                        let w3 = swap_bytes(raw_values[3]) as u64;
                        (w0 << 48) | (w1 << 32) | (w2 << 16) | w3
                    }
                    Endianness::MidLittle => {
                        let w0 = swap_bytes(raw_values[0]) as u64;
                        let w1 = swap_bytes(raw_values[1]) as u64;
                        let w2 = swap_bytes(raw_values[2]) as u64;
                        let w3 = swap_bytes(raw_values[3]) as u64;
                        (w3 << 48) | (w2 << 32) | (w1 << 16) | w0
                    }
                }
            }
            // Raw returns at the top of parse; this arm is an
            // internal error, not a panic.
            DataType::Raw => {
                return Err(Error::EncodingError {
                    sensor: self.name.clone(),
                    message: "Raw data type is handled before scalar parsing".into(),
                });
            }
        };

        if let Some(mask) = self.bitmask {
            combined &= mask;
            if let Some(mapping) = &self.mapping {
                let mapped = mapping
                    .get(&combined)
                    .cloned()
                    .unwrap_or_else(|| format!("Unknown ({})", combined));
                return Ok(SensorValue::Text(mapped));
            }
            return Ok(SensorValue::Boolean(combined != 0));
        }

        if let Some(mapping) = &self.mapping {
            let mapped = mapping
                .get(&combined)
                .cloned()
                .unwrap_or_else(|| format!("Unknown ({})", combined));
            return Ok(SensorValue::Text(mapped));
        }

        // Determine if we can keep integer precision
        let is_signed = matches!(
            self.data_type,
            DataType::I16 | DataType::I32 | DataType::I64
        );
        // An offset forces the float path: the formula is
        // value = (raw + offset) * scale.
        let can_be_integer =
            self.offset == 0.0 && ((self.scale == 1.0) || (is_signed && self.scale == -1.0));

        if can_be_integer {
            // A signed value wraps in its own type after the scale:
            // with scale -1.0 the raw value i16::MIN would give
            // +32768, which does not fit in i16. The cast back to
            // the type wraps it to i16::MIN, so parse(encode(x)) ==
            // x holds for every value x of the type range.
            match self.data_type {
                DataType::U16 => Ok(SensorValue::Unsigned(combined as u16 as u64)),
                DataType::I16 => Ok(SensorValue::Integer(
                    ((combined as u16 as i16 as i64).wrapping_mul(self.scale as i64)) as i16 as i64,
                )),
                DataType::U32 => Ok(SensorValue::Unsigned(combined as u32 as u64)),
                DataType::I32 => Ok(SensorValue::Integer(
                    ((combined as u32 as i32 as i64).wrapping_mul(self.scale as i64)) as i32 as i64,
                )),
                DataType::U64 => Ok(SensorValue::Unsigned(combined)),
                DataType::I64 => Ok(SensorValue::Integer(
                    (combined as i64).wrapping_mul(self.scale as i64),
                )),
                DataType::F32 => Ok(SensorValue::Float(f32::from_bits(combined as u32) as f64)),
                DataType::U48 => Ok(SensorValue::Unsigned(combined)),
                DataType::Raw => Err(Error::EncodingError {
                    sensor: self.name.clone(),
                    message: "Raw data type is handled before scalar parsing".into(),
                }),
            }
        } else {
            let value: f64 = match self.data_type {
                DataType::U16 => combined as u16 as f64,
                DataType::I16 => (combined as u16 as i16) as f64,
                DataType::U32 => combined as u32 as f64,
                DataType::I32 => (combined as u32 as i32) as f64,
                DataType::U48 => combined as f64,
                DataType::F32 => f32::from_bits(combined as u32) as f64,
                DataType::U64 => combined as f64,
                DataType::I64 => combined as i64 as f64,
                DataType::Raw => {
                    return Err(Error::EncodingError {
                        sensor: self.name.clone(),
                        message: "Raw data type is handled before scalar parsing".into(),
                    })
                }
            };
            Ok(SensorValue::Float((value + self.offset) * self.scale))
        }
    }

    pub fn encode(&self, value: SensorValue) -> Result<Vec<u16>, Error> {
        if self.data_type == DataType::Raw {
            if let SensorValue::Array(v) = value {
                return Ok(v);
            } else {
                return Err(Error::EncodingError {
                    sensor: self.name.clone(),
                    message: format!(
                        "Expected SensorValue::Array for DataType::Raw, got {:?}",
                        value
                    ),
                });
            }
        }

        // A bitmask wider than 16 bits does not fit in a register:
        // fail with a clear error instead of truncating.
        if let Some(mask) = self.bitmask {
            if mask > u16::MAX as u64 {
                return Err(Error::BitmaskTooWide {
                    sensor: self.name.clone(),
                    mask,
                });
            }
        }

        let is_signed = matches!(
            self.data_type,
            DataType::I16 | DataType::I32 | DataType::I64
        );
        let is_f32 = matches!(self.data_type, DataType::F32);
        // F32 keeps a sign in its bit pattern: negative raw values
        // are valid for it, like for the signed integer types.
        let allows_negative = is_signed || is_f32;

        // The inverse of the parse formula: raw = value / scale - offset.
        let combined: u64 = match value {
            SensorValue::Boolean(b) => {
                if let Some(mask) = self.bitmask {
                    if b {
                        mask
                    } else {
                        0
                    }
                } else if b {
                    1
                } else {
                    0
                }
            }
            SensorValue::Float(f) if is_f32 => {
                // F32 keeps the float bits of the scaled value; the
                // bit pattern is the raw register content.
                let scaled = (f / self.scale) - self.offset;
                if scaled.is_nan() || scaled.is_infinite() {
                    return Err(Error::EncodingError {
                        sensor: self.name.clone(),
                        message: "The value does not map to a finite register value (NaN or infinity)".into(),
                    });
                }
                (scaled as f32).to_bits() as u64
            }
            SensorValue::Float(f) => {
                scale_raw_to_u64((f / self.scale) - self.offset, &self.name, self.data_type)?
            }
            SensorValue::Integer(i) => {
                if self.scale == 1.0 && self.offset == 0.0 {
                    // Neutral scale and offset: the integer value
                    // becomes the raw pattern without a float
                    // round trip, which would lose precision on
                    // large values.
                    if i < 0 && !allows_negative {
                        return Err(Error::EncodingError {
                            sensor: self.name.clone(),
                            message: format!(
                                "The encoded value {} is negative, but the data type is unsigned",
                                i
                            ),
                        });
                    }
                    check_value_range(i as i128, self.data_type, &self.name)?;
                    i as u64
                } else if is_signed && self.scale == -1.0 && self.offset == 0.0 {
                    // Scale -1: the raw value is the negated value,
                    // wrapped in the type (the most negative
                    // value round trips to itself).
                    encode_negated(i, self.data_type, &self.name)?
                } else {
                    scale_raw_to_u64(
                        (i as f64 / self.scale) - self.offset,
                        &self.name,
                        self.data_type,
                    )?
                }
            }
            SensorValue::Unsigned(u) => {
                if self.scale == 1.0 && self.offset == 0.0 {
                    // Neutral scale and offset: no float round trip,
                    // so large values stay exact.
                    check_value_range(u as i128, self.data_type, &self.name)?;
                    u
                } else {
                    scale_raw_to_u64(
                        (u as f64 / self.scale) - self.offset,
                        &self.name,
                        self.data_type,
                    )?
                }
            }
            SensorValue::Text(_) | SensorValue::Array(_) => {
                return Err(Error::EncodingError {
                    sensor: self.name.clone(),
                    message: format!("Cannot encode {:?} variant to registers as it is not supported by any DataType", value),
                })
            }
        };

        let words = match self.data_type {
            DataType::U16 | DataType::I16 => vec![combined as u16],
            DataType::U32 | DataType::I32 | DataType::F32 => {
                let w0 = (combined >> 16) as u16;
                let w1 = combined as u16;
                match self.endian {
                    Endianness::Big => vec![w0, w1],
                    Endianness::Little => vec![w1, w0],
                    Endianness::MidBig => vec![swap_bytes(w0), swap_bytes(w1)],
                    Endianness::MidLittle => vec![swap_bytes(w1), swap_bytes(w0)],
                }
            }
            DataType::U48 => {
                let w0 = (combined >> 32) as u16;
                let w1 = (combined >> 16) as u16;
                let w2 = combined as u16;
                match self.endian {
                    Endianness::Big => vec![w0, w1, w2],
                    Endianness::Little => vec![w2, w1, w0],
                    Endianness::MidBig => vec![swap_bytes(w0), swap_bytes(w1), swap_bytes(w2)],
                    Endianness::MidLittle => vec![swap_bytes(w2), swap_bytes(w1), swap_bytes(w0)],
                }
            }
            DataType::U64 | DataType::I64 => {
                let w0 = (combined >> 48) as u16;
                let w1 = (combined >> 32) as u16;
                let w2 = (combined >> 16) as u16;
                let w3 = combined as u16;
                match self.endian {
                    Endianness::Big => vec![w0, w1, w2, w3],
                    Endianness::Little => vec![w3, w2, w1, w0],
                    Endianness::MidBig => vec![
                        swap_bytes(w0),
                        swap_bytes(w1),
                        swap_bytes(w2),
                        swap_bytes(w3),
                    ],
                    Endianness::MidLittle => vec![
                        swap_bytes(w3),
                        swap_bytes(w2),
                        swap_bytes(w1),
                        swap_bytes(w0),
                    ],
                }
            }
            DataType::Raw => {
                return Err(Error::EncodingError {
                    sensor: self.name.clone(),
                    message: "Raw data type is handled before word splitting".into(),
                });
            }
        };

        // Filter out tombstones
        let mut filtered = Vec::new();
        for (i, &addr) in self.address.iter().enumerate() {
            if addr >= 0 {
                if let Some(&word) = words.get(i) {
                    filtered.push(word);
                }
            }
        }
        Ok(filtered)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_u48_endianness_parsing_encoding() {
        let mut def = SensorDefinition {
            name: "test_u48".into(),
            address: vec![100, 101, 102],
            data_type: DataType::U48,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let raw = [0x1122, 0x3344, 0x5566];
        let expected = 0x112233445566u64;

        // Big
        def.endian = Endianness::Big;
        assert_eq!(def.parse(&raw).unwrap(), SensorValue::Unsigned(expected));
        assert_eq!(def.encode(SensorValue::Unsigned(expected)).unwrap(), raw);

        // Little
        def.endian = Endianness::Little;
        assert_eq!(
            def.parse(&[0x5566, 0x3344, 0x1122]).unwrap(),
            SensorValue::Unsigned(expected)
        );
        assert_eq!(
            def.encode(SensorValue::Unsigned(expected)).unwrap(),
            vec![0x5566, 0x3344, 0x1122]
        );

        // MidBig
        def.endian = Endianness::MidBig;
        assert_eq!(
            def.parse(&[0x2211, 0x4433, 0x6655]).unwrap(),
            SensorValue::Unsigned(expected)
        );
        assert_eq!(
            def.encode(SensorValue::Unsigned(expected)).unwrap(),
            vec![0x2211, 0x4433, 0x6655]
        );

        // MidLittle
        def.endian = Endianness::MidLittle;
        assert_eq!(
            def.parse(&[0x6655, 0x4433, 0x2211]).unwrap(),
            SensorValue::Unsigned(expected)
        );
        assert_eq!(
            def.encode(SensorValue::Unsigned(expected)).unwrap(),
            vec![0x6655, 0x4433, 0x2211]
        );
    }

    #[test]
    fn test_u48_scaling() {
        let mut def = SensorDefinition {
            name: "test_u48_scale".into(),
            address: vec![100, 101, 102],
            data_type: DataType::U48,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // Parse with scale 0.1
        assert_eq!(def.parse(&[0, 0, 10]).unwrap(), SensorValue::Float(1.0));

        // Encode with scale 0.1
        assert_eq!(def.encode(SensorValue::Float(1.0)).unwrap(), vec![0, 0, 10]);

        // can_be_integer path
        def.scale = 1.0;
        assert_eq!(def.parse(&[0, 0, 10]).unwrap(), SensorValue::Unsigned(10));
    }

    #[test]
    fn test_insufficient_registers_error_cases() {
        let mut def = SensorDefinition {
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
        };

        // U16 - already tested, but for completeness
        assert!(def.parse(&[]).is_err());

        // U32
        def.data_type = DataType::U32;
        def.address = vec![100, 101];
        assert!(def.parse(&[1]).is_err());

        // U48
        def.data_type = DataType::U48;
        def.address = vec![100, 101, 102];
        assert!(def.parse(&[1, 2]).is_err());

        // U64
        def.data_type = DataType::U64;
        def.address = vec![100, 101, 102, 103];
        assert!(def.parse(&[1, 2, 3]).is_err());

        // Tombstone case
        def.address = vec![-1, 100];
        def.data_type = DataType::U32;
        // Expected 2 (1 tombstone + 1 real), actual provides 0 real
        assert!(def.parse(&[]).is_err());
    }

    #[test]
    fn test_mapping_fallback() {
        let mut mapping = std::collections::HashMap::new();
        mapping.insert(1, "ONE".into());

        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: Some(0x01),
            mapping: Some(mapping),
            offset: 0.0,
        };

        // Bitmask 1 applied to 0 is 0. 0 is not in mapping.
        assert_eq!(
            def.parse(&[0]).unwrap(),
            SensorValue::Text("Unknown (0)".into())
        );
    }

    #[test]
    fn test_encode_raw_error() {
        let def = SensorDefinition {
            name: "test_raw".into(),
            address: vec![100],
            data_type: DataType::Raw,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let result = def.encode(SensorValue::Unsigned(100));
        assert!(result.is_err());
    }

    #[test]
    fn test_parse_u64_with_tombstone() {
        let def = SensorDefinition {
            name: "test_tombstone".into(),
            address: vec![-1, 62, 63, 64],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        // We only provide 3 values because there are 3 non-negative addresses
        let val = def.parse(&[0x1234, 0x5678, 0x9ABC]).unwrap();
        // The first word should be 0 because of the -1 tombstone
        assert_eq!(val, SensorValue::Unsigned(0x0000123456789ABC));
    }

    #[test]
    fn test_encode_u64_with_tombstone() {
        let def = SensorDefinition {
            name: "test_tombstone".into(),
            address: vec![-1, 62, 63, 64],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        let words = def
            .encode(SensorValue::Unsigned(0x123456789ABCDEF0))
            .unwrap();
        // Should only return 3 words, ignoring the tombstone position (w0)
        assert_eq!(words, vec![0x5678, 0x9ABC, 0xDEF0]);
    }

    #[test]
    fn test_raw_mode_parsing_encoding() {
        let def = SensorDefinition {
            name: "test_raw".into(),
            address: vec![100, 101, 102],
            data_type: DataType::Raw,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        let raw_data = vec![0x1111, 0x2222, 0x3333];
        let val = def.parse(&raw_data).unwrap();
        assert_eq!(val, SensorValue::Array(raw_data.clone()));

        let encoded = def.encode(val).unwrap();
        assert_eq!(encoded, raw_data);
    }

    #[test]
    fn test_parse_u16_float() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "V".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        let val = def.parse(&[1234]).unwrap();
        assert_eq!(val, SensorValue::Float(123.4));
    }

    #[test]
    fn test_parse_u16_unsigned() {
        let def = SensorDefinition {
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
        };
        let val = def.parse(&[1234]).unwrap();
        assert_eq!(val, SensorValue::Unsigned(1234));
    }

    #[test]
    fn test_parse_i16_integer() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100],
            data_type: DataType::I16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: -1.0,
            unit: "W".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        // 0xFFFF is -1 in i16. Scaled by -1, it should be 1.
        let val = def.parse(&[0xFFFF]).unwrap();
        assert_eq!(val, SensorValue::Integer(1));
    }

    #[test]
    fn test_parse_u32_unsigned() {
        let def = SensorDefinition {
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
        };
        let val = def.parse(&[0x1234, 0x5678]).unwrap();
        assert_eq!(val, SensorValue::Unsigned(0x12345678));
    }

    #[test]
    fn test_parse_f32() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::F32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        // 1.0 in IEEE 754 is 0x3f800000
        let val = def.parse(&[0x3f80, 0x0000]).unwrap();
        assert_eq!(val, SensorValue::Float(1.0));
    }

    #[test]
    fn test_parse_bitmask() {
        let def = SensorDefinition {
            name: "test".into(),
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
        let val = def.parse(&[0x04]).unwrap();
        assert_eq!(val, SensorValue::Boolean(true));

        let val = def.parse(&[0x08]).unwrap();
        assert_eq!(val, SensorValue::Boolean(false));
    }

    #[test]
    fn test_encode_scaling() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 10.0,
            unit: "W".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        // 5000W / 10.0 = 500
        let val = def.encode(SensorValue::Float(5000.0)).unwrap();
        assert_eq!(val, vec![500]);
    }

    #[test]
    fn test_encode_bitmask() {
        let def = SensorDefinition {
            name: "test".into(),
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
        // True should encode to the mask itself
        let val = def.encode(SensorValue::Boolean(true)).unwrap();
        assert_eq!(val, vec![0x04]);

        // False should encode to 0
        let val = def.encode(SensorValue::Boolean(false)).unwrap();
        assert_eq!(val, vec![0]);
    }

    #[test]
    fn test_parse_u64_unsigned() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101, 102, 103],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        let val = def.parse(&[0x1122, 0x3344, 0x5566, 0x7788]).unwrap();
        assert_eq!(val, SensorValue::Unsigned(0x1122334455667788));
    }

    #[test]
    fn test_parse_endianness_variants_u32() {
        let mut def = SensorDefinition {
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
        };

        // Big Endian: (A, B, C, D)
        def.endian = Endianness::Big;
        assert_eq!(
            def.parse(&[0x1234, 0x5678]).unwrap(),
            SensorValue::Unsigned(0x12345678)
        );

        // Little Endian: (C, D, A, B) - Word Swapped Big
        def.endian = Endianness::Little;
        assert_eq!(
            def.parse(&[0x5678, 0x1234]).unwrap(),
            SensorValue::Unsigned(0x12345678)
        );

        // MidBig: (B, A, D, C) - Byte Swapped Big
        def.endian = Endianness::MidBig;
        assert_eq!(
            def.parse(&[0x3412, 0x7856]).unwrap(),
            SensorValue::Unsigned(0x12345678)
        );

        // MidLittle: (D, C, B, A) - Full Little Endian
        def.endian = Endianness::MidLittle;
        assert_eq!(
            def.parse(&[0x7856, 0x3412]).unwrap(),
            SensorValue::Unsigned(0x12345678)
        );
    }

    #[test]
    fn test_u64_endianness_parsing() {
        let mut def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101, 102, 103],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let raw = [0x1122, 0x3344, 0x5566, 0x7788];
        let expected = 0x1122334455667788u64;

        // Big
        def.endian = Endianness::Big;
        assert_eq!(def.parse(&raw).unwrap(), SensorValue::Unsigned(expected));

        // Little
        def.endian = Endianness::Little;
        assert_eq!(
            def.parse(&[0x7788, 0x5566, 0x3344, 0x1122]).unwrap(),
            SensorValue::Unsigned(expected)
        );

        // MidBig: byte-swapped big
        def.endian = Endianness::MidBig;
        assert_eq!(
            def.parse(&[0x2211, 0x4433, 0x6655, 0x8877]).unwrap(),
            SensorValue::Unsigned(expected)
        );

        // MidLittle: byte-swapped full little
        def.endian = Endianness::MidLittle;
        assert_eq!(
            def.parse(&[0x8877, 0x6655, 0x4433, 0x2211]).unwrap(),
            SensorValue::Unsigned(expected)
        );
    }

    #[test]
    fn test_u64_endianness_encoding() {
        let mut def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101, 102, 103],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let val = SensorValue::Unsigned(0x1122334455667788u64);

        // Big
        def.endian = Endianness::Big;
        assert_eq!(
            def.encode(val.clone()).unwrap(),
            vec![0x1122, 0x3344, 0x5566, 0x7788]
        );

        // Little
        def.endian = Endianness::Little;
        assert_eq!(
            def.encode(val.clone()).unwrap(),
            vec![0x7788, 0x5566, 0x3344, 0x1122]
        );

        // MidBig
        def.endian = Endianness::MidBig;
        assert_eq!(
            def.encode(val.clone()).unwrap(),
            vec![0x2211, 0x4433, 0x6655, 0x8877]
        );

        // MidLittle
        def.endian = Endianness::MidLittle;
        assert_eq!(
            def.encode(val.clone()).unwrap(),
            vec![0x8877, 0x6655, 0x4433, 0x2211]
        );
    }

    #[test]
    fn test_f32_parsing_and_encoding() {
        let def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::F32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let pi = std::f32::consts::PI;
        let bits = pi.to_bits();
        let w0 = (bits >> 16) as u16;
        let w1 = bits as u16;

        let parsed = def.parse(&[w0, w1]).unwrap();
        if let SensorValue::Float(f) = parsed {
            assert!((f - pi as f64).abs() < 1e-7);
        } else {
            panic!("Not a float: {:?}", parsed);
        }

        let encoded = def.encode(SensorValue::Float(pi as f64)).unwrap();
        assert_eq!(encoded, vec![w0, w1]);
    }

    #[test]
    fn test_insufficient_registers_error() {
        let def = SensorDefinition {
            name: "test_insufficient".into(),
            address: vec![100, 101, 102, 103],
            data_type: DataType::U64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let result = def.parse(&[0, 1, 2]);
        assert!(result.is_err());
        match result.unwrap_err() {
            Error::InsufficientRegisters {
                sensor,
                data_type,
                expected,
                actual,
            } => {
                assert_eq!(sensor, "test_insufficient");
                assert_eq!(data_type, DataType::U64);
                assert_eq!(expected, 4);
                assert_eq!(actual, 3);
            }
            e => panic!("Wrong error type: {:?}", e),
        }
    }

    #[test]
    fn test_i64_parsing_negative() {
        let def = SensorDefinition {
            name: "test_i64".into(),
            address: vec![100, 101, 102, 103],
            data_type: DataType::I64,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // -1 in I64 is all Fs
        let val = def.parse(&[0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF]).unwrap();
        assert_eq!(val, SensorValue::Integer(-1));

        let encoded = def.encode(SensorValue::Integer(-1)).unwrap();
        assert_eq!(encoded, vec![0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF]);
    }

    #[test]
    fn test_encode_text_fails() {
        let def = SensorDefinition {
            name: "test_text".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let result = def.encode(SensorValue::Text("hello".into()));
        assert!(result.is_err());
        match result.unwrap_err() {
            Error::EncodingError { sensor, .. } => assert_eq!(sensor, "test_text"),
            e => panic!("Wrong error: {:?}", e),
        }
    }

    #[test]
    fn test_i32_endianness_parsing() {
        let mut def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::I32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let val = -123456i32;
        let u_val = val as u32;
        let w0 = (u_val >> 16) as u16;
        let w1 = u_val as u16;

        // Big
        def.endian = Endianness::Big;
        assert_eq!(
            def.parse(&[w0, w1]).unwrap(),
            SensorValue::Integer(val as i64)
        );

        // Little
        def.endian = Endianness::Little;
        assert_eq!(
            def.parse(&[w1, w0]).unwrap(),
            SensorValue::Integer(val as i64)
        );

        // MidBig
        def.endian = Endianness::MidBig;
        let sw0 = w0.swap_bytes();
        let sw1 = w1.swap_bytes();
        assert_eq!(
            def.parse(&[sw0, sw1]).unwrap(),
            SensorValue::Integer(val as i64)
        );

        // MidLittle
        def.endian = Endianness::MidLittle;
        assert_eq!(
            def.parse(&[sw1, sw0]).unwrap(),
            SensorValue::Integer(val as i64)
        );
    }

    #[test]
    fn test_i32_endianness_encoding() {
        let mut def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::I32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let val = -123456i32;
        let s_val = SensorValue::Integer(val as i64);
        let u_val = val as u32;
        let w0 = (u_val >> 16) as u16;
        let w1 = u_val as u16;
        let sw0 = w0.swap_bytes();
        let sw1 = w1.swap_bytes();

        def.endian = Endianness::Big;
        assert_eq!(def.encode(s_val.clone()).unwrap(), vec![w0, w1]);

        def.endian = Endianness::Little;
        assert_eq!(def.encode(s_val.clone()).unwrap(), vec![w1, w0]);

        def.endian = Endianness::MidBig;
        assert_eq!(def.encode(s_val.clone()).unwrap(), vec![sw0, sw1]);

        def.endian = Endianness::MidLittle;
        assert_eq!(def.encode(s_val.clone()).unwrap(), vec![sw1, sw0]);
    }

    #[test]
    fn test_insufficient_registers_u16() {
        let def = SensorDefinition {
            name: "test_u16".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let result = def.parse(&[]);
        assert!(result.is_err());
        match result.unwrap_err() {
            Error::InsufficientRegisters {
                sensor,
                data_type,
                expected,
                actual,
            } => {
                assert_eq!(sensor, "test_u16");
                assert_eq!(data_type, DataType::U16);
                assert_eq!(expected, 1);
                assert_eq!(actual, 0);
            }
            e => panic!("Wrong error type: {:?}", e),
        }
    }

    #[test]
    fn test_encode_integer_negative_scale() {
        let def = SensorDefinition {
            name: "test_neg_scale".into(),
            address: vec![100],
            data_type: DataType::I16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: -1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // Scale -1.0 encodes 100 as the signed raw value -100.
        let encoded = def.encode(SensorValue::Integer(100)).unwrap();
        assert_eq!(encoded, vec![(-100i16 as u16)]);
    }

    /// A signed sensor definition with scale -1.0 and offset 0.
    fn neg_scale_def(data_type: DataType, address: Vec<i32>) -> SensorDefinition {
        SensorDefinition {
            name: "neg_scale".into(),
            address,
            data_type,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: -1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        }
    }

    #[test]
    fn test_roundtrip_signed_types_with_scale_minus_one() {
        // With scale -1.0, every value of the type range must
        // survive encode and parse: parse(encode(x)) == x. The most
        // negative value has no positive raw value, so it wraps to
        // itself in both directions.
        let cases: Vec<(DataType, Vec<i32>, Vec<i64>)> = vec![
            (
                DataType::I16,
                vec![100],
                vec![i16::MIN as i64, -1000, -1, 0, 1, 1000, i16::MAX as i64],
            ),
            (
                DataType::I32,
                vec![100, 101],
                vec![
                    i32::MIN as i64,
                    -100_000,
                    -1,
                    0,
                    1,
                    100_000,
                    i32::MAX as i64,
                ],
            ),
            (
                DataType::I64,
                vec![100, 101, 102, 103],
                vec![i64::MIN, -1_000_000_000, -1, 0, 1, 1_000_000_000, i64::MAX],
            ),
        ];
        for (data_type, address, values) in cases {
            let def = neg_scale_def(data_type, address);
            for x in values {
                let raw = def
                    .encode(SensorValue::Integer(x))
                    .unwrap_or_else(|e| panic!("encode of {x} as {data_type:?} failed: {e}"));
                let back = def
                    .parse(&raw)
                    .unwrap_or_else(|e| panic!("parse of {raw:?} as {data_type:?} failed: {e}"));
                assert_eq!(
                    back,
                    SensorValue::Integer(x),
                    "the roundtrip failed for {data_type:?} value {x}"
                );
            }
        }
    }

    #[test]
    fn test_encode_scale_minus_one_rejects_out_of_range_value() {
        // A value outside the type range stays an encoding error,
        // also with scale -1.0: the write path must not turn it
        // into a wrapped register value.
        let def = neg_scale_def(DataType::I16, vec![100]);
        let too_big = def.encode(SensorValue::Integer(i16::MAX as i64 + 1));
        assert!(
            matches!(too_big, Err(Error::EncodingError { .. })),
            "a value above the type range must fail, got {too_big:?}"
        );
        let too_small = def.encode(SensorValue::Integer(i16::MIN as i64 - 1));
        assert!(
            matches!(too_small, Err(Error::EncodingError { .. })),
            "a value below the type range must fail, got {too_small:?}"
        );
    }

    #[test]
    fn test_encode_integer_float_scaling() {
        let def = SensorDefinition {
            name: "test_scaling".into(),
            address: vec![100],
            data_type: DataType::I16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // 10 / 0.1 = 100
        let encoded = def.encode(SensorValue::Integer(10)).unwrap();
        assert_eq!(encoded, vec![100]);
    }

    #[test]
    fn test_encode_unsigned_float_scaling() {
        let def = SensorDefinition {
            name: "test_scaling".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // 10 / 0.1 = 100
        let encoded = def.encode(SensorValue::Unsigned(10)).unwrap();
        assert_eq!(encoded, vec![100]);
    }

    #[test]
    fn test_f32_encode_non_float_variant() {
        let def = SensorDefinition {
            name: "test_f32".into(),
            address: vec![100, 101],
            data_type: DataType::F32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let encoded = def.encode(SensorValue::Unsigned(100)).unwrap();
        assert_eq!(encoded, vec![0, 100]);
    }

    #[test]
    fn test_insufficient_registers_u32() {
        let def = SensorDefinition {
            name: "test_u32".into(),
            address: vec![100, 101],
            data_type: DataType::U32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        let result = def.parse(&[100]);
        assert!(result.is_err());
        match result.unwrap_err() {
            Error::InsufficientRegisters {
                sensor,
                data_type,
                expected,
                actual,
            } => {
                assert_eq!(sensor, "test_u32");
                assert_eq!(data_type, DataType::U32);
                assert_eq!(expected, 2);
                assert_eq!(actual, 1);
            }
            _ => panic!("Wrong error type"),
        }
    }

    #[test]
    fn test_parse_scaling_variants() {
        let mut def = SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type: DataType::I32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        // I32 Scaling
        let val = 123456789;
        let w0 = (val >> 16) as u16;
        let w1 = val as u16;
        assert_eq!(
            def.parse(&[w0, w1]).unwrap(),
            SensorValue::Float(12345678.9)
        );

        // F32 Scaling
        def.data_type = DataType::F32;
        let float_val = 123.456f32;
        let u_val = float_val.to_bits();
        let fw0 = (u_val >> 16) as u16;
        let fw1 = u_val as u16;
        // 123.456 * 0.1 = 12.3456
        match def.parse(&[fw0, fw1]).unwrap() {
            SensorValue::Float(f) => assert!((f - 12.3456).abs() < 0.001),
            _ => panic!("Wrong type"),
        }

        // U64 Scaling
        def.data_type = DataType::U64;
        def.address = vec![100, 101, 102, 103];
        let val64 = 123456789012345u64;
        let uw0 = (val64 >> 48) as u16;
        let uw1 = (val64 >> 32) as u16;
        let uw2 = (val64 >> 16) as u16;
        let uw3 = val64 as u16;
        assert_eq!(
            def.parse(&[uw0, uw1, uw2, uw3]).unwrap(),
            SensorValue::Float(12345678901234.5)
        );

        // I64 Scaling
        def.data_type = DataType::I64;
        let val64_signed = -123456789012345i64;
        let s_val64 = val64_signed as u64;
        let sw0 = (s_val64 >> 48) as u16;
        let sw1 = (s_val64 >> 32) as u16;
        let sw2 = (s_val64 >> 16) as u16;
        let sw3 = s_val64 as u16;
        assert_eq!(
            def.parse(&[sw0, sw1, sw2, sw3]).unwrap(),
            SensorValue::Float(-12345678901234.5)
        );
    }

    #[test]
    fn test_encode_boolean_no_mask() {
        let def = SensorDefinition {
            name: "test_bool".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };

        assert_eq!(def.encode(SensorValue::Boolean(true)).unwrap(), vec![1]);
        assert_eq!(def.encode(SensorValue::Boolean(false)).unwrap(), vec![0]);
    }

    #[test]
    fn test_parse_mapping() {
        let mut mapping = std::collections::HashMap::new();
        mapping.insert(0, "OFF".into());
        mapping.insert(1, "ON".into());

        let def = SensorDefinition {
            name: "test_mapping".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: None,
            mapping: Some(mapping),
            offset: 0.0,
        };

        assert_eq!(def.parse(&[0]).unwrap(), SensorValue::Text("OFF".into()));
        assert_eq!(def.parse(&[1]).unwrap(), SensorValue::Text("ON".into()));
        assert_eq!(
            def.parse(&[2]).unwrap(),
            SensorValue::Text("Unknown (2)".into())
        );
    }

    #[test]
    fn test_parse_mapping_with_bitmask() {
        let mut mapping = std::collections::HashMap::new();
        mapping.insert(0, "Normal".into());
        mapping.insert(2, "Warning".into());

        let def = SensorDefinition {
            name: "test_bitmask_mapping".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "".into(),
            bitmask: Some(2), // 1 << 1
            mapping: Some(mapping),
            offset: 0.0,
        };

        // Binary 01 (1) -> masked with 10 (2) -> 00 (0) -> "Normal"
        assert_eq!(def.parse(&[1]).unwrap(), SensorValue::Text("Normal".into()));
        // Binary 11 (3) -> masked with 10 (2) -> 10 (2) -> "Warning"
        assert_eq!(
            def.parse(&[3]).unwrap(),
            SensorValue::Text("Warning".into())
        );
        // Binary 00 (0) -> masked with 10 (2) -> 00 (0) -> "Normal"
        assert_eq!(def.parse(&[0]).unwrap(), SensorValue::Text("Normal".into()));
    }
}

#[cfg(test)]
mod offset_tests {
    use super::*;

    /// The parser formula: value = (raw + offset) * scale.
    /// A sensor with an offset applies the offset and the scale.
    #[test]
    fn test_parse_with_offset() {
        let def = SensorDefinition {
            name: "test_offset".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            offset: -1000.0,
            unit: "°C".into(),
            bitmask: None,
            mapping: None,
        };
        // 800 -> (800 - 1000) * 0.1 = -20.0
        // 1000 -> (1000 - 1000) * 0.1 = 0.0
        // 1200 -> (1200 - 1000) * 0.1 = 20.0
        let low = def.parse(&[800]).expect("the parse must succeed");
        let zero = def.parse(&[1000]).expect("the parse must succeed");
        let high = def.parse(&[1200]).expect("the parse must succeed");
        match (low, zero, high) {
            (SensorValue::Float(low), SensorValue::Float(zero), SensorValue::Float(high)) => {
                assert!((low - (-20.0)).abs() < 0.001, "low value: {low}");
                assert!((zero - 0.0).abs() < 0.001, "zero value: {zero}");
                assert!((high - 20.0).abs() < 0.001, "high value: {high}");
            }
            other => panic!("the parser must give Float values: {other:?}"),
        }
    }

    /// A sensor without an offset keeps the old formula:
    /// value = raw * scale. The offset defaults to 0.
    #[test]
    fn test_parse_without_offset() {
        let def = SensorDefinition {
            name: "test_no_offset".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            offset: 0.0,
            unit: "V".into(),
            bitmask: None,
            mapping: None,
        };
        // 1234 -> 1234 * 0.1 = 123.4 (the same result as before the offset)
        assert_eq!(def.parse(&[1234]).unwrap(), SensorValue::Float(123.4));
    }

    /// The encoder reverses the parse formula:
    /// raw = value / scale - offset.
    #[test]
    fn test_encode_with_offset() {
        let def = SensorDefinition {
            name: "test_offset_encode".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            offset: -1000.0,
            unit: "°C".into(),
            bitmask: None,
            mapping: None,
        };
        // 0.0 -> 0.0 / 0.1 + 1000 = 1000
        assert_eq!(def.encode(SensorValue::Float(0.0)).unwrap(), vec![1000]);
        // 20.0 -> 20.0 / 0.1 + 1000 = 1200
        assert_eq!(def.encode(SensorValue::Float(20.0)).unwrap(), vec![1200]);
    }
}

#[cfg(test)]
mod encode_hardening_tests {
    use super::*;

    fn def(data_type: DataType, scale: f64, offset: f64) -> SensorDefinition {
        SensorDefinition {
            name: "test".into(),
            address: vec![100, 101],
            data_type,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset,
        }
    }

    /// Encode rounds instead of truncating:
    /// 0.3 / 0.1 = 3, not 2 (float truncation bug).
    #[test]
    fn test_encode_rounds_instead_of_truncates() {
        let d = SensorDefinition {
            name: "round".into(),
            address: vec![100],
            data_type: DataType::U16,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 0.1,
            unit: "".into(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        assert_eq!(d.encode(SensorValue::Float(0.3)).unwrap(), vec![3]);
    }

    /// A negative encode result on an unsigned type is an
    /// error, not a silent 0.
    #[test]
    fn test_encode_negative_unsigned_errors() {
        let d = def(DataType::U16, 1.0, 0.0);
        let result = d.encode(SensorValue::Float(-1.0));
        assert!(matches!(result, Err(Error::EncodingError { .. })));
    }

    /// A NaN encode result is an error.
    #[test]
    fn test_encode_nan_errors() {
        let d = def(DataType::U16, 1.0, 0.0);
        let result = d.encode(SensorValue::Float(f64::NAN));
        assert!(matches!(result, Err(Error::EncodingError { .. })));
    }

    /// A negative encode result on a signed type stays
    /// valid (two's complement).
    #[test]
    fn test_encode_negative_signed_ok() {
        let d = def(DataType::I16, 1.0, 0.0);
        assert_eq!(
            d.encode(SensorValue::Float(-5.0)).unwrap(),
            vec![(-5i16) as u16]
        );
    }

    /// F32 encode applies the inverse of the parse formula
    /// (raw = value / scale - offset) before the bit conversion.
    #[test]
    fn test_f32_encode_parse_round_trip_with_scale_offset() {
        let d = def(DataType::F32, 2.0, 1.0);
        let value = SensorValue::Float(5.0);
        let encoded = d.encode(value.clone()).unwrap();
        let parsed = d.parse(&encoded).unwrap();
        match parsed {
            SensorValue::Float(f) => assert!((f - 5.0).abs() < 1e-6),
            other => panic!("Expected Float, got {:?}", other),
        }
    }

    /// A bitmask wider than 16 bits is an error, not a
    /// truncated write.
    #[test]
    fn test_encode_bitmask_too_wide_errors() {
        let mut d = def(DataType::U16, 1.0, 0.0);
        d.bitmask = Some(0x1_0000);
        let result = d.encode(SensorValue::Boolean(true));
        assert!(matches!(result, Err(Error::BitmaskTooWide { .. })));
    }

    /// Offset is part of the inverse: raw = value/scale - offset.
    #[test]
    fn test_encode_applies_offset_inverse() {
        let d = def(DataType::U16, 1.0, 10.0);
        // value 25 -> raw = 25/1 - 10 = 15
        assert_eq!(d.encode(SensorValue::Float(25.0)).unwrap(), vec![15]);
    }

    /// A value above the range of U16 is an error, not a
    /// truncated write. The value, the data type, and the range are
    /// in the error message.
    #[test]
    fn test_encode_too_large_u16_errors() {
        let d = def(DataType::U16, 1.0, 0.0);
        let result = d.encode(SensorValue::Unsigned(70000));
        assert!(matches!(result, Err(Error::EncodingError { .. })));
        if let Err(Error::EncodingError { message, .. }) = result {
            assert!(message.contains("70000"));
            assert!(message.contains("65535"));
        }
    }

    /// A float value that rounds above the range of U16 is an
    /// error too.
    #[test]
    fn test_encode_float_rounds_over_u16_max_errors() {
        let d = def(DataType::U16, 1.0, 0.0);
        // 65535.6 rounds to 65536, which does not fit in U16.
        let result = d.encode(SensorValue::Float(65535.6));
        assert!(matches!(result, Err(Error::EncodingError { .. })));
    }

    /// The top value of the type range stays valid.
    #[test]
    fn test_encode_u16_max_ok() {
        let d = def(DataType::U16, 1.0, 0.0);
        assert_eq!(d.encode(SensorValue::Unsigned(65535)).unwrap(), vec![65535]);
    }

    /// The bounds of I16 stay valid; one step outside is an
    /// error.
    #[test]
    fn test_encode_i16_bounds() {
        let d = def(DataType::I16, 1.0, 0.0);
        assert!(d.encode(SensorValue::Integer(32767)).is_ok());
        assert!(d.encode(SensorValue::Integer(-32768)).is_ok());
        assert!(matches!(
            d.encode(SensorValue::Integer(32768)),
            Err(Error::EncodingError { .. })
        ));
        assert!(matches!(
            d.encode(SensorValue::Integer(-32769)),
            Err(Error::EncodingError { .. })
        ));
    }

    /// A value above the range of U32 is an error, on the
    /// integer path and on the float path.
    #[test]
    fn test_encode_too_large_u32_errors() {
        let d = def(DataType::U32, 1.0, 0.0);
        assert!(matches!(
            d.encode(SensorValue::Unsigned(4294967296 + 5)),
            Err(Error::EncodingError { .. })
        ));
        assert!(matches!(
            d.encode(SensorValue::Float(5e9)),
            Err(Error::EncodingError { .. })
        ));
    }

    /// The bounds of I32 stay valid; one step outside is an
    /// error.
    #[test]
    fn test_encode_i32_bounds() {
        let d = def(DataType::I32, 1.0, 0.0);
        assert!(d.encode(SensorValue::Integer(2147483647)).is_ok());
        assert!(d.encode(SensorValue::Integer(-2147483648)).is_ok());
        assert!(matches!(
            d.encode(SensorValue::Integer(2147483648)),
            Err(Error::EncodingError { .. })
        ));
        assert!(matches!(
            d.encode(SensorValue::Integer(-2147483649)),
            Err(Error::EncodingError { .. })
        ));
    }

    /// A value above the range of U48 is an error; the top
    /// value stays valid.
    #[test]
    fn test_encode_u48_bounds() {
        let mut d = def(DataType::U48, 1.0, 0.0);
        d.address = vec![100, 101, 102];
        assert!(matches!(
            d.encode(SensorValue::Unsigned(1u64 << 48)),
            Err(Error::EncodingError { .. })
        ));
        assert!(d.encode(SensorValue::Unsigned((1u64 << 48) - 1)).is_ok());
    }

    /// The bounds of I64 stay valid; a float value above the
    /// range is an error.
    #[test]
    fn test_encode_i64_bounds() {
        let mut d = def(DataType::I64, 1.0, 0.0);
        d.address = vec![100, 101, 102, 103];
        assert!(d.encode(SensorValue::Integer(i64::MAX)).is_ok());
        assert!(d.encode(SensorValue::Integer(i64::MIN)).is_ok());
        // 1e19 is above i64::MAX (9.22e18).
        assert!(matches!(
            d.encode(SensorValue::Float(1e19)),
            Err(Error::EncodingError { .. })
        ));
    }

    /// u64::MAX is the top value of U64 and stays valid.
    #[test]
    fn test_encode_u64_max_ok() {
        let mut d = def(DataType::U64, 1.0, 0.0);
        d.address = vec![100, 101, 102, 103];
        let encoded = d.encode(SensorValue::Unsigned(u64::MAX)).unwrap();
        assert_eq!(encoded, vec![0xFFFF; 4]);
    }
}

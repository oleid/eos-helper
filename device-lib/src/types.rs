use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default, Hash)]
pub enum ModbusObjectType {
    #[default]
    HoldingRegister,
    InputRegister,
    Coil,
    DiscreteInput,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Endianness {
    /// (A, B, C, D) - Standard Big Endian: Word order [0, 1], Byte order [High, Low]
    Big,
    /// (C, D, A, B) - Word Swapped Big Endian: Word order [1, 0], Byte order [High, Low]
    Little,
    /// (B, A, D, C) - Byte Swapped Big Endian: Word order [0, 1], Byte order [Low, High]
    MidBig,
    /// (D, C, B, A) - Full Little Endian: Word order [1, 0], Byte order [Low, High]
    MidLittle,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DataType {
    U16,
    I16,
    U32,
    I32,
    F32,
    U48,
    U64,
    I64,
    Raw,
}

impl std::str::FromStr for DataType {
    type Err = ();

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "U16" => Ok(DataType::U16),
            "I16" => Ok(DataType::I16),
            "U32" => Ok(DataType::U32),
            "I32" => Ok(DataType::I32),
            "F32" => Ok(DataType::F32),
            "U48" => Ok(DataType::U48),
            "U64" => Ok(DataType::U64),
            "I64" => Ok(DataType::I64),
            "Raw" => Ok(DataType::Raw),
            _ => Err(()),
        }
    }
}

/// Represents a value read from a sensor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum SensorValue {
    Float(f64),
    Integer(i64),
    Unsigned(u64),
    Boolean(bool),
    Text(String),
    Array(Vec<u16>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Addresses {
    Single(i32),
    Multiple(Vec<i32>),
}

impl Default for Addresses {
    fn default() -> Self {
        Addresses::Single(0)
    }
}

impl From<u16> for Addresses {
    fn from(u: u16) -> Self {
        Addresses::Single(u as i32)
    }
}

impl From<i32> for Addresses {
    fn from(i: i32) -> Self {
        Addresses::Single(i)
    }
}

impl From<Vec<u16>> for Addresses {
    fn from(v: Vec<u16>) -> Self {
        Addresses::Multiple(v.into_iter().map(|u| u as i32).collect())
    }
}

impl From<Vec<i32>> for Addresses {
    fn from(v: Vec<i32>) -> Self {
        Addresses::Multiple(v)
    }
}

pub(crate) fn swap_bytes(w: u16) -> u16 {
    w.rotate_left(8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_addresses_conversions() {
        let a1: Addresses = 100i32.into();
        assert!(matches!(a1, Addresses::Single(100)));

        let a2: Addresses = vec![1u16, 2u16].into();
        if let Addresses::Multiple(v) = a2 {
            assert_eq!(v, vec![1, 2]);
        } else {
            panic!("Expected Multiple");
        }
    }

    #[test]
    fn test_swap_bytes() {
        assert_eq!(swap_bytes(0x1234), 0x3412);
        assert_eq!(swap_bytes(0xABCD), 0xCDAB);
    }
}

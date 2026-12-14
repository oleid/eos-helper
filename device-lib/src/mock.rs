use crate::error::Error;
use crate::interface::RegisterInterface;
use async_trait::async_trait;
use std::collections::HashMap;
use std::sync::Arc;
use tokio::sync::Mutex;

/// A Mock interface for testing purposes.
///
/// Input registers and discrete inputs are separate memory spaces,
/// like on a real device: a write to holding registers or coils does
/// not change them.
///
/// Known simplification: an address that no test has written reads
/// as 0 (or false). Real devices often answer such an address with a
/// Modbus exception (IllegalAddress). The tests that rely on the 0
/// default keep their value; a test that needs exception behaviour
/// must use its own mock.
#[derive(Clone)]
pub struct MockRegisterInterface {
    pub registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub input_registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub coils: Arc<Mutex<HashMap<u16, bool>>>,
    pub discrete_inputs: Arc<Mutex<HashMap<u16, bool>>>,
}

impl MockRegisterInterface {
    pub fn new() -> Self {
        Self {
            registers: Arc::new(Mutex::new(HashMap::new())),
            input_registers: Arc::new(Mutex::new(HashMap::new())),
            coils: Arc::new(Mutex::new(HashMap::new())),
            discrete_inputs: Arc::new(Mutex::new(HashMap::new())),
        }
    }
}

impl Default for MockRegisterInterface {
    fn default() -> Self {
        Self::new()
    }
}

/// Reads a run of registers from one memory space. checked_add keeps
/// the loop panic-free at the top of the address space; addresses
/// beyond 65535 read as 0.
async fn read_register_space(
    space: &Mutex<HashMap<u16, u16>>,
    address: u16,
    count: u16,
) -> Vec<u16> {
    let regs = space.lock().await;
    let mut result = Vec::new();
    for i in 0..count {
        let addr = match address.checked_add(i) {
            Some(a) => a,
            None => {
                result.push(0);
                continue;
            }
        };
        result.push(*regs.get(&addr).unwrap_or(&0));
    }
    result
}

/// Reads a run of coils or discrete inputs from one memory space.
/// Addresses beyond the address space read as false.
async fn read_bit_space(space: &Mutex<HashMap<u16, bool>>, address: u16, count: u16) -> Vec<bool> {
    let bits = space.lock().await;
    let mut result = Vec::new();
    for i in 0..count {
        let addr = match address.checked_add(i) {
            Some(a) => a,
            None => {
                result.push(false);
                continue;
            }
        };
        result.push(*bits.get(&addr).unwrap_or(&false));
    }
    result
}

#[async_trait]
impl RegisterInterface for MockRegisterInterface {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        Ok(read_register_space(&self.registers, address, count).await)
    }

    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        Ok(read_register_space(&self.input_registers, address, count).await)
    }

    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        Ok(read_bit_space(&self.coils, address, count).await)
    }

    async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        Ok(read_bit_space(&self.discrete_inputs, address, count).await)
    }

    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        regs.insert(address, value);
        Ok(())
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        // checked_add keeps the loop panic-free at the top of the
        // address space; values beyond 65535 are dropped.
        for (i, &val) in values.iter().enumerate() {
            if let Some(addr) = address.checked_add(i as u16) {
                regs.insert(addr, val);
            }
        }
        Ok(())
    }

    async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
        let mut coils = self.coils.lock().await;
        coils.insert(address, value);
        Ok(())
    }
}

#[cfg(test)]
pub struct FaultyMock {
    pub fail_count: Arc<Mutex<usize>>,
}

#[cfg(test)]
#[async_trait]
impl RegisterInterface for FaultyMock {
    async fn read_registers(&self, _address: u16, _count: u16) -> Result<Vec<u16>, Error> {
        let mut count = self.fail_count.lock().await;
        if *count > 0 {
            *count -= 1;
            return Err(Error::Io(std::io::Error::other("Connection lost")));
        }
        Ok(vec![0; _count as usize])
    }
    async fn write_register(&self, _address: u16, _value: u16) -> Result<(), Error> {
        Ok(())
    }
    async fn write_registers(&self, _address: u16, _values: &[u16]) -> Result<(), Error> {
        Ok(())
    }
    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        self.read_registers(address, count).await
    }
    async fn read_coils(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn read_discrete_inputs(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn write_coil(&self, _address: u16, _value: bool) -> Result<(), Error> {
        Ok(())
    }
}

/// The next address in a test mock. An address overflow is a test
/// setup mistake, so it stops the test with a clear message instead
/// of wrapping silently.
#[cfg(test)]
fn mock_addr(base: u16, offset: u16) -> u16 {
    base.checked_add(offset).unwrap_or_else(|| {
        panic!("the test mock address {base} + {offset} is beyond the address space")
    })
}

#[cfg(test)]
pub struct StaleMock {
    pub registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub stale_counts: Arc<Mutex<HashMap<u16, (u16, usize)>>>, // addr -> (stale_val, remaining_reads)
}

#[cfg(test)]
#[async_trait]
impl RegisterInterface for StaleMock {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let regs = self.registers.lock().await;
        let mut stales = self.stale_counts.lock().await;
        let mut result = Vec::new();
        for addr in address..mock_addr(address, count) {
            if let Some((stale_val, count)) = stales.get_mut(&addr) {
                if *count > 0 {
                    result.push(*stale_val);
                    *count -= 1;
                    continue;
                }
            }
            result.push(*regs.get(&addr).unwrap_or(&0));
        }
        Ok(result)
    }

    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        regs.insert(address, value);
        Ok(())
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        for (i, val) in values.iter().enumerate() {
            regs.insert(mock_addr(address, i as u16), *val);
        }
        Ok(())
    }

    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        self.read_registers(address, count).await
    }
    async fn read_coils(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn read_discrete_inputs(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn write_coil(&self, _address: u16, _value: bool) -> Result<(), Error> {
        Ok(())
    }
}

#[cfg(test)]
#[derive(Default)]
pub struct InspectableMock {
    pub registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub read_calls: Arc<Mutex<Vec<(u16, u16)>>>,
    pub write_calls: Arc<Mutex<Vec<(u16, u16)>>>,
}

#[cfg(test)]
impl InspectableMock {
    pub fn new() -> Self {
        Self {
            registers: Arc::new(Mutex::new(HashMap::new())),
            read_calls: Arc::new(Mutex::new(Vec::new())),
            write_calls: Arc::new(Mutex::new(Vec::new())),
        }
    }
}

#[cfg(test)]
#[async_trait]
impl RegisterInterface for InspectableMock {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        self.read_calls.lock().await.push((address, count));
        let regs = self.registers.lock().await;
        Ok((0..count)
            .map(|i| *regs.get(&mock_addr(address, i)).unwrap_or(&0))
            .collect())
    }
    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        self.write_calls.lock().await.push((address, value));
        self.registers.lock().await.insert(address, value);
        Ok(())
    }
    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        for (i, &v) in values.iter().enumerate() {
            self.write_register(mock_addr(address, i as u16), v).await?;
        }
        Ok(())
    }
    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        self.read_registers(address, count).await
    }
    async fn read_coils(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn read_discrete_inputs(&self, _address: u16, _count: u16) -> Result<Vec<bool>, Error> {
        Ok(vec![false; _count as usize])
    }
    async fn write_coil(&self, _address: u16, _value: bool) -> Result<(), Error> {
        Ok(())
    }
}

#[cfg(test)]
pub struct MockAllTypes {
    pub registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub input_registers: Arc<Mutex<HashMap<u16, u16>>>,
    pub coils: Arc<Mutex<HashMap<u16, bool>>>,
    pub discrete_inputs: Arc<Mutex<HashMap<u16, bool>>>,
}

#[cfg(test)]
#[async_trait]
impl RegisterInterface for MockAllTypes {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let regs = self.registers.lock().await;
        Ok((0..count)
            .map(|i| *regs.get(&mock_addr(address, i)).unwrap_or(&0))
            .collect())
    }
    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let regs = self.input_registers.lock().await;
        Ok((0..count)
            .map(|i| *regs.get(&mock_addr(address, i)).unwrap_or(&0))
            .collect())
    }
    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let cs = self.coils.lock().await;
        Ok((0..count)
            .map(|i| *cs.get(&mock_addr(address, i)).unwrap_or(&false))
            .collect())
    }
    async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let di = self.discrete_inputs.lock().await;
        Ok((0..count)
            .map(|i| *di.get(&mock_addr(address, i)).unwrap_or(&false))
            .collect())
    }
    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        self.registers.lock().await.insert(address, value);
        Ok(())
    }
    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut regs = self.registers.lock().await;
        for (i, &v) in values.iter().enumerate() {
            regs.insert(mock_addr(address, i as u16), v);
        }
        Ok(())
    }
    async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
        self.coils.lock().await.insert(address, value);
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn test_mock_register_interface() {
        let mock = MockRegisterInterface::default();

        // Write registers
        mock.write_registers(100, &[1, 2, 3]).await.unwrap();
        let regs = mock.read_registers(100, 3).await.unwrap();
        assert_eq!(regs, vec![1, 2, 3]);

        // Input registers are a separate memory space, like on a
        // real device: a write to holding registers does not change
        // them.
        let inputs = mock.read_input_registers(100, 3).await.unwrap();
        assert_eq!(inputs, vec![0, 0, 0]);

        // Coils
        mock.write_coil(200, true).await.unwrap();
        let coils = mock.read_coils(200, 1).await.unwrap();
        assert_eq!(coils, vec![true]);

        // Discrete inputs are a separate memory space, like on a
        // real device: a write to coils does not change them.
        let d_inputs = mock.read_discrete_inputs(200, 1).await.unwrap();
        assert_eq!(d_inputs, vec![false]);
    }
}

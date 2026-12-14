use crate::error::Error;
use async_trait::async_trait;

/// Core abstraction for register-level access.
#[async_trait]
pub trait RegisterInterface: Send + Sync {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error>;
    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error>;
    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error>;
    async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error>;

    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error>;
    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error>;
    async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error>;
}

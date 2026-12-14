use crate::error::{map_exception_err, map_modbus_err, Error};
use crate::interface::RegisterInterface;
use async_trait::async_trait;
use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::Mutex;
use tokio_modbus::prelude::*;

/// The request timeout of one Modbus operation.
const REQUEST_TIMEOUT: Duration = Duration::from_secs(5);

/// The lock wait budget: three times the request timeout. A waiting
/// caller must outlast the full operation of the lock holder: one
/// request timeout plus the resync (close and reopen of the port)
/// plus a margin. If the lock timeout equals the request timeout, a
/// waiter can time out while the holder is still working.
const LOCK_TIMEOUT: Duration = Duration::from_secs(15);

/// The serial connection of the RTU adapter: everything that is
/// needed to open the port again after a request timeout.
#[derive(Debug, Clone)]
struct RtuConnection {
    path: String,
    baud_rate: u32,
    slave: u8,
}

/// Internal state combining the Modbus context with timing information
/// to enforce inter-message delays on the RTU bus.
struct RtuContext {
    /// The Modbus context; `None` only while the port is closed,
    /// because an earlier resync could not reopen it. The next
    /// operation tries to reopen the port.
    modbus: Option<tokio_modbus::client::Context>,
    connection: RtuConnection,
    last_op: Instant,
}

/// One Modbus operation as a boxed future; the operation borrows the
/// operation context.
type Operation<'a, T> = Pin<Box<dyn Future<Output = Result<T, Error>> + Send + 'a>>;

/// Run one Modbus operation under the request timeout.
///
/// The operation owns the context: the caller gives the context in,
/// and the result carries it back. On success the result holds the
/// same context; on timeout the resync closes the old context FIRST
/// (`drop(ctx)`) and opens the fresh context after (`recreate`).
///
/// The close-before-open order is required by the tty mechanics: the
/// input buffer belongs to the tty and is shared over all open file
/// descriptors of the port; the buffer dies only at the LAST close,
/// and `open` does not flush it. With the old descriptor still open,
/// the tty survives and the stale bytes of the late response would
/// survive too — the resync would do nothing. Only when the old
/// context is closed before the new one opens does the fresh open
/// start with an empty input buffer.
///
/// tokio-serial offers no public call that flushes the input buffer,
/// so close-then-open is the mechanical resync. Stated reason
/// (ADR 0006, behaviour change in the vendored crate): one serial
/// glitch must not escalate into a loop of read errors — the late
/// bytes of a timed-out frame would otherwise be parsed as the answer
/// of the next frame.
///
/// The result tuple carries `(context, outcome)`. The context is
/// `None` only if the resync could not reopen the port; the outcome
/// then carries the reopen error.
async fn run_operation<CTX, T>(
    mut ctx: CTX,
    timeout: Duration,
    recreate: impl FnOnce() -> Result<CTX, Error>,
    timeout_message: impl FnOnce() -> String,
    operation: impl for<'a> FnOnce(&'a mut CTX) -> Operation<'a, T>,
) -> (Option<CTX>, Result<T, Error>) {
    let outcome = tokio::time::timeout(timeout, operation(&mut ctx)).await;
    match outcome {
        Ok(result) => (Some(ctx), result),
        Err(_elapsed) => {
            // Step 1 of the resync: close the old context BEFORE the
            // reopen. The drop closes the serial descriptor; when it
            // is the last one, the tty is torn down and the input
            // buffer with it (see the comment above).
            drop(ctx);
            // Step 2: open the fresh context on the empty port.
            match recreate() {
                Ok(fresh) => (Some(fresh), Err(Error::Modbus(timeout_message()))),
                Err(error) => (
                    None,
                    // Both facts stay in the error: the timeout
                    // cause and the reopen failure. A lone reopen
                    // error would hide why the resync ran at all.
                    Err(Error::Modbus(format!(
                        "{}; the resync could not open the port: {error}",
                        timeout_message()
                    ))),
                ),
            }
        }
    }
}

pub struct ModbusRtuAdapter {
    inner: Arc<Mutex<RtuContext>>,
    inter_message_delay: Duration,
}

impl ModbusRtuAdapter {
    pub async fn new(path: &str, baud_rate: u32, slave: u8) -> Result<Self, Error> {
        let connection = RtuConnection {
            path: path.to_string(),
            baud_rate,
            slave,
        };
        let modbus = Self::open_context(&connection)?;
        let inner = RtuContext {
            modbus: Some(modbus),
            connection,
            last_op: Instant::now(),
        };
        Ok(Self {
            inner: Arc::new(Mutex::new(inner)),
            inter_message_delay: Duration::from_millis(100),
        })
    }

    /// Open the serial port and build the Modbus context; the same
    /// path runs at startup and at the resync after a timeout.
    fn open_context(connection: &RtuConnection) -> Result<tokio_modbus::client::Context, Error> {
        let builder = tokio_serial::new(&connection.path, connection.baud_rate)
            .parity(tokio_serial::Parity::None)
            .stop_bits(tokio_serial::StopBits::One)
            .data_bits(tokio_serial::DataBits::Eight);
        let port = tokio_serial::SerialStream::open(&builder)?;
        Ok(tokio_modbus::client::rtu::attach_slave(
            port,
            Slave(connection.slave),
        ))
    }

    /// Take the Modbus context out of the state. A missing context
    /// (an earlier resync could not reopen the port) reopens the
    /// port now.
    fn take_modbus_context(inner: &mut RtuContext) -> Result<tokio_modbus::client::Context, Error> {
        match inner.modbus.take() {
            Some(ctx) => Ok(ctx),
            None => Self::open_context(&inner.connection),
        }
    }

    /// Configure the inter-message delay for RTU communication.
    /// Default is 100 ms. Many RS-485 devices need 50-200 ms between frames.
    pub fn with_inter_message_delay(mut self, delay: Duration) -> Self {
        self.inter_message_delay = delay;
        self
    }

    /// Acquires the lock and enforces the inter-message delay.
    async fn acquire(&self) -> Result<tokio::sync::MutexGuard<'_, RtuContext>, Error> {
        let guard = tokio::time::timeout(LOCK_TIMEOUT, self.inner.lock())
            .await
            .map_err(|_| Error::Modbus("Timeout waiting for RTU lock".to_string()))?;

        let elapsed = guard.last_op.elapsed();
        if elapsed < self.inter_message_delay {
            tokio::time::sleep(self.inter_message_delay - elapsed).await;
        }

        Ok(guard)
    }
}

#[async_trait]
impl RegisterInterface for ModbusRtuAdapter {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout reading holding registers at address {address}, count {count}"),
            |ctx| {
                Box::pin(async move {
                    ctx.read_holding_registers(address, count)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout reading input registers at address {address}, count {count}"),
            |ctx| {
                Box::pin(async move {
                    ctx.read_input_registers(address, count)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout reading coils at address {address}, count {count}"),
            |ctx| {
                Box::pin(async move {
                    ctx.read_coils(address, count)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout reading discrete inputs at address {address}, count {count}"),
            |ctx| {
                Box::pin(async move {
                    ctx.read_discrete_inputs(address, count)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    /// Writes a single register using FC 0x10 (Write Multiple Registers).
    /// Some inverters (e.g. Sunsynk) do not support FC 0x06 (Write Single Register).
    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout writing register at address {address} (value={value})"),
            |ctx| {
                Box::pin(async move {
                    ctx.write_multiple_registers(address, &[value])
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;
        let values = values.to_vec();

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || {
                format!(
                    "Timeout writing {} registers starting at address {address}",
                    values.len()
                )
            },
            |ctx| {
                let values = values.clone();
                Box::pin(async move {
                    ctx.write_multiple_registers(address, &values)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }

    async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner)?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            move || Self::open_context(&connection),
            || format!("Timeout writing coil at address {address} (value={value})"),
            |ctx| {
                Box::pin(async move {
                    ctx.write_single_coil(address, value)
                        .await
                        .map_err(map_modbus_err)
                        .and_then(|result| result.map_err(map_exception_err))
                })
            },
        )
        .await;

        inner.modbus = context;
        inner.last_op = Instant::now();

        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::Mutex;

    /// The shared state of the fake operation context: it can hang
    /// (the request timeout fires), it counts the context generations
    /// and the reads, and it keeps the event log of all context
    /// events ("open-N" and "close-N") in the order they happen.
    #[derive(Default)]
    struct FakeState {
        hang: AtomicBool,
        generation: AtomicUsize,
        reads: AtomicUsize,
        events: Mutex<Vec<String>>,
    }

    impl FakeState {
        fn events(&self) -> Vec<String> {
            self.events.lock().unwrap().clone()
        }
    }

    /// A fake operation context: `run_operation` is generic over the
    /// context type, so the timeout and the resync run here without
    /// hardware. The Drop implementation models the close of the
    /// context: it writes a "close-N" event into the shared log. The
    /// real context closes the serial file descriptor at its drop,
    /// and the drop event is the marker the order test reads.
    struct FakeBus {
        state: Arc<FakeState>,
        generation: usize,
    }

    impl FakeBus {
        fn new(state: &Arc<FakeState>) -> Self {
            let bus = Self {
                state: state.clone(),
                generation: 0,
            };
            state.events.lock().unwrap().push("open-0".to_string());
            bus
        }
    }

    impl Drop for FakeBus {
        fn drop(&mut self) {
            self.state
                .events
                .lock()
                .unwrap()
                .push(format!("close-{}", self.generation));
        }
    }

    /// One fake read: it hangs while the state says so, and it
    /// returns the fixed value otherwise.
    async fn fake_read(bus: &mut FakeBus, value: u16) -> Result<Vec<u16>, Error> {
        bus.state.reads.fetch_add(1, Ordering::SeqCst);
        if bus.state.hang.load(Ordering::SeqCst) {
            std::future::pending::<()>().await;
        }
        Ok(vec![value])
    }

    #[tokio::test]
    async fn a_timeout_resyncs_the_context_and_the_next_read_works() {
        let state = Arc::new(FakeState::default());
        state.hang.store(true, Ordering::SeqCst);
        let bus = FakeBus::new(&state);

        // The recreate closure marks a fresh context: the generation
        // counts up, and the "open-N" event enters the log.
        let recreate = || {
            let generation = state.generation.fetch_add(1, Ordering::SeqCst) + 1;
            state
                .events
                .lock()
                .unwrap()
                .push(format!("open-{generation}"));
            Ok(FakeBus {
                state: state.clone(),
                generation,
            })
        };

        let (context, first) = run_operation(
            bus,
            Duration::from_millis(10),
            recreate,
            || "timeout at address 0".to_string(),
            |ctx| Box::pin(fake_read(ctx, 7)),
        )
        .await;

        // The timed-out read reports the timeout ...
        match first {
            Err(Error::Modbus(message)) => {
                assert_eq!(message, "timeout at address 0")
            }
            other => panic!("the timeout error is expected, got {other:?}"),
        }
        // ... and the resync replaced the context.
        let bus = context.expect("the resync returns the fresh context");
        assert_eq!(bus.generation, 1, "the timeout resyncs the context");

        // Close the old context before opening the new one. Otherwise,
        // the serial port can keep stale response bytes.
        assert_eq!(
            state.events(),
            vec![
                "open-0".to_string(),
                "close-0".to_string(),
                "open-1".to_string()
            ],
            "the resync must close the old context before it opens the new one"
        );

        // The device answers again: the next read on the fresh
        // context returns the correct value.
        state.hang.store(false, Ordering::SeqCst);
        let (context, second) = run_operation(
            bus,
            Duration::from_millis(10),
            || unreachable!("a healthy bus must not resync"),
            || unreachable!("the timeout message must not be built"),
            |ctx| Box::pin(fake_read(ctx, 42)),
        )
        .await;
        assert_eq!(
            second.expect("the healthy read must work"),
            vec![42],
            "the next read returns the correct value after the resync"
        );
        let bus = context.expect("the healthy read returns the context");
        assert_eq!(bus.generation, 1, "a successful read does not resync");
        assert_eq!(state.reads.load(Ordering::SeqCst), 2);
        // A healthy read adds no context event: the log still holds
        // only the three events of the resync.
        assert_eq!(
            state.events().len(),
            3,
            "a successful read does not close or open a context"
        );
    }

    #[tokio::test]
    async fn a_failed_resync_open_reports_both_the_timeout_and_the_open_error() {
        let state = Arc::new(FakeState::default());
        state.hang.store(true, Ordering::SeqCst);
        let bus = FakeBus::new(&state);

        // The resync open fails: the error must carry both facts,
        // the timeout cause and the reopen failure, so the log shows
        // why the resync ran and why it did not help.
        let (context, result) = run_operation(
            bus,
            Duration::from_millis(10),
            || Err(Error::Modbus("the port does not open".to_string())),
            || "timeout at address 0".to_string(),
            |ctx| Box::pin(fake_read(ctx, 7)),
        )
        .await;

        assert!(
            context.is_none(),
            "a failed resync holds no context for the next operation"
        );
        match result {
            Err(Error::Modbus(message)) => {
                assert!(
                    message.contains("timeout at address 0"),
                    "the error carries the timeout cause: {message}"
                );
                assert!(
                    message.contains("the port does not open"),
                    "the error carries the reopen failure: {message}"
                );
            }
            other => panic!("the combined error is expected, got {other:?}"),
        }
    }
}

#[cfg(test)]
mod lock_timeout_tests {
    use super::*;

    /// The lock wait budget must be larger than the request
    /// timeout, so a waiting caller does not time out while the
    /// lock holder is still inside a request plus resync.
    #[test]
    fn test_lock_timeout_has_headroom_over_request_timeout() {
        assert!(LOCK_TIMEOUT > REQUEST_TIMEOUT);
    }
}

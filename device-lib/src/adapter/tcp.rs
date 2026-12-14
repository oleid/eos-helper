use crate::error::{map_exception_err, map_modbus_err, Error};
use crate::interface::RegisterInterface;
use async_trait::async_trait;
use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::Mutex;
use tokio_modbus::prelude::*;

/// The request timeout of one Modbus operation.
const REQUEST_TIMEOUT: Duration = Duration::from_secs(5);

/// The lock wait budget: three times the request timeout. A waiting
/// caller must outlast the full operation of the lock holder: one
/// request timeout plus the resync (close and reconnect) plus a
/// margin. If the lock timeout equals the request timeout, a waiter
/// can time out while the holder is still working.
/// Keep in sync with REQUEST_TIMEOUT (a test checks the relation).
const LOCK_TIMEOUT: Duration = Duration::from_secs(15);

/// The TCP connection of the adapter: everything needed to open a
/// fresh connection after a request timeout.
#[derive(Debug, Clone)]
struct TcpConnection {
    addr: std::net::SocketAddr,
}

/// Internal state: the Modbus context plus the connection parameters.
/// The context is `None` only while the connection is closed, because
/// an earlier resync could not reopen it. The next operation tries
/// to reopen the connection.
struct TcpState {
    /// The Modbus context; `None` only while the connection is closed.
    modbus: Option<tokio_modbus::client::Context>,
    connection: TcpConnection,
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
/// Why close-then-reconnect is the robust resync for TCP:
/// tokio-modbus 0.17 clears only the framed read buffer of the
/// client, not the bytes the kernel holds in the socket receive
/// buffer. After a timeout in the middle of a frame, the next
/// frame parse would eat the stale rest bytes of the old frame (a
/// header mismatch or garbage) and keep failing until the connection
/// is gone. Only a fresh TCP connection drops the kernel receive
/// buffer with the old socket, so the fresh connection starts with
/// an empty buffer. tokio-modbus offers no public call that flushes
/// the socket receive buffer or reconnects the client, so
/// close-then-reconnect is the mechanical resync — the same pattern
/// the RTU adapter uses for the tty input buffer. Stated reason
/// (ADR 0006, behaviour change in the vendored crate): one network
/// glitch must not escalate into a loop of read errors.
///
/// The result tuple carries `(context, outcome)`. The context is
/// `None` only if the resync could not reopen the connection; the
/// outcome then carries the reopen error.
async fn run_operation<CTX, T, F>(
    mut ctx: CTX,
    timeout: Duration,
    recreate: impl FnOnce() -> F,
    timeout_message: impl FnOnce() -> String,
    operation: impl for<'a> FnOnce(&'a mut CTX) -> Operation<'a, T>,
) -> (Option<CTX>, Result<T, Error>)
where
    F: Future<Output = Result<CTX, Error>>,
{
    let outcome = tokio::time::timeout(timeout, operation(&mut ctx)).await;
    match outcome {
        Ok(result) => (Some(ctx), result),
        Err(_elapsed) => {
            // Step 1 of the resync: close the old context BEFORE the
            // reconnect. The drop closes the socket; when it is the
            // last reference, the kernel receive buffer with the
            // stale rest bytes dies with it (see the comment above).
            drop(ctx);
            // Step 2: open the fresh connection.
            match recreate().await {
                Ok(fresh) => (Some(fresh), Err(Error::Modbus(timeout_message()))),
                Err(error) => (
                    None,
                    // Both facts stay in the error: the timeout
                    // cause and the reopen failure. A lone reopen
                    // error would hide why the resync ran at all.
                    Err(Error::Modbus(format!(
                        "{}; the resync could not reopen the connection: {error}",
                        timeout_message()
                    ))),
                ),
            }
        }
    }
}

pub struct ModbusTcpAdapter {
    inner: Arc<Mutex<TcpState>>,
}

impl ModbusTcpAdapter {
    pub async fn new(addr: std::net::SocketAddr) -> Result<Self, Error> {
        let connection = TcpConnection { addr };
        let modbus = Self::open_context(&connection).await?;
        Ok(Self {
            inner: Arc::new(Mutex::new(TcpState {
                modbus: Some(modbus),
                connection,
            })),
        })
    }

    /// Open the TCP connection and build the Modbus context; the same
    /// path runs at startup and at the resync after a timeout.
    async fn open_context(
        connection: &TcpConnection,
    ) -> Result<tokio_modbus::client::Context, Error> {
        tokio_modbus::client::tcp::connect(connection.addr)
            .await
            .map_err(|e| Error::Modbus(e.to_string()))
    }

    /// Take the Modbus context out of the state. A missing context
    /// (an earlier resync could not reopen the connection) reopens
    /// the connection now.
    async fn take_modbus_context(
        inner: &mut TcpState,
    ) -> Result<tokio_modbus::client::Context, Error> {
        match inner.modbus.take() {
            Some(ctx) => Ok(ctx),
            None => Self::open_context(&inner.connection).await,
        }
    }

    /// Acquire the adapter lock with the wait budget of LOCK_TIMEOUT.
    async fn acquire(&self) -> Result<tokio::sync::MutexGuard<'_, TcpState>, Error> {
        tokio::time::timeout(LOCK_TIMEOUT, self.inner.lock())
            .await
            .map_err(|_| Error::Modbus("Timeout waiting for TCP lock".to_string()))
    }
}

#[async_trait]
impl RegisterInterface for ModbusTcpAdapter {
    async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    /// Writes a single register using FC 0x10 (Write Multiple Registers).
    /// Some inverters (e.g. Sunsynk) do not support FC 0x06 (Write Single Register).
    async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;
        let values = values.to_vec();

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }

    async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
        let mut inner = self.acquire().await?;
        let connection = inner.connection.clone();
        let ctx = Self::take_modbus_context(&mut inner).await?;

        let (context, result) = run_operation(
            ctx,
            REQUEST_TIMEOUT,
            || Self::open_context(&connection),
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

        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::Mutex;

    /// The shared state of the fake connection: it can hang (the
    /// request timeout fires), it counts the context generations and
    /// the reads, and it keeps the event log of all context events
    /// ("open-N" and "close-N") in the order they happen.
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

    /// A fake TCP connection context: `run_operation` is generic over
    /// the context type, so the timeout and the resync run here
    /// without hardware. The Drop implementation models the close of
    /// the connection: the socket dies at the drop and the kernel
    /// receive buffer dies with it. The drop event is the marker the
    /// order test reads.
    struct FakeTcpBus {
        state: Arc<FakeState>,
        generation: usize,
    }

    impl FakeTcpBus {
        fn new(state: &Arc<FakeState>) -> Self {
            let bus = Self {
                state: state.clone(),
                generation: 0,
            };
            state.events.lock().unwrap().push("open-0".to_string());
            bus
        }
    }

    impl Drop for FakeTcpBus {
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
    async fn fake_read(bus: &mut FakeTcpBus, value: u16) -> Result<Vec<u16>, Error> {
        bus.state.reads.fetch_add(1, Ordering::SeqCst);
        if bus.state.hang.load(Ordering::SeqCst) {
            std::future::pending::<()>().await;
        }
        Ok(vec![value])
    }

    /// A request timeout resyncs the connection, and the next
    /// read works. The resync closes the old connection BEFORE it
    /// opens the new one: the kernel receive buffer of the old socket
    /// holds the stale rest bytes of the timed-out frame, and only
    /// the close of the last socket reference frees them. The order
    /// test reads the event log for this order.
    #[tokio::test]
    async fn a_timeout_resyncs_the_connection_and_the_next_read_works() {
        let state = Arc::new(FakeState::default());
        state.hang.store(true, Ordering::SeqCst);
        let bus = FakeTcpBus::new(&state);

        // The recreate closure marks a fresh connection: the
        // generation counts up, and the "open-N" event enters the log.
        let recreate = || {
            let state = Arc::clone(&state);
            async move {
                let generation = state.generation.fetch_add(1, Ordering::SeqCst) + 1;
                state
                    .events
                    .lock()
                    .unwrap()
                    .push(format!("open-{generation}"));
                Ok(FakeTcpBus {
                    state: Arc::clone(&state),
                    generation,
                })
            }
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
        // the old socket can keep stale response bytes in its buffer.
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
            || async { unreachable!("a healthy connection must not resync") },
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

    /// A resync that cannot reopen the connection reports both
    /// facts in the error: the timeout cause and the reopen failure.
    /// A lone reopen error would hide why the resync ran at all.
    #[tokio::test]
    async fn a_failed_resync_reports_both_the_timeout_and_the_open_error() {
        let state = Arc::new(FakeState::default());
        state.hang.store(true, Ordering::SeqCst);
        let bus = FakeTcpBus::new(&state);

        let (context, result) = run_operation(
            bus,
            Duration::from_millis(10),
            || async { Err(Error::Modbus("the host does not answer".to_string())) },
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
                    message.contains("the host does not answer"),
                    "the error carries the reopen failure: {message}"
                );
            }
            other => panic!("the combined error is expected, got {other:?}"),
        }
    }

    /// The lock wait budget must be larger than the
    /// request timeout, so a waiting caller does not time out while
    /// the lock holder is still inside a request plus resync.
    #[test]
    fn test_lock_timeout_has_headroom_over_request_timeout() {
        assert!(LOCK_TIMEOUT > REQUEST_TIMEOUT);
    }
}

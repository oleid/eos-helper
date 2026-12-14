//! The SocManaged inverter control (design.md section 3.1,
//! ADR 0001, ADR 0004).
//!
//! [`SocManagedInverter`] applies the permission limits to the Deye
//! (Sunsynk) inverter family: it converts watts to amps with a
//! conservative floor, clamps to the configured maximum register
//! current, skips unchanged writes (deadband), and releases the limits
//! to the unrestricted defaults on `hands_off`. It wraps a
//! [`MeterSource`] and delegates `read_snapshot` — one reading path,
//! no duplicated reading logic.
//!
//! Phase 1 writes exactly two registers (design.md section 3.1):
//! `Battery Max Charge current` (108) and `Battery Max Discharge
//! current` (109), as whole amps. The grid-charge enable sensor is
//! NOT written in Phase 1, so it has no config field; the
//! `grid_charge_limit_w` component stays in the deadband state only.

use anyhow::Context;
use device_lib::{ModbusDevice, SensorValue};
use std::collections::HashMap;

use crate::config::InverterConfig;
use crate::control::DeviceControl;
use crate::modbus::MeterSource;
use crate::types::{ControlLimits, MeterSnapshot};

/// A meter source that may cross thread boundaries: the futures of
/// [`DeviceControl`] must be `Send`, and `&self` captures require the
/// holder to be `Sync`.
type SharedMeter = Box<dyn MeterSource + Send + Sync>;

/// The inverter control of the SocManaged family (design.md section
/// 3.1).
///
/// The deadband state and the hands-off state are in-memory: a restart
/// resets them, and the first `apply_limits` after a restart then
/// re-asserts the limits.
pub struct SocManagedInverter {
    /// The reading path: `read_snapshot` delegates to this source, so
    /// one device reading serves the snapshot consumers and the
    /// control side (no duplicated reading logic).
    meter: SharedMeter,
    device: ModbusDevice,
    nominal_voltage_v: f64,
    max_register_current_a: f64,
    read_only: bool,
    charge_sensor: String,
    discharge_sensor: String,
    /// The last written limit triple
    /// `(charge_limit_w, discharge_limit_w, grid_charge_limit_w)`.
    /// `None` means: the next `apply_limits` must write (also after a
    /// `hands_off`).
    last_written: Option<(f64, f64, Option<f64>)>,
    /// The last clamped current pair for which a clamp warning was
    /// emitted, per side (`None` when that side is not clamped). Keeps
    /// the warning to once per changed clamped value.
    last_clamped_warn: (Option<f64>, Option<f64>),
    /// True while the agent is in the hands-off state (the limits were
    /// released). A `hands_off` in this state writes nothing.
    off: bool,
}

impl SocManagedInverter {
    /// A control over `device` with the meter source `meter` and the
    /// settings from `config`.
    ///
    /// Fails when the device definition lacks a control register: the
    /// names come from the config and must exist in the definition
    /// (design.md section 1: inverter specifics live in the device
    /// definition).
    pub fn new(
        device: ModbusDevice,
        meter: SharedMeter,
        config: &InverterConfig,
    ) -> anyhow::Result<Self> {
        for (role, name) in [
            ("charge current", &config.charge_current_sensor),
            ("discharge current", &config.discharge_current_sensor),
        ] {
            anyhow::ensure!(
                device.has_register(name),
                "the device definition lacks the {role} control register '{name}'"
            );
        }
        Ok(Self {
            meter,
            device,
            nominal_voltage_v: config.nominal_voltage_v,
            max_register_current_a: config.max_register_current_a,
            read_only: config.read_only,
            charge_sensor: config.charge_current_sensor.clone(),
            discharge_sensor: config.discharge_current_sensor.clone(),
            last_written: None,
            last_clamped_warn: (None, None),
            off: false,
        })
    }

    /// Emits the clamp warning once per changed clamped value, not on
    /// every tick.
    fn warn_clamp(
        &mut self,
        charge_a: f64,
        charge_clamped: bool,
        discharge_a: f64,
        discharge_clamped: bool,
    ) {
        let clamped = (
            charge_clamped.then_some(charge_a),
            discharge_clamped.then_some(discharge_a),
        );
        if (charge_clamped || discharge_clamped) && clamped != self.last_clamped_warn {
            log::warn!(
                "Current is clamped to the maximum register current: charge = {charge_a} A, discharge = {discharge_a} A"
            );
            self.last_clamped_warn = clamped;
        } else if !charge_clamped && !discharge_clamped {
            self.last_clamped_warn = (None, None);
        }
    }

    /// Writes `charge_a` and `discharge_a` to the two control
    /// registers as [`SensorValue::Float`]. device-lib applies the
    /// sensor scale and encodes F32 registers as IEEE-754; an
    /// `Unsigned` value would bypass that path.
    async fn write_amps(&self, charge_a: f64, discharge_a: f64) -> anyhow::Result<()> {
        let mut updates = HashMap::with_capacity(2);
        updates.insert(self.charge_sensor.clone(), SensorValue::Float(charge_a));
        updates.insert(
            self.discharge_sensor.clone(),
            SensorValue::Float(discharge_a),
        );
        self.device
            .write_sensors(updates)
            .await
            .context("cannot write the charge/discharge current registers")?;
        Ok(())
    }
}

/// Floors a register value conservatively:
/// whole units only, and never above the input — not even when the
/// f32 encoding of the floored value would round up. Sub-unit or
/// invalid values become zero.
///
/// The f32 correction steps the encoding one bit down when the
/// nearest f32 lies above the floored value: a whole-unit command
/// must not round upwards, no matter how coarse the register
/// resolution is.
fn conservative_register_limit(value: f64) -> f64 {
    if !value.is_finite() || value <= 0.0 {
        return 0.0;
    }
    let floored = value.floor();
    let mut encoded = floored as f32;
    if f64::from(encoded) > floored {
        // The f32 encoding rounded up: step one bit down, so the
        // encoded value never exceeds the floored one.
        encoded = f32::from_bits(encoded.to_bits() - 1);
    }
    f64::from(encoded)
}

/// Converts a power (watts) to a register current (amps): divided by
/// the nominal voltage, **floored** (never rounded up, so the planned
/// mean power is never exceeded at nominal voltage), and clamped to
/// `0..=max_current_a`. Sub-ampere requests become zero.
///
/// Returns `(amps, clamped)`. `clamped` is true when the requested
/// current reached the maximum register current.
fn watts_to_register_amps(watts: f64, nominal_voltage: f64, max_current_a: f64) -> (f64, bool) {
    if !watts.is_finite() || watts <= 0.0 {
        return (0.0, false);
    }
    let amps = watts / nominal_voltage;
    let mut floored = conservative_register_limit(amps.min(max_current_a));
    if floored * nominal_voltage > watts {
        // Floating-point division could round the amps up; step down
        // one whole ampere so the product stays at or below the
        // request.
        floored = conservative_register_limit((floored - 1.0).max(0.0));
    }
    (floored, amps >= max_current_a)
}

#[async_trait::async_trait]
impl DeviceControl for SocManagedInverter {
    async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot> {
        // One reading path: the MeterSource does the reading; this
        // method only delegates (control/mod.rs).
        self.meter.read_snapshot().await
    }

    async fn apply_limits(&mut self, limits: ControlLimits) -> anyhow::Result<()> {
        // Any limit application leaves the hands-off state.
        self.off = false;

        let (charge_a, charge_clamped) = watts_to_register_amps(
            limits.charge_limit_w,
            self.nominal_voltage_v,
            self.max_register_current_a,
        );
        let (discharge_a, discharge_clamped) = watts_to_register_amps(
            limits.discharge_limit_w,
            self.nominal_voltage_v,
            self.max_register_current_a,
        );
        self.warn_clamp(charge_a, charge_clamped, discharge_a, discharge_clamped);

        if self.read_only {
            // Read-only mode performs no write: log what would be
            // written. Leave the deadband state untouched so the first
            // write after read-only mode is not skipped.
            log::info!("READ-ONLY: would write charge = {charge_a} A, discharge = {discharge_a} A");
            return Ok(());
        }

        // Deadband over the limit triple (design.md section 3.1): the
        // grid-charge component takes part in the comparison but never
        // reaches a register in Phase 1.
        let triple = (
            limits.charge_limit_w,
            limits.discharge_limit_w,
            limits.grid_charge_limit_w,
        );
        if self.last_written == Some(triple) {
            log::debug!("The limits are unchanged since the last write; no register write");
            return Ok(());
        }

        // A write can fail although the device took it: Modbus has
        // no read-back, and the ACK can be lost. The deadband state
        // must not claim an unconfirmed write, so it is invalid
        // after a write failure: the next apply_limits writes again.
        if let Err(error) = self.write_amps(charge_a, discharge_a).await {
            self.last_written = None;
            return Err(error);
        }
        self.last_written = Some(triple);
        log::info!("Control limits written: charge = {charge_a} A, discharge = {discharge_a} A");
        Ok(())
    }

    async fn hands_off(&mut self) -> anyhow::Result<()> {
        if self.off {
            log::debug!("Already in the hands-off state; no write");
            return Ok(());
        }

        // The unrestricted defaults: both sides at the hardware
        // ceiling (design.md section 4, ADR 0004).
        let ceiling = self.max_register_current_a;
        if self.read_only {
            log::info!(
                "READ-ONLY: would release the limits: charge = {ceiling} A, discharge = {ceiling} A"
            );
            self.off = true;
            return Ok(());
        }

        // The same ACK-loss rule as in apply_limits: the release may
        // have reached the device although the call failed. The
        // deadband state is invalid, so the next apply_limits writes
        // again — the device never stays released by accident.
        if let Err(error) = self.write_amps(ceiling, ceiling).await {
            self.last_written = None;
            return Err(error);
        }
        // Reset the deadband state so the next apply_limits writes
        // again, even for a triple seen before the hands-off.
        self.last_written = None;
        self.off = true;
        log::info!("Limits released (hands_off): charge = {ceiling} A, discharge = {ceiling} A");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MeterConfig;
    use crate::modbus::counter::CounterRegisters;
    use device_lib::{
        types::DataType, DeviceConfig, Endianness, Error, ModbusObjectType, RegisterInterface,
        SensorDefinition,
    };
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex, Once, OnceLock};
    use tokio::sync::Mutex as TokioMutex;

    /// The real Deye device definition: the tests check the default
    /// register names against it.
    const DEFINITION: &str = include_str!("../../assets/Sunsynk-3phase-device_definition.toml");

    /// An inverter config with the Deye defaults.
    fn inverter_config(read_only: bool) -> InverterConfig {
        InverterConfig {
            tty: "/dev/ttyACM0".to_string(),
            device_definition_path: PathBuf::from("assets/Sunsynk-3phase-device_definition.toml"),
            nominal_voltage_v: 307.2,
            max_register_current_a: 38.0,
            rated_charge_power_w: 11674.0,
            rated_discharge_power_w: 11674.0,
            read_only,
            charge_current_sensor: "Battery Max Charge current".to_string(),
            discharge_current_sensor: "Battery Max Discharge current".to_string(),
            modbus_baud: 115200,
            modbus_slave_id: 1,
        }
    }

    fn limits(charge_w: f64, discharge_w: f64) -> ControlLimits {
        ControlLimits {
            charge_limit_w: charge_w,
            discharge_limit_w: discharge_w,
            grid_charge_limit_w: None,
        }
    }

    /// A meter source that serves no snapshot: the write tests never
    /// read.
    struct NoMeter;

    #[async_trait::async_trait]
    impl MeterSource for NoMeter {
        async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot> {
            anyhow::bail!("this test does not read snapshots")
        }
    }

    /// One recorded write frame: the start address and the written
    /// values.
    type WriteLog = Arc<TokioMutex<Vec<(u16, Vec<u16>)>>>;

    /// A register interface that stores register values AND records
    /// every write frame, so tests can tell "no write" from "a write
    /// of the same value". A set failure flag makes every write fail
    /// (the device state stays unknown, like a lost Modbus ACK).
    struct RecordingInterface {
        registers: Arc<TokioMutex<HashMap<u16, u16>>>,
        coils: Arc<TokioMutex<HashMap<u16, bool>>>,
        writes: WriteLog,
        fail_writes: Arc<AtomicBool>,
    }

    impl RecordingInterface {
        /// Fails a write when the test set the failure flag: the
        /// frame does not land and nothing is recorded.
        fn check_write_allowed(&self) -> Result<(), Error> {
            if self.fail_writes.load(Ordering::SeqCst) {
                return Err(Error::Modbus("the write fails in this test".to_string()));
            }
            Ok(())
        }
    }

    #[async_trait::async_trait]
    impl RegisterInterface for RecordingInterface {
        async fn read_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            let registers = self.registers.lock().await;
            Ok((address..address + count)
                .map(|a| *registers.get(&a).unwrap_or(&0))
                .collect())
        }
        async fn read_input_registers(&self, address: u16, count: u16) -> Result<Vec<u16>, Error> {
            self.read_registers(address, count).await
        }
        async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            let coils = self.coils.lock().await;
            Ok((address..address + count)
                .map(|a| *coils.get(&a).unwrap_or(&false))
                .collect())
        }
        async fn read_discrete_inputs(&self, address: u16, count: u16) -> Result<Vec<bool>, Error> {
            self.read_coils(address, count).await
        }
        async fn write_register(&self, address: u16, value: u16) -> Result<(), Error> {
            self.check_write_allowed()?;
            self.registers.lock().await.insert(address, value);
            self.writes.lock().await.push((address, vec![value]));
            Ok(())
        }
        async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), Error> {
            self.check_write_allowed()?;
            let mut registers = self.registers.lock().await;
            for (offset, &value) in values.iter().enumerate() {
                registers.insert(address + offset as u16, value);
            }
            self.writes.lock().await.push((address, values.to_vec()));
            Ok(())
        }
        async fn write_coil(&self, address: u16, value: bool) -> Result<(), Error> {
            self.check_write_allowed()?;
            self.coils.lock().await.insert(address, value);
            Ok(())
        }
    }

    /// The shared storage of one test fixture.
    struct Recorder {
        registers: Arc<TokioMutex<HashMap<u16, u16>>>,
        coils: Arc<TokioMutex<HashMap<u16, bool>>>,
        writes: WriteLog,
        fail_writes: Arc<AtomicBool>,
    }

    impl Recorder {
        fn new() -> Self {
            Self {
                registers: Arc::new(TokioMutex::new(HashMap::new())),
                coils: Arc::new(TokioMutex::new(HashMap::new())),
                writes: Arc::new(TokioMutex::new(Vec::new())),
                fail_writes: Arc::new(AtomicBool::new(false)),
            }
        }

        /// Makes every write fail (a lost Modbus ACK): the frame does
        /// not land and is not recorded.
        fn set_write_failure(&self, failing: bool) {
            self.fail_writes.store(failing, Ordering::SeqCst);
        }

        /// A boxed interface sharing this recorder's storage.
        fn interface(&self) -> Box<dyn RegisterInterface> {
            Box::new(RecordingInterface {
                registers: Arc::clone(&self.registers),
                coils: Arc::clone(&self.coils),
                writes: Arc::clone(&self.writes),
                fail_writes: Arc::clone(&self.fail_writes),
            })
        }
    }

    /// A device over the recorder, with the sensors of the real Deye
    /// definition.
    fn deye_device(recorder: &Recorder) -> ModbusDevice {
        let config: DeviceConfig =
            toml::from_str(DEFINITION).expect("the Deye definition must parse");
        let sensors = config.resolve().expect("the Deye definition must resolve");
        ModbusDevice::new(recorder.interface(), sensors)
    }

    /// An inverter over a fresh recorder, plus the recorder storage
    /// for assertions.
    fn inverter_fixture(read_only: bool) -> (SocManagedInverter, Recorder) {
        let recorder = Recorder::new();
        let inv = SocManagedInverter::new(
            deye_device(&recorder),
            Box::new(NoMeter),
            &inverter_config(read_only),
        )
        .expect("the Deye definition must serve the control");
        (inv, recorder)
    }

    /// Writes a U32 in the firmware word order: the low word sits at
    /// the lower register address.
    fn put_u32(registers: &mut HashMap<u16, u16>, address: u16, value: u32) {
        registers.insert(address, value as u16);
        registers.insert(address + 1, (value >> 16) as u16);
    }

    // --- Clamp warning capture -------------------------------------

    /// The sinks of the capture logger: one entry per test that
    /// installs one.
    type SinkList = Vec<Arc<TokioMutex<Vec<String>>>>;

    fn sinks() -> &'static Mutex<SinkList> {
        static SINKS: OnceLock<Mutex<SinkList>> = OnceLock::new();
        SINKS.get_or_init(|| Mutex::new(Vec::new()))
    }

    /// Routes every log record to all installed sinks.
    struct CaptureLogger;

    impl log::Log for CaptureLogger {
        fn enabled(&self, _metadata: &log::Metadata) -> bool {
            true
        }
        fn log(&self, record: &log::Record) {
            if let Ok(sinks) = sinks().lock() {
                for sink in sinks.iter() {
                    if let Ok(mut messages) = sink.try_lock() {
                        messages.push(record.args().to_string());
                    }
                }
            }
        }
        fn flush(&self) {}
    }

    /// Installs the capture logger (once per test process) and returns
    /// a guard whose `messages` are the log records of this test.
    struct WarnSink(Arc<TokioMutex<Vec<String>>>);

    impl WarnSink {
        fn install() -> Self {
            static ONCE: Once = Once::new();
            ONCE.call_once(|| {
                log::set_boxed_logger(Box::new(CaptureLogger))
                    .expect("one capture logger per test process");
                log::set_max_level(log::LevelFilter::Warn);
            });
            let sink = Arc::new(TokioMutex::new(Vec::new()));
            sinks()
                .lock()
                .expect("the sink list must lock")
                .push(Arc::clone(&sink));
            Self(sink)
        }

        async fn messages(&self) -> Vec<String> {
            self.0.lock().await.clone()
        }
    }

    impl Drop for WarnSink {
        fn drop(&mut self) {
            if let Ok(mut sinks) = sinks().lock() {
                sinks.retain(|sink| !Arc::ptr_eq(sink, &self.0));
            }
        }
    }

    /// The number of clamp warnings of THIS test in the captured
    /// records. Other tests run in parallel and may emit their own
    /// clamp warnings, so the count matches the values this test
    /// applies (50000 W on both sides: 38 A / 38 A).
    async fn clamp_warnings(sink: &WarnSink) -> usize {
        sink.messages()
            .await
            .iter()
            .filter(|message| message.contains("clamped") && message.contains("discharge = 38 A"))
            .count()
    }

    // --- Unit conversion tests (pure functions) ---------------------

    #[test]
    fn watts_floor_to_whole_amps_and_never_round_up() {
        // Golden values at the Deye defaults (307.2 V, 38 A).
        // The rated power needs 38.0013 A: it clamps to 38 A.
        assert_eq!(watts_to_register_amps(11674.0, 307.2, 38.0), (38.0, true));
        // 5000 W is 16.276 A: the floor is 16 A, never 17.
        assert_eq!(watts_to_register_amps(5000.0, 307.2, 38.0), (16.0, false));
        // 300 W is below one ampere: zero amps.
        assert_eq!(watts_to_register_amps(300.0, 307.2, 38.0), (0.0, false));
        // Zero, negative, and invalid power all give zero amps.
        assert_eq!(watts_to_register_amps(0.0, 307.2, 38.0), (0.0, false));
        assert_eq!(watts_to_register_amps(-500.0, 307.2, 38.0), (0.0, false));
        assert_eq!(watts_to_register_amps(f64::NAN, 307.2, 38.0), (0.0, false));
        assert_eq!(
            watts_to_register_amps(f64::INFINITY, 307.2, 38.0),
            (0.0, false)
        );
    }

    #[test]
    fn the_f32_encoding_never_rounds_a_limit_up() {
        // The command must not exceed the input, even after an f32
        // conversion.
        for watts in [0.0, 0.1, 0.9, 1.1, 16_777_219.0] {
            let command = conservative_register_limit(watts);
            assert!(command <= watts, "{command} exceeds {watts}");
            assert!(f64::from(command as f32) <= watts);
        }
        for max_current in [0.0, 0.5, 1.5, 29.9] {
            let (amps, _) = watts_to_register_amps(20000.0, 400.0, max_current);
            assert!(amps <= max_current);
            assert_eq!(amps, amps.floor());
        }
    }

    #[test]
    fn the_f32_bit_correction_steps_a_rounded_up_encoding_down() {
        // 16777219.0 does not fit in an f32; the nearest f32
        // (16777220.0) is above the value, so the code must step one
        // bit down to stay below it.
        assert_eq!(conservative_register_limit(16_777_219.0), 16_777_218.0);
        // Small whole numbers encode exactly: no correction needed.
        assert_eq!(conservative_register_limit(38.0), 38.0);
        assert_eq!(conservative_register_limit(16.0), 16.0);
        // Zero, negative, and invalid values give zero.
        assert_eq!(conservative_register_limit(0.0), 0.0);
        assert_eq!(conservative_register_limit(-2.0), 0.0);
        assert_eq!(conservative_register_limit(f64::NAN), 0.0);
    }

    // --- Register write tests ---------------------------------------

    #[tokio::test]
    async fn apply_limits_writes_the_floored_amps_to_both_registers() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(11674.0, 5000.0))
            .await
            .expect("the write must succeed");
        let registers = recorder.registers.lock().await;
        assert_eq!(*registers.get(&108).unwrap(), 38);
        assert_eq!(*registers.get(&109).unwrap(), 16);
        // Both registers are contiguous: one write frame carries both.
        assert_eq!(*recorder.writes.lock().await, vec![(108, vec![38, 16])]);
    }

    #[tokio::test]
    async fn a_sub_ampere_request_writes_zero_amps() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(300.0, 300.0))
            .await
            .expect("must write");
        assert_eq!(*recorder.registers.lock().await.get(&108).unwrap(), 0);
        assert_eq!(*recorder.registers.lock().await.get(&109).unwrap(), 0);
    }

    #[tokio::test]
    async fn the_registers_receive_float_values_that_fit_the_definition() {
        // The Deye definition types registers 108/109 as U16 with
        // scale 1.0: the Float value encodes as the whole number of
        // amps (tested above). A definition that types a register as
        // F32 receives the IEEE-754 encoding of the same Float value.
        let f32_sensor = |name: &str, address: i32| SensorDefinition {
            name: name.to_string(),
            address: vec![address, address + 1],
            data_type: DataType::F32,
            endian: Endianness::Big,
            object_type: ModbusObjectType::HoldingRegister,
            scale: 1.0,
            unit: "A".to_string(),
            bitmask: None,
            mapping: None,
            offset: 0.0,
        };
        let recorder = Recorder::new();
        // Each F32 sensor occupies two registers and lists both
        // addresses (device-lib writes one word per address); the two
        // sensors sit at 108-109 and 110-111.
        let device = ModbusDevice::new(
            recorder.interface(),
            vec![
                f32_sensor("Battery Max Charge current", 108),
                f32_sensor("Battery Max Discharge current", 110),
            ],
        );
        let mut inv = SocManagedInverter::new(device, Box::new(NoMeter), &inverter_config(false))
            .expect("the hand-built definition must serve the control");
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("the write must succeed");

        let expected = (16.0_f32).to_bits();
        let high = (expected >> 16) as u16;
        let low = expected as u16;
        let registers = recorder.registers.lock().await;
        assert_eq!(registers.get(&108), Some(&high));
        assert_eq!(registers.get(&109), Some(&low));
        assert_eq!(registers.get(&110), Some(&high));
        assert_eq!(registers.get(&111), Some(&low));
    }

    // --- Deadband tests ----------------------------------------------

    #[tokio::test]
    async fn the_deadband_skips_unchanged_triples_and_writes_any_change() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 1);

        // The same triple: no second write.
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must succeed");
        assert_eq!(recorder.writes.lock().await.len(), 1);

        // Any component change writes again — even when the amps stay
        // the same (the deadband works on the watt triple, design.md
        // section 3.1).
        inv.apply_limits(limits(5000.0, 5001.0))
            .await
            .expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 2);
        inv.apply_limits(limits(5001.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 3);
    }

    #[tokio::test]
    async fn the_grid_charge_limit_never_reaches_a_register() {
        let (mut inv, recorder) = inverter_fixture(false);
        let mut triple = limits(5000.0, 5000.0);
        inv.apply_limits(triple.clone()).await.expect("must write");

        // A changed grid-charge component defeats the deadband ...
        triple.grid_charge_limit_w = Some(1000.0);
        inv.apply_limits(triple).await.expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 2);

        // ... but only registers 108 and 109 are ever written.
        for (address, values) in recorder.writes.lock().await.iter() {
            assert_eq!(*address, 108);
            assert!(values.iter().all(|value| *value == 16));
        }
        assert!(recorder
            .registers
            .lock()
            .await
            .keys()
            .all(|address| *address == 108 || *address == 109));
    }

    // --- Read-only tests ----------------------------------------------

    #[tokio::test]
    async fn read_only_writes_nothing() {
        let (mut inv, recorder) = inverter_fixture(true);
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("read-only must not fail");
        inv.hands_off().await.expect("read-only must not fail");
        // The device was never touched: no write frame, no register
        // content.
        assert!(recorder.writes.lock().await.is_empty());
        assert!(recorder.registers.lock().await.is_empty());
    }

    // --- hands_off tests -----------------------------------------------

    #[tokio::test]
    async fn hands_off_writes_the_ceiling_once_and_rearms_the_deadband() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");

        // hands_off releases both sides at the hardware ceiling.
        inv.hands_off().await.expect("must write");
        assert_eq!(*recorder.registers.lock().await.get(&108).unwrap(), 38);
        assert_eq!(*recorder.registers.lock().await.get(&109).unwrap(), 38);
        assert_eq!(
            *recorder.writes.lock().await.last().unwrap(),
            (108, vec![38, 38])
        );

        // A second hands_off writes nothing (idempotent).
        inv.hands_off().await.expect("must not fail");
        assert_eq!(recorder.writes.lock().await.len(), 2);

        // After hands_off, the next apply_limits writes again.
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 3);
        assert_eq!(recorder.writes.lock().await[2], (108, vec![16, 16]));
        assert_eq!(*recorder.registers.lock().await.get(&108).unwrap(), 16);
    }

    // --- Write failure tests (deadband invalidation) -----------------

    #[tokio::test]
    async fn a_failed_write_invalidates_the_deadband() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(recorder.writes.lock().await.len(), 1);

        // The write of a changed triple fails: the device state is
        // unconfirmed — the frame may or may not have landed.
        recorder.set_write_failure(true);
        let result = inv.apply_limits(limits(6000.0, 6000.0)).await;
        assert!(result.is_err(), "the failed write must report an error");
        recorder.set_write_failure(false);

        // The old triple: the deadband must NOT skip the write,
        // because the device may not hold the old values anymore.
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(
            recorder.writes.lock().await.len(),
            2,
            "the next apply must write again after a failed write"
        );
    }

    #[tokio::test]
    async fn a_failed_hands_off_write_invalidates_the_deadband() {
        let (mut inv, recorder) = inverter_fixture(false);
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");

        // The release write fails although the device may have taken
        // it (a lost Modbus ACK): the hands-off state stays unconfirmed.
        recorder.set_write_failure(true);
        let result = inv.hands_off().await;
        assert!(result.is_err(), "the failed release must report an error");
        recorder.set_write_failure(false);

        // A new plan with the same limits: the deadband must NOT skip
        // the write, because the device may hold the release already.
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(
            recorder.writes.lock().await.len(),
            2,
            "the next apply must write again after a failed release"
        );
    }

    // --- Clamp warning tests --------------------------------------------

    #[tokio::test]
    async fn the_clamp_warning_fires_once_per_changed_clamped_value() {
        let sink = WarnSink::install();
        let (mut inv, _) = inverter_fixture(false);

        // 50000 W is 162.8 A: far above the 38 A ceiling.
        inv.apply_limits(limits(50000.0, 50000.0))
            .await
            .expect("must write");
        assert_eq!(clamp_warnings(&sink).await, 1);

        // Unchanged clamped input: no repeat.
        inv.apply_limits(limits(50000.0, 50000.0))
            .await
            .expect("must succeed");
        assert_eq!(clamp_warnings(&sink).await, 1);

        // Unclamped input resets the warning state ...
        inv.apply_limits(limits(5000.0, 5000.0))
            .await
            .expect("must write");
        assert_eq!(clamp_warnings(&sink).await, 1);

        // ... so a new clamp warns again.
        inv.apply_limits(limits(50000.0, 50000.0))
            .await
            .expect("must write");
        assert_eq!(clamp_warnings(&sink).await, 2);
    }

    // --- Construction and reading tests -----------------------------------

    #[test]
    fn the_default_register_names_exist_in_the_deye_definition() {
        // The config defaults must match the device definition, and
        // construction must succeed.
        let recorder = Recorder::new();
        let device = deye_device(&recorder);
        assert!(device.has_register("Battery Max Charge current"));
        assert!(device.has_register("Battery Max Discharge current"));
        SocManagedInverter::new(device, Box::new(NoMeter), &inverter_config(false))
            .expect("the Deye definition must serve the control");
    }

    #[test]
    fn an_unknown_register_name_fails_construction() {
        let recorder = Recorder::new();
        let mut config = inverter_config(false);
        config.charge_current_sensor = "No such register".to_string();
        let result = SocManagedInverter::new(deye_device(&recorder), Box::new(NoMeter), &config);
        let error = match result {
            Ok(_) => panic!("an unknown name must fail"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("No such register"));
    }

    #[tokio::test]
    async fn read_snapshot_delegates_to_the_wrapped_meter_source() {
        let recorder = Recorder::new();
        {
            let mut registers = recorder.registers.lock().await;
            put_u32(&mut registers, 522, 10000); // Total Grid Import
            put_u32(&mut registers, 524, 20000); // Total Grid Export
            put_u32(&mut registers, 527, 30000); // Total Load Energy
            put_u32(&mut registers, 534, 40000); // Total PV Energy
            registers.insert(588, 42); // Battery 1 SOC
        }
        let meter = CounterRegisters::new(deye_device(&recorder), &MeterConfig::default());
        let mut inv = SocManagedInverter::new(
            deye_device(&recorder),
            Box::new(meter),
            &inverter_config(true),
        )
        .expect("the Deye definition must serve the control");

        let snapshot = inv
            .read_snapshot()
            .await
            .expect("the meter source must serve the snapshot");
        assert_eq!(snapshot.counters.grid_import_kwh, 1000.0);
        assert_eq!(snapshot.soc.soc_pct, 42.0);
        // The reading path is the MeterSource's: the raw sensor set
        // comes through unchanged.
        assert!(!snapshot.sensors.is_empty());
    }
}

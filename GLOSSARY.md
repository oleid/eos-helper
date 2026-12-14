# eos-agent

The runtime that connects one household battery inverter to EOS. It sends
measurements and applies EOS plans as inverter limits; it does not plan.

## Language

### Planning

**EOS**: The Akkudoktor energy-management planner. It creates the
**Plan** that eos-agent applies.
_Avoid_: EOS server

**OHMRAKEL42**: The optimizer in EOS that creates a **Plan**.
_Avoid_: algorithm

**Plan**: The time-indexed result of an OHMRAKEL42 run, with one or more
**Slots** for each device and the limits needed to interpret them.
_Avoid_: solution, optimization result

**Slot**: A fixed-duration interval in a **Plan**. The first slot may
already be in progress when the plan arrives.

**Plan expiry**: The end of a **Plan**'s control horizon. The agent then
stops applying the plan and releases its **Limits**.
_Avoid_: plan end-of-life, timeout

**Forecast**: A time-indexed estimate of PV production or household
load.
_Avoid_: prediction, prediction run

### Control

**Limits**: Permission boundaries for an inverter's autonomous
operation: charge, discharge, and grid-charge ceilings in watts. The
agent sets limits; it does not command power flows.
_Avoid_: command, setpoint, target

**Hands-off**: The state after the agent releases its **Limits** and the
inverter runs autonomously.

**Guard**: The layer that turns the active **Slot** and current SoC
reading into **Limits**, while enforcing SoC bounds, grid limits, and
policy.

**Device definition**: A model-specific description of an inverter's
registers and electrical properties.

### Data

**Meter counters**: Cumulative inverter readings for grid import, grid
export, household load, and PV production.
_Avoid_: W-to-kWh integration

**Meter snapshot**: One reading cycle with **Meter counters**, SoC,
instantaneous watts, and a timestamp.

**SoC factor**: Battery state of charge as a fraction of capacity, sent
to EOS under a per-device key. EOS treats stale SoC as empty.

### Operations

**Read-only**: A mode where the agent logs the limits it would apply but
does not write to the inverter.

**Expansion day**: The day battery capacity changes.

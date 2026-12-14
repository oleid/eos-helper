# eos-agent

Standalone Rust service that bridges a battery inverter and the
[Akkudoktor EOS](https://github.com/Akkudoktor-EOS/EOS) energy-management
planner: it pushes measurements and SoC **into** EOS, fetches the
resulting OHMRAKEL42 plan, and applies it to the inverter as *limits* -
never as commands.

The household load forecast is a separate feed:
the sister binary `eos-timestral-forecast` computes it using timestral
and pushes it to EOS..

## Layout

Cargo workspace with three members:

- `device-lib` — Modbus device layer (read/write registers,
  register-map-driven device definitions
- `eos-agent` — the agent binary that executes EOS's plan and feeds inverter measurements to MQTT : `modbus/`, `eos/` (REST client +
  measurement push), `plan/` (plan source, normalization, guardrails),
  `control/` (`DeviceControl` implementations), `runtime/`,
  `telemetry/` (MQTT/HA), `types.rs`, `config.rs`
- `eos-timestral-forecast` — the sister binary: a one-shot load
  forecast program, started every hour by a systemd timer; it polls time series data from a database (e.g. influx3 or postgres) and forecasts power usage.
  The time series database is fed by e.g. homeassistant.

## Packaging (cargo-deb)

The `.deb` package carries the binary and the systemd unit only. The
host configuration stays under `/etc/eos-agent/`. Copyable examples
are in `examples/config/`; the device definition is in
`eos-agent/assets/`.

Build on the development machine (macOS) for the production host
architecture with `cargo-zigbuild`. The tree is not pure Rust (for
example ring, a crate of C and assembly code); zigbuild supplies the
C compiler through zig cc, so no full cross toolchain is needed:

For cross-compilation from MacOS the following works:

```bash
rustup target add x86_64-unknown-linux-gnu
cargo install cargo-zigbuild cargo-deb
cd eos-agent
cargo zigbuild --release --target x86_64-unknown-linux-gnu
cargo deb --no-build --target x86_64-unknown-linux-gnu
# output: <repo-root>/target/debian/eos-agent_<version>-1_amd64.deb
```

Or for compiling on the target system

```bash
cargo install cargo-deb
cargo deb --release
```

Install on the host (as root; the package runs no maintainer
scripts). Copy the example files from the repository root, or transfer
them to the host first:

```bash
sudo dpkg -i eos-agent_0.1.0-1_amd64.deb
sudo systemctl daemon-reload
sudo install -d /etc/eos-agent/assets
sudo install -m 0644 examples/config/eos-agent.toml /etc/eos-agent/config.toml
sudo install -m 0644 examples/config/eos-timestral-forecast.toml /etc/eos-agent/
sudo install -m 0644 examples/config/forecast-db-config.toml /etc/eos-agent/
sudo install -m 0600 examples/config/keys.env.example /etc/eos-agent/keys.env
sudo install -m 0644 eos-agent/assets/Sunsynk-3phase-device_definition.toml /etc/eos-agent/assets/
# Edit the TOML files and add secrets to keys.env before starting the services.
sudo systemctl enable --now eos-agent@SomeUserName
```

The unit is a template: `User=%i` runs the service as the user named
by the instance (user `oleid` for `eos-agent@oleid`).

The forecast package is separate: `eos-timestral-forecast` builds its
own `.deb` (same build commands, from the `eos-timestral-forecast`
directory). It ships `eos-timestral-forecast.service` and
`eos-timestral-forecast.timer`; enable the timer, not the service
(`systemctl enable --now eos-timestral-forecast.timer`). The timer
starts the service every hour.

The installed configuration layout is:

```
/etc/eos-agent/
├── config.toml
├── assets/
│   └── Sunsynk-3phase-device_definition.toml
├── eos-timestral-forecast.toml
├── forecast-db-config.toml
└── keys.env
```

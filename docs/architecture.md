# Architecture

## Runtime Split

virtDrone runs as two explicit sides connected by a boundary contract.

- Control side (can run with real hardware in the future):
  - `drone_app`
  - `drone::runtime::RealDrone`
  - `drone::mission::MissionLoader`, `drone::mission::MissionExecutor`
  - controller config loading and control-session orchestration
- Simulation side (simulation only):
  - `simulator_app`
  - `drone::simulator::QuadroSimulation`
  - physics, weather, GPS synthesis, battery/motor simulation, telemetry CSV/event logs
- Boundary contract:
  - `drone::runtime::SimulationGateway`
  - proto contract: `proto/simulation_gateway.proto`
  - current transport implementation: gRPC client/server adapters

The control process does not call simulator internals directly.

## Hardware vs Simulation

Reusable control side (not yet a complete hardware runtime):

- `drone_app`
- `RunControlSession(...)`
- `RealDrone`
- mission execution and control logic

Simulation-only side:

- `simulator_app`
- `QuadroSimulation` and physics/environment stack
- simulation telemetry and simulator event logs

Backend status:

- `grpc` backend: implemented and active
- `hardware` backend: selected via CLI but currently not implemented (factory returns null)
- The generic control session accepts independent `SensorSource`, `ActuatorSink`
  and advance callback arguments; the simulation gateway overload supplies a
  simulator-step callback. A hardware runtime must supply real scheduling and
  device adapters.

## Per-Tick Flow

Ordered flow inside the control loop:

1. Control side reads one `SensorFrame` from `SensorSource`.
2. If a mission is loaded, control side runs mission-step update logic using that frame.
3. Control side runs `RealDrone::update(...)` using the same frame.
4. Control side sends actuator output through `ActuatorSink`.
5. The supplied advance callback runs; in simulation it calls `SimulationGateway::step(dt_s)`.
6. Simulation side applies motor commands, advances physics/weather/GPS, and stores updated state for the next sensor read.

This order is fixed: control computes first from the current sample, then plant advances.

## Key Interfaces

- `drone::runtime::SensorSource`
- `drone::runtime::ActuatorSink`
- `drone::runtime::SimulationGateway`
- `drone::runtime::GrpcSimulationGatewayClient`
- `drone::runtime::GrpcSimulationGatewayService`
- `drone::runtime::CreateControlGateway(...)`
- `drone::runtime::RunControlSession(...)`
- `drone::runtime::RealDrone`
- `drone::simulator::QuadroSimulation`

## Data Contracts

Control-to-simulation boundary payloads:

- `SensorFrame`:
  - altitude, ENU position, GPS position/velocity, battery voltage, current,
    temperature and SOC, motor thermal/RPM, yaw/pitch/roll
- `ActuatorFrame`:
  - `common_motor_rpm`
  - yaw/pitch/roll differential terms
  - per-motor RPM refs
  - control diagnostics (target error, PID terms, sensed mirrors)

Contract source of truth: `proto/simulation_gateway.proto`. Each frame has a
source-clock timestamp and GPS, attitude, battery and motor validity and sample
timestamps in the same clock domain. Missing health is invalid; maximum age is
0.1 s for attitude and 1 s for the other groups. Future, non-finite,
out-of-range and non-advancing frame data are rejected.

The control session requests backend failsafe on invalid feedback, SOC at or
below 5%, or runtime errors. The 5% threshold is provisional simulation policy
in the shared session, not a hardware-calibrated safety limit. The simulator
latches zero motor references and rejects further commands until stopped and
restarted; motor spin-down requires further simulation steps. gRPC operations
use a three-second deadline. A failed failsafe request is reported, but there is
no independent watchdog if the transport or controller fails.

## Simulation Models and Limitations

- The simulator application defaults to sampled, seeded GPS measurements.
  The GPS specifications' accuracy values are used as independent Gaussian
  standard deviations, and samples are held between updates. The default origin
  is latitude 0, longitude 0, altitude 0. ENU feedback is converted from the GPS
  measurement in the simulator, not from true ENU position; a shared
  hardware-side estimator is still needed. The factory defaults to perfect GPS
  for existing direct users, and the application offers an explicit `perfect`
  regression mode.
- Battery charge integrates the simulated motor current. Terminal voltage is
  open-circuit cell voltage minus current times pack resistance; pack temperature
  follows a lumped resistive-heating and ambient-cooling model. Defaults are
  0.003 ohm per cell, 500 J/degree C thermal capacity, 1 W/degree C cooling and
  25 degree C ambient. These illustrative parameters are not calibrated.
- Motor temperature feedback comes from each motor's quantized simulated sensor.
  Battery and RPM feedback do not yet have separate sensor error models. Attitude
  feedback is still perfect plant state, not an IMU measurement or estimate.
- X-frame rotation uses motor order FL, FR, RR, RL, with roll signs `+--+`,
  pitch `--++`, and yaw reaction torque `+-+-`. The uncalibrated model uses
  0.25 m arms, diagonal inertia `(0.02, 0.02, 0.04)` kg m², angular damping
  0.02 N m/(rad/s), and normalized quaternion integration with substeps no
  larger than 0.005 s. Ground lock zeros angular velocity. Simulator steps must
  be finite and in `(0, 1]` seconds. These assumptions and controller tuning
  require validation; measured GPS can produce unstable position/yaw response.

## Build/Dependency Model

- Primary C++ build uses CMake + Ninja.
- gRPC/protobuf are resolved via system packages in the Docker dev image and consumed via `find_package(...)`.
- Catch2 remains fetched for tests.

## Migration Notes

- Runtime entrypoints are split:
  - old single-process assumptions should be replaced with `simulator_app` + `drone_app`.
- `drone_app` CLI now includes backend selection:
  - `[backend] [simulator_address] [steps] [dt_s] [altitude_config] [attitude_config] [mission_file] [logs_dir]`
- Mission ownership moved to the control domain (`drone/mission`), not simulator domain.
- Docker is the supported execution path for build/test/run documentation.

## Diagram Reference

- Architecture sketch: `docs/drawings/virtDrone_grpc_process_architecture.excalidraw`
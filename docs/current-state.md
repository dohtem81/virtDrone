# Current State

## Implemented

- Split runtime architecture with explicit boundary:
  - control side: `drone_app`, `RealDrone`, mission runtime
  - simulation side: `simulator_app`, `QuadroSimulation`, plant/environment
  - boundary: `SimulationGateway` + gRPC transport
- Backend selector in control launcher:
  - `grpc` active
  - `hardware` placeholder (not implemented)
- Control session extraction:
  - reusable `RunControlSession(...)` accepts independent sensor, actuator and
    advance interfaces and uses one snapshot per mission/control tick
- Mission runtime in control side:
  - mission loading, mission transitions, completion criteria checks
- Simulation dynamics:
  - battery-aware motor model, load-dependent voltage sag and pack temperature
  - ENU force integration with weather injection
  - sampled, seeded GPS measurements in the simulator app, with an explicit
    perfect-GPS regression mode
  - motor-driven rotational dynamics and sensor-group validity/freshness checks
  - provisional low-battery and invalid-feedback failsafe with simulator latch
  - ground-lock behavior
- Telemetry/logging pipeline:
  - simulator telemetry/events
  - control events

## Validation Status

- Docker configure/build/test path is working end-to-end.
- Latest full run: `122/122` tests passed via Docker.
- Ten-second measured and perfect GPS split-runtime smoke runs completed, but
  did not complete the mission. The measured run drifted about 14 m north;
  passing the smoke test does not establish stable flight.
- Closeout script now skips HTML summary generation if `python3` is not available in the container.

## Known Gaps

- Hardware backend implementation is still pending.
- Hardware watchdog and failsafe policy, calibrated sensor models and an
  attitude measurement/estimator are not implemented. Measured-GPS position
  control can be unstable with the rotational plant; this is not flight-ready.
- HTML validation summary generation is conditional on `python3` availability.

## Supported Use Cases

- Control-loop integration and regression testing
- Mission state-machine validation
- Simulator-side plant/control interaction debugging across the transport boundary
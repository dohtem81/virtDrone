# Hardware and Simulation Separation Plan

## Goal and scope

Run the same control and mission logic against either simulated measurements and
actuators or real hardware, without exposing simulator ground truth to the
controller. A simulator produces physical state; simulated sensor models
convert that state into measurements with the same meaning and units as hardware
readings. Switching backends should not require changes to control logic.

This is an implementation plan, not a claim that the system is ready for
flight. Equivalent interfaces do not guarantee identical physical behavior:
models, configuration, controller tuning, and safety must be validated against
the selected hardware.

## Implementation status

- [The control session](../src/drone/runtime/control_session.cpp) now accepts
  independent sensor, actuator and advance interfaces and shares one snapshot
  between mission and control. The hardware factory remains a placeholder in
  [the gRPC implementation](../src/drone/runtime/simulation_gateway_grpc.cpp).
- [GPS simulation](../src/simulator/physics/gps_sim.cpp) can generate seeded,
  sample-held measurements, which the simulator converts to ENU feedback.
  The application uses measured GPS by default; direct factory users retain
  perfect GPS unless enabled explicitly. A shared control-side estimator,
  sensor failure models and hardware-specific calibration remain to be done.
- [Battery simulation](../src/simulator/physics/battery_sim.cpp) now models
  load-dependent sag and pack temperature as well as charge depletion. Its
  parameters are illustrative, not measured hardware characteristics.
- The [sensor frame](../include/drone/runtime/real_drone.h) now has per-group
  validity and timestamps. Invalid/stale feedback, a frozen clock, critical SOC
  and runtime failures request a backend failsafe; gRPC errors and failed
  requests are reported. The 5% SOC limit is provisional and not hardware safety
  policy; no independent watchdog exists.
- [Rotational dynamics](../src/simulator/physics/rotation_dynamics.cpp) now
  respond to individual motors rather than attitude commands. Parameters are
  illustrative, attitude feedback remains perfect plant state, and measured-GPS
  position/yaw control needs further tuning and estimation. Additional sensor
  models and the hardware backend remain unimplemented.

## Working principles

- Keep plant state, sensor synthesis, control estimation, and hardware I/O
  separate. Ground truth may be logged for analysis, but must not be a control
  input.
- Define measurement units, coordinate frames, time bases, update rates, and
  missing/stale behavior once and use them in both backends.
- Preserve the existing simulator as a regression reference; make deliberate
  changes in behavior visible in configuration and documentation. Do not retain
  perfect truth feedback as the production control path.
- Use deterministic seeds and simulation time in tests. Choose realism parameters
  from a specified device or measured data; do not present invented parameters
  as hardware accuracy.
- Do not operate powered propellers as part of software-only tests.

## Existing boundary tests

- `test_control_backend_contract` exercises independent fake sensor sources and
  actuator sinks without linking the simulator, including invalid measurements,
  low SOC, runtime failures and failsafe requests.
- `test_grpc_gateway_contract` checks frame conversion, service forwarding and
  unavailable transport errors.
- `test_simulated_feedback_contract` checks battery and GPS feedback, failsafe
  latching and motor-driven attitude. `test_rotation_dynamics` checks torque
  directions, balanced motors and integration steps.

These tests do not establish hardware interchangeability or flight readiness.
Hardware-specific safety, calibration and full sensor/estimator validation
remain part of the steps below.

## Step 1: Establish contracts and a baseline

**Depends on:** none.

1. Inventory the actual inputs used by control and missions: altitude, position,
   attitude, motor RPM, battery and GPS data. For each, identify whether it is
   a raw measurement, an estimate, or an actuator command.
2. Document units, axis conventions, GPS reference and altitude datum, motor
   order, timestamps, sample rates, sensor status, and how an unavailable
   measurement is represented. Distinguish battery temperature from motor
   temperature; distinguish measured values from estimates such as state of
   charge.
3. Record current build and focused test results, including the existing
   gateway, GPS, battery, motor and mission tests in
   [tests/CMakeLists.txt](../tests/CMakeLists.txt). Save representative
   deterministic scenario outputs as a comparison baseline, with truth and
   feedback clearly labeled.
4. Choose an initial target hardware profile and identify available sensors,
   ESC command protocol, timing requirements and calibration data. Where no
   device has been chosen, mark the corresponding interface and acceptance
   thresholds as pending rather than assuming hardware capabilities.

**Done when:** the contract covers every control input and output, its source
and failure semantics are agreed, and baseline scenarios and tests are
reproducible.

## Step 2: Decouple the control loop from simulation

**Depends on:** step 1.

1. Refactor [RealDrone](../include/drone/runtime/real_drone.h) and
   [RunControlSession](../src/drone/runtime/control_session.cpp) to consume a
   hardware-neutral sensor source and actuator sink. Keep simulator stepping in
   a simulation runner or adapter rather than requiring it from hardware.
2. Supply one coherent sensor snapshot to mission and control for each tick.
   Define how timestamps determine `dt`; use a monotonic real-time scheduler
   for hardware and deterministic simulation time for the simulator. Define
   overrun and invalid-`dt` behavior.
3. Separate actuator commands needed by the backend from control diagnostics
   used by logging. Document the required motor command units and whether
   closed-loop RPM control is provided by the ESC or by an adapter.
4. Adjust CMake targets so the control core can build and link without simulator
   objects; keep simulation transport and its step operation in simulation
   integration. Maintain the existing split-process simulation workflow.

**Validation:** a fake sensor source and recording sink exercise the same control
tick without a simulator; verify one snapshot per tick, command ordering and
invalid timing. Verify simulator read-control-actuate-step ordering and build
the control core without linking the simulator library.

**Done when:** control and mission logic do not depend on simulator classes,
ground-truth state, or a simulation-only stepping interface.

## Step 3: Make measurements and failures explicit

**Depends on:** steps 1 and 2.

1. Extend the shared measurement contract and
   [transport schema](../proto/simulation_gateway.proto) with timestamps and
   validity/status for each measurement or sensor group. Specify freshness,
   missing values, units and frame conversions. Do not interpret zero as
   implicitly valid or invalid.
2. Propagate source and transport errors instead of substituting default-valued
   frames. Check gRPC statuses and use bounded timeouts. Define safe behavior
   for missing, stale, inconsistent or non-finite readings, actuator failures
   and lost connections; do not continue as though data were valid.
3. Define startup, arming, disarming, watchdog and failsafe behavior with the
   selected hardware and operating environment. Keep outputs disarmed until
   required inputs and configuration are valid.
4. Version or explicitly coordinate updates to the client and server contract;
   update documentation and any compatibility tests with the implementation.

**Validation:** round-trip valid and invalid readings through transport; inject
timeouts, disconnected services, stale timestamps, non-finite values and sink
failures. Verify explicit errors and the specified safe state, not a
success-shaped zero frame.

**Done when:** control can distinguish fresh measurements from absent, stale or
failed data, and the failure response is observable and tested.

## Step 4: Route GPS and other feedback through sensor models

**Depends on:** steps 1-3.

1. Keep true position, velocity and attitude inside the simulator. Feed them
   into simulated GPS and other sensor models; publish only their measurements,
   status and timestamps through the shared contract.
2. Model GPS reference coordinates, position and velocity error, bias, update
   rate, sample-and-hold, latency and loss of fix as appropriate for the chosen
   profile. Use configurable deterministic seeds for tests. Ensure repeated
   reads between sample times return the same sample rather than generating new
   noise. Reuse or replace `NoisySensorSource` deliberately; avoid applying
   noise twice.
3. Provide a control-side estimator that turns actual sensor measurements into
   the ENU position and attitude needed by control. Define origin, datum,
   startup and invalid-fix behavior; use the same estimator for simulated and
   hardware measurements. Do not fill estimated fields from simulator truth.
4. Apply the same separation to altitude, attitude, RPM, voltage and temperature:
   specify the underlying physical quantity, sensor model, rate, precision,
   delay and availability. Do not claim a measurement exists on hardware unless
   the chosen hardware can provide it. Keep truth-only telemetry outside the
   controller-facing frame.

**Validation:** test known ENU-to-geodetic conversions and frame signs, seeded
noise, update-rate/sample-hold, delay, missing fixes and recovery. Trace an
end-to-end GPS sample through transport and the estimator into control. Vary
truth while holding the sensor sample fixed and verify control cannot observe
the change until a new measurement arrives. Add analogous focused tests for
each modeled sensor.

**Done when:** the controller receives only measurements or estimates derived
from them, and simulated readings obey the documented sensor contract.

## Step 5: Model battery and electrical feedback

**Depends on:** steps 1 and 3; integrate sensor delivery with step 4.

1. Sum the simulated electrical loads and update charge from current over
   elapsed time. Define supported discharge and charging behavior and handle
   depleted capacity and invalid parameters explicitly.
2. Add a parameterized terminal-voltage model: state-of-charge-dependent
   open-circuit voltage and load-dependent sag, including recovery when load
   falls. Apply consistent pack/cell units and feed terminal voltage back into
   the motor model.
3. Add battery thermal state using electrical losses, ambient temperature and
   cooling/thermal parameters. Expose battery temperature and current as
   measurements only if supported by the selected sensor profile, including
   sampling and status. Keep motor temperature a separate quantity.
4. Document model assumptions, parameter sources, operating limits and known
   omissions. Calibrate against measured load, voltage and temperature traces
   when available; identify tolerances before claiming fidelity.

**Validation:** with fixed parameters and a known load, check charge integration
against current times elapsed time; higher load causes immediate sag, removal
allows recovery, sustained load heats the battery and cooling approaches
ambient. Test zero load, depletion, limits and timestep behavior. Verify
simulated voltage/current/temperature are delivered through the sensor path.

**Done when:** current affects charge, terminal voltage and temperature in
documented ways, and measurements and truth remain distinct.

## Step 6: Replace commanded-attitude shortcuts with dynamics

**Depends on:** steps 1, 2 and 4; use the battery output from step 5 for
integrated testing.

1. Replace direct assignment of desired attitude to actual attitude with
   rotational dynamics driven by per-motor thrust and torque, inertia and
   angular rates. Define motor layout, rotation direction, reference frames,
   angular integration and ground-contact assumptions.
2. Feed resulting physical attitude and angular motion into appropriate
   simulated sensors and the shared estimator, rather than exposing true
   attitude or commanded setpoints as feedback.
3. Retune and validate the controller only after the new plant and sensor
   behavior are active. Keep previous idealized behavior available only as an
   explicitly labeled regression/development mode if still needed.

**Validation:** balanced thrust has the expected net torque; individual motor
changes produce the expected roll, pitch and yaw response; attitude cannot
change instantaneously. Check stable integration, saturation, ground behavior
and closed-loop scenarios with deterministic disturbances.

**Done when:** attitude feedback follows motor-driven plant dynamics and the
same measurement/estimation path used by hardware.

## Step 7: Implement and validate a hardware backend

**Depends on:** steps 1-4; step 5 and step 6 support simulation-to-hardware
comparison but do not by themselves establish hardware safety.

1. Implement adapters for the chosen GPS, attitude/altitude sensors, battery
   monitoring and ESC interface. Convert device data and commands into the
   shared contract, with calibrated units, timestamps and explicit errors.
2. Implement real-time scheduling, startup checks, arming/disarming, command
   limits and watchdog/failsafe handling for that hardware. Define how estimated
   RPM or other unavailable measurements are handled; never silently fabricate
   them.
3. Run adapter and control contract tests with fakes first, then hardware-in-
   the-loop with actuators disabled or physically secured under an approved
   test procedure. Record timing, sensor and actuator traces for calibration.
4. Compare the same inputs and controller configuration in simulation and on
   hardware. Establish device-specific tolerances and operating envelopes from
   measurements; investigate differences instead of expecting exact equality.

**Done when:** the hardware backend runs the shared controller without simulator
dependencies, passes the same applicable contract tests and has documented,
verified safe startup and failure behavior. Flight readiness requires a
separate safety review and controlled validation.

## Step 8: Integration, documentation and release gate

**Depends on:** steps 2-7.

1. Run targeted tests for each changed component, then the full existing CMake/
   CTest suite using the supported build workflow. Add integration scenarios
   for normal operation, sensor loss, stale readings, battery depletion,
   actuator failure and transport loss.
2. Run deterministic simulation scenarios across representative conditions
   including load changes, GPS degradation, disturbances and actuator limits.
   Compare controller-facing samples, commands and outcomes against the
   documented contract and scenario-specific acceptance criteria.
3. Update [architecture](architecture.md), [current state](current-state.md),
   [usage](how-to-use.md) and [roadmap](roadmap.md) to reflect what is actually
   implemented, including configuration, calibration, limitations and safe
   test procedures.
4. Record test results, model parameter sources, remaining limitations and
   hardware-specific evidence. Do not mark hardware interchangeability or flight
   readiness complete based only on simulation tests.

**Release gate:** no simulator truth reaches control; both backends satisfy the
same measurement and actuator contracts; missing/stale/error cases behave as
specified; simulation and hardware timing are independently verified; and any
claimed real-world equivalence is backed by measured comparison.

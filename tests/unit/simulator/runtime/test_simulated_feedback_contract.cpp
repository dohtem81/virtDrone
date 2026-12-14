#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <limits>
#include <stdexcept>

#include "drone/runtime/simulation_gateway_grpc.h"
#include "simulator/physics/battery_sim.h"
#include "simulator/quadrosimulator.h"

namespace {

std::shared_ptr<drone::simulator::QuadroSimulation> makeSimulation() {
    using namespace drone::model::components;
    using namespace drone::model::sensors;

    return drone::simulator::QuadroSimulationFactory(
        "FeedbackTest",
        ElecMotorSpecs(15000.0, 14.8, 20.0, 0.9, 0.4, 0.12),
        AnalogIOSpec(AnalogIOSpec::IODirection::OUTPUT, AnalogIOSpec::CurrentRange::ZERO_TO_10V, 0, 10000),
        BatterySpecs(4, CellSpecs(1500.0, 4.2), 0.35),
        AnalogIOSpec(AnalogIOSpec::IODirection::INPUT, AnalogIOSpec::CurrentRange::FOUR_TO_20mA, 4000, 20000),
        TemperatureSensorRanges(-50.0, 150.0),
        0.02,
        GPSSensorSpecs(),
        1.2,
        0.3,
        1.0,
        100,
        0.01);
}

}  // namespace

TEST_CASE("Battery load consumes charge consistently across time steps", "[SimulatedFeedback][Battery]") {
    using drone::model::components::BatterySpecs;
    using drone::model::components::CellSpecs;
    using drone::simulator::physics::BatterySim;

    const BatterySpecs specs(4, CellSpecs(1500.0, 4.2), 0.35);
    BatterySim idle("idle", specs);
    BatterySim loaded("loaded", specs);
    BatterySim subdivided("subdivided", specs);

    loaded.setCurrentA(2.0);
    subdivided.setCurrentA(2.0);
    idle.update(180000);
    loaded.update(180000);
    for (int i = 0; i < 10; ++i) {
        subdivided.update(18000);
    }

    REQUIRE(idle.getRemainingCapacityMah() == Catch::Approx(1500.0));
    REQUIRE(loaded.getCurrentA() == Catch::Approx(2.0));
    REQUIRE(loaded.getRemainingCapacityMah() == Catch::Approx(1400.0));
    REQUIRE(subdivided.getRemainingCapacityMah() == Catch::Approx(loaded.getRemainingCapacityMah()));
    REQUIRE(loaded.getVoltageV() < idle.getVoltageV());
}

TEST_CASE("Battery current causes voltage sag and thermal response", "[SimulatedFeedback][Battery]") {
    using drone::model::components::BatterySpecs;
    using drone::model::components::CellSpecs;
    using drone::simulator::physics::BatterySim;

    BatterySim battery("battery", BatterySpecs(4, CellSpecs(1500.0, 4.2), 0.35));
    const double initial_voltage = battery.getVoltageV();
    const double initial_temperature = battery.getTemperatureC();

    battery.setCurrentA(20.0);
    REQUIRE(battery.getVoltageV() < initial_voltage);
    battery.update(10000);
    const double heated_temperature = battery.getTemperatureC();
    REQUIRE(heated_temperature > initial_temperature);

    const double loaded_voltage = battery.getVoltageV();
    battery.setCurrentA(0.0);
    REQUIRE(battery.getVoltageV() > loaded_voltage);
    battery.update(10000);
    REQUIRE(battery.getTemperatureC() < heated_temperature);
    REQUIRE(battery.getTemperatureC() > initial_temperature);
    REQUIRE_THROWS_AS(battery.setCurrentA(-1.0), std::invalid_argument);
    REQUIRE_THROWS_AS(battery.setCurrentA(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
    REQUIRE_THROWS_AS(battery.update(-1), std::invalid_argument);
}

TEST_CASE("Measured GPS feedback is sampled and derived from GPS readings", "[SimulatedFeedback][GPS]") {
    auto simulation = makeSimulation();
    simulation->setGpsMeasurementSimulation(true, 42);
    REQUIRE(simulation->setTelemetryLogFile("separation_gps_telemetry.csv"));
    simulation->start();
    simulation->step(0.01);
    const auto sample = simulation->readSensors();
    simulation->step(0.01);
    const auto held = simulation->readSensors();
    simulation->stop();

    constexpr double meters_per_rad = 6378137.0;
    constexpr double radians_per_degree = 0.017453292519943295;
    REQUIRE(sample.position_enu_x_m == Catch::Approx(sample.gps_longitude_deg * radians_per_degree * meters_per_rad));
    REQUIRE(sample.position_enu_y_m == Catch::Approx(sample.gps_latitude_deg * radians_per_degree * meters_per_rad));
    REQUIRE(sample.position_enu_z_m == Catch::Approx(sample.gps_altitude_m));
    REQUIRE(sample.position_enu_x_m != 0.0);
    REQUIRE(held.gps_latitude_deg == sample.gps_latitude_deg);
    REQUIRE(held.gps_longitude_deg == sample.gps_longitude_deg);
    REQUIRE(held.gps_altitude_m == sample.gps_altitude_m);
    REQUIRE(held.position_enu_x_m == sample.position_enu_x_m);
}

TEST_CASE("Simulated load and GPS movement reach gateway sensor feedback", "[SimulatedFeedback][Gateway]") {
    auto simulation = makeSimulation();
    REQUIRE(simulation->setTelemetryLogFile("separation_feedback_telemetry.csv"));
    simulation->start();
    drone::runtime::GrpcSimulationGatewayService service(*simulation);
    virtDrone::runtime::Empty empty;
    virtDrone::runtime::SensorFrame initial;
    REQUIRE(service.ReadSensors(nullptr, &empty, &initial).ok());
    REQUIRE(initial.motor_temperature_c() == Catch::Approx(25.0).margin(0.01));

    virtDrone::runtime::ActuatorFrame commands;
    commands.set_desired_motor_rpm(16000.0);
    commands.set_common_motor_rpm(16000.0);
    for (int i = 0; i < 4; ++i) {
        commands.add_desired_motor_rpm_each(16000.0);
    }

    REQUIRE(service.ApplyActuators(nullptr, &commands, &empty).ok());

    virtDrone::runtime::StepRequest step;
    step.set_dt_s(0.01);
    for (int i = 0; i < 1200; ++i) {
        REQUIRE(service.Step(nullptr, &step, &empty).ok());
    }

    virtDrone::runtime::SensorFrame feedback;
    REQUIRE(service.ReadSensors(nullptr, &empty, &feedback).ok());
    simulation->stop();

    REQUIRE(feedback.motor_rpm_each_size() == 4);
    for (double rpm : feedback.motor_rpm_each()) {
        REQUIRE(rpm > 0.0);
    }
    REQUIRE(feedback.battery_soc_percent() < initial.battery_soc_percent());
    REQUIRE(feedback.battery_voltage_v() < initial.battery_voltage_v());
    REQUIRE(feedback.battery_current_a() > 0.0);
    REQUIRE(feedback.battery_temperature_c() > initial.battery_temperature_c());
    REQUIRE(feedback.gps_altitude_m() > initial.gps_altitude_m());
}

TEST_CASE("Simulator failsafe latches commands and spins down motors", "[SimulatedFeedback][Failsafe]") {
    auto simulation = makeSimulation();
    REQUIRE(simulation->setTelemetryLogFile("failsafe_feedback_telemetry.csv"));
    simulation->start();
    drone::runtime::GrpcSimulationGatewayService service(*simulation);
    virtDrone::runtime::Empty empty;
    virtDrone::runtime::ActuatorFrame commands;
    commands.set_desired_motor_rpm(10000.0);
    for (int i = 0; i < 4; ++i) commands.add_desired_motor_rpm_each(10000.0);
    REQUIRE(service.ApplyActuators(nullptr, &commands, &empty).ok());
    simulation->step(0.1);
    const double rpm = simulation->readSensors().motor_rpm;
    REQUIRE(rpm > 0.0);
    REQUIRE(service.EnterFailsafe(nullptr, &empty, &empty).ok());
    REQUIRE(service.ApplyActuators(nullptr, &commands, &empty).error_code() ==
            grpc::StatusCode::FAILED_PRECONDITION);
    simulation->step(0.1);
    REQUIRE(simulation->readSensors().motor_rpm < rpm);
    simulation->stop();
    simulation->start();
    REQUIRE(service.ApplyActuators(nullptr, &commands, &empty).ok());
    simulation->stop();
}

TEST_CASE("Ground lock prevents motor torque from changing attitude", "[SimulatedFeedback][Rotation]") {
    auto simulation = makeSimulation();
    REQUIRE(simulation->setTelemetryLogFile("ground_rotation_telemetry.csv"));
    simulation->start();
    drone::runtime::ActuatorFrame command;
    command.desired_motor_rpm_each = {1000.0, 0.0, 1000.0, 0.0};
    simulation->applyActuators(command);
    for (int i = 0; i < 50; ++i) simulation->step(0.01);
    const auto sensors = simulation->readSensors();
    simulation->stop();
    REQUIRE(sensors.altitude_m == Catch::Approx(0.0));
    REQUIRE(sensors.yaw_rad == Catch::Approx(0.0).margin(1e-12));
}

TEST_CASE("Simulator attitude follows motor torque rather than commanded attitude", "[SimulatedFeedback][Rotation]") {
    auto simulation = makeSimulation();
    REQUIRE(simulation->setTelemetryLogFile("rotation_feedback_telemetry.csv"));
    simulation->start();
    drone::runtime::ActuatorFrame command;
    command.desired_motor_rpm = 14000.0;
    command.desired_motor_rpm_each = {14000.0, 14000.0, 14000.0, 14000.0};
    command.desired_yaw_rad = 1.2;
    simulation->applyActuators(command);
    REQUIRE(simulation->readSensors().yaw_rad == Catch::Approx(0.0).margin(1e-12));
    for (int i = 0; i < 500; ++i) simulation->step(0.01);
    const auto balanced = simulation->readSensors();
    REQUIRE(balanced.altitude_m > 0.0);
    REQUIRE(balanced.yaw_rad == Catch::Approx(0.0).margin(1e-9));

    command.desired_motor_rpm_each = {15000.0, 10000.0, 15000.0, 10000.0};
    simulation->applyActuators(command);
    for (int i = 0; i < 20; ++i) simulation->step(0.01);
    const auto rotated = simulation->readSensors();
    simulation->stop();
    REQUIRE(rotated.yaw_rad > 0.0);
    REQUIRE(rotated.yaw_rad < 1.2);
    REQUIRE(rotated.roll_rad == Catch::Approx(0.0).margin(1e-9));
    REQUIRE(rotated.pitch_rad == Catch::Approx(0.0).margin(1e-9));
}

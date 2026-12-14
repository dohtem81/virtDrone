#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <stdexcept>
#include <string>
#include <vector>

#include "drone/runtime/simulation_gateway_grpc.h"

namespace {

virtDrone::runtime::SensorFrame makeSensorMessage() {
    virtDrone::runtime::SensorFrame frame;
    frame.set_altitude_m(1.0);
    frame.set_position_enu_x_m(2.0);
    frame.set_position_enu_y_m(3.0);
    frame.set_position_enu_z_m(4.0);
    frame.set_gps_latitude_deg(5.0);
    frame.set_gps_longitude_deg(6.0);
    frame.set_gps_altitude_m(7.0);
    frame.set_gps_velocity_north_mps(8.0);
    frame.set_gps_velocity_east_mps(9.0);
    frame.set_gps_velocity_down_mps(10.0);
    frame.set_battery_voltage_v(11.0);
    frame.set_battery_soc_percent(12.0);
    frame.set_motor_temperature_c(13.0);
    frame.set_motor_rpm(14.0);
    for (int i = 0; i < 4; ++i) {
        frame.add_motor_rpm_each(15.0 + i);
        frame.add_motor_temperature_c_each(19.0 + i);
    }
    frame.set_yaw_rad(23.0);
    frame.set_pitch_rad(24.0);
    frame.set_roll_rad(25.0);
    frame.set_battery_current_a(26.0);
    frame.set_battery_temperature_c(27.0);
    frame.set_timestamp_s(30.0);
    for (auto* health : {frame.mutable_gps_health(), frame.mutable_attitude_health(),
                         frame.mutable_battery_health(), frame.mutable_motor_health()}) {
        health->set_valid(true);
        health->set_sample_time_s(29.9);
    }
    return frame;
}

virtDrone::runtime::ActuatorFrame makeActuatorMessage() {
    virtDrone::runtime::ActuatorFrame frame;
    frame.set_desired_motor_rpm(1.0);
    frame.set_common_motor_rpm(2.0);
    for (int i = 0; i < 4; ++i) {
        frame.add_desired_motor_rpm_each(3.0 + i);
    }
    frame.set_yaw_control_rpm(7.0);
    frame.set_pitch_control_rpm(8.0);
    frame.set_roll_control_rpm(9.0);
    frame.set_desired_yaw_rad(10.0);
    frame.set_desired_pitch_rad(11.0);
    frame.set_desired_roll_rad(12.0);
    frame.set_target_altitude_m(13.0);
    frame.set_target_error_m(14.0);
    frame.set_p_component_rpm(15.0);
    frame.set_i_component_rpm(16.0);
    frame.set_d_component_rpm(17.0);
    frame.set_sensed_altitude_m(18.0);
    frame.set_sensed_position_enu_x_m(19.0);
    frame.set_sensed_position_enu_y_m(20.0);
    frame.set_sensed_position_enu_z_m(21.0);
    frame.set_sensed_gps_latitude_deg(22.0);
    frame.set_sensed_gps_longitude_deg(23.0);
    frame.set_sensed_gps_altitude_m(24.0);
    frame.set_sensed_gps_velocity_north_mps(25.0);
    frame.set_sensed_gps_velocity_east_mps(26.0);
    frame.set_sensed_gps_velocity_down_mps(27.0);
    frame.set_sensed_battery_voltage_v(28.0);
    frame.set_sensed_battery_soc_percent(29.0);
    frame.set_sensed_motor_temperature_c(30.0);
    frame.set_sensed_motor_rpm(31.0);
    frame.set_sensed_yaw_rad(32.0);
    frame.set_sensed_pitch_rad(33.0);
    frame.set_sensed_roll_rad(34.0);
    return frame;
}

class RecordingGateway final : public drone::runtime::SimulationGateway {
public:
    drone::runtime::SensorFrame readSensors() const override {
        events.push_back("read");
        if (fail_read) throw std::runtime_error("sensor failed");
        return sensors;
    }

    void applyActuators(const drone::runtime::ActuatorFrame& frame) override {
        events.push_back("apply");
        actuators = frame;
    }

    void enterFailsafe() override {
        events.push_back("failsafe");
        if (fail_failsafe) throw std::runtime_error("failsafe failed");
    }

    void step(double dt_s) override {
        events.push_back("step");
        step_dt_s = dt_s;
    }

    drone::runtime::SensorFrame sensors{};
    drone::runtime::ActuatorFrame actuators{};
    double step_dt_s = 0.0;
    mutable std::vector<std::string> events;
    bool fail_read = false;
    bool fail_failsafe = false;
};

}  // namespace

TEST_CASE("gRPC frame conversion preserves sensor and actuator data", "[GrpcGateway][Contract]") {
    const auto sensors = makeSensorMessage();
    const auto actuators = makeActuatorMessage();
    const auto decoded_sensors = drone::runtime::FromProto(sensors);
    const auto decoded_actuators = drone::runtime::FromProto(actuators);

    REQUIRE(decoded_sensors.gps_latitude_deg == Catch::Approx(5.0));
    REQUIRE(decoded_sensors.gps_longitude_deg == Catch::Approx(6.0));
    REQUIRE(decoded_sensors.gps_velocity_down_mps == Catch::Approx(10.0));
    REQUIRE(decoded_sensors.battery_voltage_v == Catch::Approx(11.0));
    REQUIRE(decoded_sensors.motor_rpm_each[3] == Catch::Approx(18.0));
    REQUIRE(decoded_sensors.motor_temperature_c_each[3] == Catch::Approx(22.0));
    REQUIRE(decoded_sensors.battery_current_a == Catch::Approx(26.0));
    REQUIRE(decoded_sensors.battery_temperature_c == Catch::Approx(27.0));
    REQUIRE(decoded_sensors.timestamp_s == Catch::Approx(30.0));
    REQUIRE(decoded_sensors.gps_health.valid);
    REQUIRE(decoded_sensors.gps_health.sample_time_s == Catch::Approx(29.9));
    REQUIRE(decoded_actuators.desired_motor_rpm_each[3] == Catch::Approx(6.0));
    REQUIRE(decoded_actuators.sensed_gps_latitude_deg == Catch::Approx(22.0));
    REQUIRE(decoded_actuators.sensed_gps_longitude_deg == Catch::Approx(23.0));
    REQUIRE(drone::runtime::ToProto(decoded_sensors).SerializeAsString() ==
            sensors.SerializeAsString());
    REQUIRE(drone::runtime::ToProto(decoded_actuators).SerializeAsString() ==
            actuators.SerializeAsString());
}

TEST_CASE("gRPC service forwards sensor samples, commands and simulation steps", "[GrpcGateway][Contract]") {
    RecordingGateway gateway;
    const auto expected_sensors = makeSensorMessage();
    const auto expected_actuators = makeActuatorMessage();
    gateway.sensors = drone::runtime::FromProto(expected_sensors);
    drone::runtime::GrpcSimulationGatewayService service(gateway);
    virtDrone::runtime::Empty empty;
    virtDrone::runtime::SensorFrame sensor_response;
    virtDrone::runtime::StepRequest step_request;
    step_request.set_dt_s(0.025);

    REQUIRE(service.ReadSensors(nullptr, &empty, &sensor_response).ok());
    REQUIRE(service.ApplyActuators(nullptr, &expected_actuators, &empty).ok());
    REQUIRE(service.Step(nullptr, &step_request, &empty).ok());
    REQUIRE(service.EnterFailsafe(nullptr, &empty, &empty).ok());
    step_request.set_dt_s(0.0);
    REQUIRE(service.Step(nullptr, &step_request, &empty).error_code() == grpc::StatusCode::INVALID_ARGUMENT);

    REQUIRE(sensor_response.SerializeAsString() == expected_sensors.SerializeAsString());
    REQUIRE(drone::runtime::ToProto(gateway.actuators).SerializeAsString() ==
            expected_actuators.SerializeAsString());
    REQUIRE(gateway.step_dt_s == Catch::Approx(0.025));
    const std::vector<std::string> expected_events{"read", "apply", "step", "failsafe"};
    REQUIRE(gateway.events == expected_events);
}

TEST_CASE("gRPC client surfaces unavailable transport", "[GrpcGateway][Contract]") {
    auto channel = grpc::CreateChannel("127.0.0.1:0", grpc::InsecureChannelCredentials());
    drone::runtime::GrpcSimulationGatewayClient client(channel);

    REQUIRE_THROWS_AS(client.readSensors(), std::runtime_error);
    REQUIRE_THROWS_AS(client.applyActuators(drone::runtime::ActuatorFrame{}), std::runtime_error);
    REQUIRE_THROWS_AS(client.step(0.01), std::runtime_error);
    REQUIRE_THROWS_AS(client.enterFailsafe(), std::runtime_error);
}

TEST_CASE("gRPC rejects missing health and reports gateway failures", "[GrpcGateway][Contract]") {
    auto message = makeSensorMessage();
    message.clear_gps_health();
    REQUIRE_FALSE(drone::runtime::FromProto(message).gps_health.valid);
    REQUIRE_FALSE(drone::runtime::sensorFrameError(drone::runtime::FromProto(message)).empty());

    RecordingGateway gateway;
    drone::runtime::GrpcSimulationGatewayService service(gateway);
    virtDrone::runtime::Empty empty;
    virtDrone::runtime::SensorFrame response;
    gateway.fail_read = true;
    gateway.fail_failsafe = true;
    REQUIRE(service.ReadSensors(nullptr, &empty, &response).error_code() == grpc::StatusCode::INTERNAL);
    REQUIRE(service.EnterFailsafe(nullptr, &empty, &empty).error_code() == grpc::StatusCode::INTERNAL);
}


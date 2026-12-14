#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <stdexcept>
#include <limits>
#include <string>
#include <vector>

#include "drone/runtime/real_drone.h"
#include "drone/runtime/control_session.h"

namespace {

using drone::runtime::ActuatorFrame;
using drone::runtime::SensorFrame;

SensorFrame healthyFrame(double timestamp_s = 0.0) {
    SensorFrame frame;
    frame.timestamp_s = timestamp_s;
    frame.gps_health = {true, timestamp_s};
    frame.attitude_health = {true, timestamp_s};
    frame.battery_health = {true, timestamp_s};
    frame.motor_health = {true, timestamp_s};
    frame.battery_soc_percent = 100.0;
    return frame;
}

class FrameSource final : public drone::runtime::SensorSource {
public:
    explicit FrameSource(std::vector<std::string>& events) : events_(events) {}

    SensorFrame readSensors() const override {
        events_.push_back("read");
        auto sample = frame;
        sample.timestamp_s = read_count_++ * 0.1;
        sample.gps_health.sample_time_s = sample.timestamp_s;
        sample.attitude_health.sample_time_s = sample.timestamp_s;
        sample.battery_health.sample_time_s = sample.timestamp_s;
        sample.motor_health.sample_time_s = sample.timestamp_s;
        return sample;
    }

    SensorFrame frame = healthyFrame();

private:
    std::vector<std::string>& events_;
    mutable unsigned read_count_ = 0;
};

class DeviceLikeSource final : public drone::runtime::SensorSource {
public:
    explicit DeviceLikeSource(std::vector<std::string>& events) : events_(events) {}

    SensorFrame readSensors() const override {
        events_.push_back("read");
        SensorFrame frame = healthyFrame();
        frame.altitude_m = altitude_cm / 100.0;
        frame.yaw_rad = yaw_millirad / 1000.0;
        return frame;
    }

    double altitude_cm = 0.0;
    double yaw_millirad = 0.0;

private:
    std::vector<std::string>& events_;
};

class RecordingSink final : public drone::runtime::ActuatorSink {
public:
    explicit RecordingSink(std::vector<std::string>& events) : events_(events) {}

    void applyActuators(const ActuatorFrame& frame) override {
        events_.push_back("apply");
        if (fail_apply) throw std::runtime_error("actuator failed");
        frames.push_back(frame);
    }

    void enterFailsafe() override {
        events_.push_back("failsafe");
        if (fail_failsafe) throw std::runtime_error("failsafe unavailable");
    }

    std::vector<ActuatorFrame> frames;
    bool fail_apply = false;
    bool fail_failsafe = false;

private:
    std::vector<std::string>& events_;
};

class FailingSource final : public drone::runtime::SensorSource {
public:
    SensorFrame readSensors() const override {
        throw std::runtime_error("sensor read failed");
    }
};

class SnapshotSource final : public drone::runtime::SensorSource {
public:
    explicit SnapshotSource(std::vector<std::string>& events) : events_(events) {}
    SensorFrame readSensors() const override {
        events_.push_back("read");
        return frame;
    }
    SensorFrame frame = healthyFrame();
private:
    std::vector<std::string>& events_;
};

int runSession(drone::runtime::SensorSource& source, drone::runtime::ActuatorSink& sink,
               const std::function<void(double)>& advance, double dt_s = 0.1) {
    const auto source_dir = std::filesystem::path(VIRTD_SOURCE_DIR);
    const auto log_dir = std::filesystem::current_path() / "control_session_contract_logs";
    std::filesystem::create_directories(log_dir);
    const int result = drone::runtime::RunControlSession(
        source, sink, advance,
        (source_dir / "config" / "altitude_controller.yaml").string(),
        (source_dir / "config" / "attitude_controller.yaml").string(),
        (source_dir / "config" / "missions" / "hover_and_land.yaml").string(),
        2, dt_s, log_dir);
    std::filesystem::remove(log_dir / "control_events.log");
    std::filesystem::remove(log_dir);
    return result;
}

drone::runtime::RealDrone makeController() {
    drone::model::components::AltitudeController altitude(
        0.0, 1.0, 100.0, 0.0, 5000.0, 0.0, false, false, 0.5);
    drone::runtime::RealDrone controller(altitude);
    controller.setPositionControlEnabled(false);
    controller.setTargetAltitude(10.0);
    controller.setTargetYaw(0.3);
    controller.setAttitudeGains(100.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    return controller;
}

}  // namespace

TEST_CASE("Control accepts equivalent samples from independent sensor adapters", "[ControlBackend][Contract]") {
    std::vector<std::string> simulation_events;
    std::vector<std::string> device_events;
    FrameSource simulation_source(simulation_events);
    DeviceLikeSource device_source(device_events);
    RecordingSink simulation_sink(simulation_events);
    RecordingSink device_sink(device_events);
    auto simulation_controller = makeController();
    auto device_controller = makeController();

    simulation_source.frame.altitude_m = 2.0;
    simulation_source.frame.yaw_rad = 0.1;
    device_source.altitude_cm = 200.0;
    device_source.yaw_millirad = 100.0;
    simulation_controller.update(0.1, simulation_source, simulation_sink);
    device_controller.update(0.1, device_source, device_sink);

    simulation_source.frame.altitude_m = 4.0;
    simulation_source.frame.yaw_rad = -0.1;
    device_source.altitude_cm = 400.0;
    device_source.yaw_millirad = -100.0;
    simulation_controller.update(0.1, simulation_source, simulation_sink);
    device_controller.update(0.1, device_source, device_sink);

    const std::vector<std::string> expected_events{"read", "apply", "read", "apply"};
    REQUIRE(simulation_events == expected_events);
    REQUIRE(device_events == expected_events);
    REQUIRE(simulation_sink.frames.size() == 2);
    REQUIRE(device_sink.frames.size() == 2);

    for (std::size_t i = 0; i < simulation_sink.frames.size(); ++i) {
        const auto& simulated = simulation_sink.frames[i];
        const auto& device = device_sink.frames[i];
        REQUIRE(device.common_motor_rpm == Catch::Approx(simulated.common_motor_rpm));
        REQUIRE(device.yaw_control_rpm == Catch::Approx(simulated.yaw_control_rpm));
        REQUIRE(device.sensed_altitude_m == Catch::Approx(simulated.sensed_altitude_m));
        REQUIRE(device.sensed_yaw_rad == Catch::Approx(simulated.sensed_yaw_rad));
        for (std::size_t motor = 0; motor < drone::runtime::kMotorCount; ++motor) {
            REQUIRE(device.desired_motor_rpm_each[motor] ==
                    Catch::Approx(simulated.desired_motor_rpm_each[motor]));
        }
    }

    REQUIRE(simulation_sink.frames[0].common_motor_rpm == Catch::Approx(5800.0));
    REQUIRE(simulation_sink.frames[1].common_motor_rpm == Catch::Approx(5600.0));
    REQUIRE(simulation_sink.frames[0].yaw_control_rpm == Catch::Approx(20.0));
    REQUIRE(simulation_sink.frames[1].yaw_control_rpm == Catch::Approx(40.0));
}

TEST_CASE("Control does not actuate when its sensor source fails", "[ControlBackend][Contract]") {
    std::vector<std::string> events;
    FailingSource source;
    RecordingSink sink(events);
    auto controller = makeController();

    REQUIRE_THROWS_AS(controller.update(0.1, source, sink), std::runtime_error);
    REQUIRE(sink.frames.empty());
    REQUIRE(events.empty());
}

TEST_CASE("Control rejects invalid time steps before reading or actuating", "[ControlBackend][Contract]") {
    std::vector<std::string> events;
    FrameSource source(events);
    RecordingSink sink(events);
    auto controller = makeController();

    REQUIRE_THROWS_AS(controller.update(0.0, source, sink), std::invalid_argument);
    REQUIRE_THROWS_AS(controller.update(std::numeric_limits<double>::quiet_NaN(), source, sink),
                      std::invalid_argument);
    REQUIRE(events.empty());
}

TEST_CASE("Yaw control uses the shortest rotation across the angle boundary", "[ControlBackend][Contract]") {
    std::vector<std::string> events;
    RecordingSink sink(events);
    auto controller = makeController();
    controller.setTargetYaw(3.13);
    controller.setAttitudeGains(100.0, 10.0, 0.0, 0.0, 0.0, 0.0);
    auto frame = healthyFrame();
    frame.yaw_rad = -3.13;
    controller.update(0.1, frame, sink);
    REQUIRE(sink.frames.back().yaw_control_rpm == Catch::Approx(-4.6370614359));
    frame.yaw_rad = 3.13;
    controller.update(0.1, frame, sink);
    REQUIRE(sink.frames.back().yaw_control_rpm == Catch::Approx(2.3185307179));

    auto other = makeController();
    other.setTargetYaw(0.0);
    other.setAttitudeGains(100.0, 10.0, 0.0, 0.0, 0.0, 0.0);
    frame.yaw_rad = 3.13;
    other.update(0.1, frame, sink);
    frame.yaw_rad = -3.13;
    other.update(0.1, frame, sink);
    REQUIRE(sink.frames.back().yaw_control_rpm == Catch::Approx(310.6814692821));
}

TEST_CASE("Control session uses one sensor snapshot per mission tick", "[ControlBackend][Session]") {
    std::vector<std::string> events;
    FrameSource source(events);
    source.frame.altitude_m = 2.0;
    RecordingSink sink(events);
    const auto source_dir = std::filesystem::path(VIRTD_SOURCE_DIR);
    const auto log_dir = std::filesystem::current_path() / "control_session_contract_logs";
    std::filesystem::create_directories(log_dir);
    const int result = drone::runtime::RunControlSession(
        source, sink, [&events](double) { events.push_back("advance"); },
        (source_dir / "config" / "altitude_controller.yaml").string(),
        (source_dir / "config" / "attitude_controller.yaml").string(),
        (source_dir / "config" / "missions" / "hover_and_land.yaml").string(),
        2, 0.1, log_dir);
    std::filesystem::remove(log_dir / "control_events.log");
    std::filesystem::remove(log_dir);

    const std::vector<std::string> expected{"read", "apply", "advance", "read", "apply", "advance"};
    REQUIRE(result == 0);
    REQUIRE(events == expected);
    REQUIRE(sink.frames.size() == 2);
    REQUIRE(sink.frames[0].sensed_altitude_m == Catch::Approx(2.0));
    REQUIRE(sink.frames[1].sensed_altitude_m == Catch::Approx(2.0));
}

TEST_CASE("Control session enters failsafe on invalid feedback and runtime faults", "[ControlBackend][Failsafe]") {
    std::vector<std::string> events;
    SnapshotSource source(events);
    RecordingSink sink(events);
    bool advance_fails = false;
    std::vector<std::string> expected{"read", "failsafe"};

    SECTION("missing sensor validity") {
        source.frame.gps_health.valid = false;
    }
    SECTION("stale sensor") {
        source.frame = healthyFrame(2.0);
        source.frame.gps_health.sample_time_s = 0.0;
    }
    SECTION("future sensor timestamp") {
        source.frame.gps_health.sample_time_s = 1.0;
    }
    SECTION("non-finite measurement") {
        source.frame.yaw_rad = std::numeric_limits<double>::quiet_NaN();
    }
    SECTION("invalid battery measurement") {
        source.frame.battery_soc_percent = 101.0;
    }
    SECTION("critical battery") {
        source.frame.battery_soc_percent = 5.0;
    }
    SECTION("sensor clock stops") {
        expected = {"read", "apply", "advance", "read", "failsafe"};
    }
    SECTION("actuator failure") {
        sink.fail_apply = true;
        expected = {"read", "apply", "failsafe"};
    }
    SECTION("advance failure") {
        advance_fails = true;
        expected = {"read", "apply", "advance", "failsafe"};
    }
    SECTION("failsafe request also fails") {
        source.frame.attitude_health.valid = false;
        sink.fail_failsafe = true;
    }

    const int result = runSession(source, sink, [&](double) {
        events.push_back("advance");
        if (advance_fails) throw std::runtime_error("advance failed");
    });
    REQUIRE(result != 0);
    REQUIRE(events == expected);
}

TEST_CASE("Control session requests failsafe when the sensor source fails", "[ControlBackend][Failsafe]") {
    std::vector<std::string> events;
    FailingSource source;
    RecordingSink sink(events);
    REQUIRE(runSession(source, sink, [](double) {}) != 0);
    REQUIRE(events == std::vector<std::string>{"failsafe"});
}

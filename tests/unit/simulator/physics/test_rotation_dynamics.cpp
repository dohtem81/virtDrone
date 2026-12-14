#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "simulator/physics/rotation_dynamics.h"

using drone::simulator::physics::RotationState;
using drone::simulator::physics::integrateRotation;
using drone::simulator::physics::rotationAttitude;

TEST_CASE("Balanced motors produce no rotational acceleration", "[RotationDynamics]") {
    RotationState state;
    integrateRotation(state, {10.0, 10.0, 10.0, 10.0}, {1.0, 1.0, 1.0, 1.0}, 0.1);
    const auto attitude = rotationAttitude(state);
    REQUIRE(attitude.roll_rad == Catch::Approx(0.0).margin(1e-12));
    REQUIRE(attitude.pitch_rad == Catch::Approx(0.0).margin(1e-12));
    REQUIRE(attitude.yaw_rad == Catch::Approx(0.0).margin(1e-12));
}

TEST_CASE("X-frame motor differentials drive the corresponding body axes", "[RotationDynamics]") {
    RotationState state;
    SECTION("roll") {
        integrateRotation(state, {12.0, 8.0, 8.0, 12.0}, {1.0, 1.0, 1.0, 1.0}, 0.1);
        REQUIRE(rotationAttitude(state).roll_rad > 0.0);
        REQUIRE(rotationAttitude(state).pitch_rad == Catch::Approx(0.0).margin(1e-12));
        REQUIRE(rotationAttitude(state).yaw_rad == Catch::Approx(0.0).margin(1e-12));
    }
    SECTION("pitch") {
        integrateRotation(state, {8.0, 8.0, 12.0, 12.0}, {1.0, 1.0, 1.0, 1.0}, 0.1);
        REQUIRE(rotationAttitude(state).pitch_rad > 0.0);
        REQUIRE(rotationAttitude(state).roll_rad == Catch::Approx(0.0).margin(1e-12));
        REQUIRE(rotationAttitude(state).yaw_rad == Catch::Approx(0.0).margin(1e-12));
    }
    SECTION("yaw") {
        integrateRotation(state, {10.0, 10.0, 10.0, 10.0}, {1.2, 0.8, 1.2, 0.8}, 0.1);
        REQUIRE(rotationAttitude(state).yaw_rad > 0.0);
        REQUIRE(rotationAttitude(state).roll_rad == Catch::Approx(0.0).margin(1e-12));
        REQUIRE(rotationAttitude(state).pitch_rad == Catch::Approx(0.0).margin(1e-12));
    }
}

TEST_CASE("Rotational integration is consistent across step subdivisions", "[RotationDynamics]") {
    RotationState single;
    RotationState divided;
    const std::array<double, 4> thrust{12.0, 8.0, 8.0, 12.0};
    const std::array<double, 4> torque{1.0, 1.0, 1.0, 1.0};
    integrateRotation(single, thrust, torque, 0.2);
    for (int i = 0; i < 20; ++i) {
        integrateRotation(divided, thrust, torque, 0.01);
    }
    REQUIRE(rotationAttitude(single).roll_rad == Catch::Approx(rotationAttitude(divided).roll_rad).margin(1e-12));
    REQUIRE(single.angular_velocity_body_rad_s.x ==
            Catch::Approx(divided.angular_velocity_body_rad_s.x).margin(1e-12));
}

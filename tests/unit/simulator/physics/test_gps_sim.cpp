#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "simulator/physics/gps_sim.h"

namespace {

constexpr double kEarthRadiusM = 6378137.0;
constexpr double kRadToDeg = 57.29577951308232;

}  // namespace

TEST_CASE("GPSSim converts ENU position to geodetic using reference", "[GPSSim]") {
    const drone::model::components::GPSSensorSpecs specs;
    drone::simulator::physics::GPSSim gps("sim-gps", specs);

    const drone::Position3D reference(10.0, 20.0, 100.0);
    gps.setReferenceGeodetic(reference);

    const drone::Vector3 position_enu_m(10.0, 20.0, 30.0);
    const drone::Vector3 velocity_enu_mps(1.0, 2.0, 3.0);
    gps.setPerfectEnuState(position_enu_m, velocity_enu_mps);

    const auto position = gps.getPosition();
    const auto velocity = gps.getVelocity();

    const double expected_lat_deg = reference.latitude_deg + (20.0 / kEarthRadiusM) * kRadToDeg;
    const double expected_lon_deg = reference.longitude_deg + (10.0 / (kEarthRadiusM * std::cos(reference.latitude_deg * 0.017453292519943295))) * kRadToDeg;

    REQUIRE(position.latitude_deg == Catch::Approx(expected_lat_deg).margin(1e-9));
    REQUIRE(position.longitude_deg == Catch::Approx(expected_lon_deg).margin(1e-9));
    REQUIRE(position.altitude_m == Catch::Approx(130.0).margin(1e-9));

    REQUIRE(velocity.north_mps == Catch::Approx(2.0).margin(1e-9));
    REQUIRE(velocity.east_mps == Catch::Approx(1.0).margin(1e-9));
    REQUIRE(velocity.down_mps == Catch::Approx(-3.0).margin(1e-9));
}

TEST_CASE("GPSSim setAltitudeM keeps latitude/longitude unchanged", "[GPSSim]") {
    const drone::model::components::GPSSensorSpecs specs;
    drone::simulator::physics::GPSSim gps("sim-gps", specs);

    gps.setReferenceGeodetic(drone::Position3D(10.0, 20.0, 0.0));
    gps.setPerfectEnuState(drone::Vector3(5.0, 8.0, 2.0), drone::Vector3());

    const auto before = gps.getPosition();
    gps.setAltitudeM(42.0);
    const auto after = gps.getPosition();

    REQUIRE(after.latitude_deg == Catch::Approx(before.latitude_deg).margin(1e-12));
    REQUIRE(after.longitude_deg == Catch::Approx(before.longitude_deg).margin(1e-12));
    REQUIRE(after.altitude_m == Catch::Approx(42.0).margin(1e-12));
}

TEST_CASE("GPSSim samples reproducible noisy position and velocity at its configured rate", "[GPSSim]") {
    const drone::model::components::GPSSensorSpecs specs(2.0, 3.0, 0.5, 5);
    drone::simulator::physics::GPSSim first("first", specs);
    drone::simulator::physics::GPSSim second("second", specs);
    first.setMeasurementSimulation(true, 123);
    second.setMeasurementSimulation(true, 123);

    const drone::Vector3 position(10.0, 20.0, 30.0);
    const drone::Vector3 velocity(1.0, 2.0, 3.0);
    first.updateFromEnu(position, velocity, 0.01);
    second.updateFromEnu(position, velocity, 0.01);
    const auto sample = first.getPosition();
    const auto sample_velocity = first.getVelocity();
    REQUIRE(second.getPosition().latitude_deg == sample.latitude_deg);
    REQUIRE(second.getVelocity().east_mps == sample_velocity.east_mps);

    first.updateFromEnu(drone::Vector3(100.0, 200.0, 300.0), velocity, 0.1);
    REQUIRE(first.getPosition().latitude_deg == sample.latitude_deg);
    REQUIRE(first.getPosition().altitude_m == sample.altitude_m);
    first.updateFromEnu(drone::Vector3(100.0, 200.0, 300.0), velocity, 0.1);
    REQUIRE(first.getPosition().altitude_m > 280.0);
    REQUIRE(first.getPosition().latitude_deg != sample.latitude_deg);
}

TEST_CASE("GPSSim does not resample immediately after a rounded sample boundary", "[GPSSim]") {
    const drone::model::components::GPSSensorSpecs specs(2.0, 3.0, 0.5, 5);
    drone::simulator::physics::GPSSim gps("gps", specs);
    gps.setMeasurementSimulation(true, 123);
    gps.updateFromEnu(drone::Vector3(), drone::Vector3(), 0.0);
    gps.updateFromEnu(drone::Vector3(10.0, 0.0, 0.0), drone::Vector3(), 0.2 - 1e-14);
    const auto sample = gps.getPosition();
    gps.updateFromEnu(drone::Vector3(100.0, 0.0, 0.0), drone::Vector3(), 0.001);
    REQUIRE(gps.getPosition().longitude_deg == sample.longitude_deg);
}

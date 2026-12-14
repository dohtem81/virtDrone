#include "simulator/physics/gps_sim.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace drone::simulator::physics {

namespace {
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kDegToRad = 0.017453292519943295;
constexpr double kRadToDeg = 57.29577951308232;
constexpr double kMinCosLatitude = 1.0e-6;
}  // namespace

void GPSSim::setAltitudeM(double altitude_m) {
    Position3D pos = getPosition();
    pos.altitude_m = altitude_m;
    setPosition(pos);
}

void GPSSim::setReferenceGeodetic(const drone::Position3D& reference_position) {
    reference_position_ = reference_position;
}

void GPSSim::setMeasurementSimulation(bool enabled, std::uint32_t seed) {
    const auto specs = getSpecs();
    if (enabled && (specs.update_rate_hz <= 0 ||
                    !std::isfinite(specs.horizontal_accuracy_m) || specs.horizontal_accuracy_m < 0.0 ||
                    !std::isfinite(specs.vertical_accuracy_m) || specs.vertical_accuracy_m < 0.0 ||
                    !std::isfinite(specs.velocity_accuracy_mps) || specs.velocity_accuracy_mps < 0.0)) {
        throw std::invalid_argument("Invalid simulated GPS measurement specifications");
    }
    measurement_simulation_enabled_ = enabled;
    has_measurement_ = false;
    measurement_age_s_ = 0.0;
    setStatus(drone::model::sensors::SensorStatus::INACTIVE);
    rng_.seed(seed);
    standard_normal_.reset();
    time_until_sample_s_ = 0.0;
}

void GPSSim::updateFromEnu(const drone::Vector3& position_enu_m, const drone::Vector3& velocity_enu_mps,
                           double dt_s) {
    if (!std::isfinite(dt_s) || dt_s < 0.0) {
        throw std::invalid_argument("GPS update time must be finite and non-negative");
    }
    measurement_age_s_ += dt_s;
    if (!measurement_simulation_enabled_) {
        setPerfectEnuState(position_enu_m, velocity_enu_mps);
        return;
    }

    time_until_sample_s_ -= dt_s;
    if (time_until_sample_s_ > 1e-12) {
        return;
    }
    const auto specs = getSpecs();
    const double interval_s = 1.0 / static_cast<double>(specs.update_rate_hz);
    const double overdue_s = std::max(0.0, -time_until_sample_s_);
    time_until_sample_s_ += (std::floor(overdue_s / interval_s) + 1.0) * interval_s;

    drone::Vector3 measured_position = position_enu_m;
    measured_position.x += standard_normal_(rng_) * specs.horizontal_accuracy_m;
    measured_position.y += standard_normal_(rng_) * specs.horizontal_accuracy_m;
    measured_position.z += standard_normal_(rng_) * specs.vertical_accuracy_m;
    drone::Vector3 measured_velocity = velocity_enu_mps;
    measured_velocity.x += standard_normal_(rng_) * specs.velocity_accuracy_mps;
    measured_velocity.y += standard_normal_(rng_) * specs.velocity_accuracy_mps;
    measured_velocity.z += standard_normal_(rng_) * specs.velocity_accuracy_mps;
    setPerfectEnuState(measured_position, measured_velocity);
    setStatus(drone::model::sensors::SensorStatus::ACTIVE);
    setSatelliteCount(specs.max_satellites);
}

void GPSSim::setPerfectEnuState(const drone::Vector3& position_enu_m, const drone::Vector3& velocity_enu_mps) {
    const double ref_lat_rad = reference_position_.latitude_deg * kDegToRad;
    const double cos_ref_lat = std::max(kMinCosLatitude, std::abs(std::cos(ref_lat_rad)));

    const double delta_lat_rad = position_enu_m.y / kEarthRadiusM;
    const double delta_lon_rad = position_enu_m.x / (kEarthRadiusM * cos_ref_lat);

    Position3D position;
    position.latitude_deg = reference_position_.latitude_deg + delta_lat_rad * kRadToDeg;
    position.longitude_deg = reference_position_.longitude_deg + delta_lon_rad * kRadToDeg;
    position.altitude_m = reference_position_.altitude_m + position_enu_m.z;
    setPosition(position);

    Velocity3D velocity;
    velocity.north_mps = velocity_enu_mps.y;
    velocity.east_mps = velocity_enu_mps.x;
    velocity.down_mps = -velocity_enu_mps.z;
    setVelocity(velocity);
    has_measurement_ = true;
    measurement_age_s_ = 0.0;
    setStatus(drone::model::sensors::SensorStatus::ACTIVE);
}

}  // namespace drone::simulator::physics

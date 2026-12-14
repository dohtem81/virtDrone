#ifndef GPS_SIM_H
#define GPS_SIM_H

#include "drone/model/components/gps_module_base.h"
#include "drone/drone_data_types.h"

#include <cstdint>
#include <random>

namespace drone::simulator::physics {

class GPSSim final : public drone::model::components::GPSModule_base {
public:
    GPSSim(const std::string& name, const drone::model::components::GPSSensorSpecs& specs)
        : GPSModule_base(name, specs) {}

    void update() override {}
    void setAltitudeM(double altitude_m);
    void setReferenceGeodetic(const drone::Position3D& reference_position);
    const drone::Position3D& getReferenceGeodetic() const { return reference_position_; }
    bool hasMeasurement() const { return has_measurement_; }
    double measurementAgeS() const { return measurement_age_s_; }
    void setPerfectEnuState(const drone::Vector3& position_enu_m, const drone::Vector3& velocity_enu_mps);
    void setMeasurementSimulation(bool enabled, std::uint32_t seed = 42);
    void updateFromEnu(const drone::Vector3& position_enu_m, const drone::Vector3& velocity_enu_mps,
                       double dt_s);

private:
    drone::Position3D reference_position_{};
    bool measurement_simulation_enabled_ = false;
    bool has_measurement_ = false;
    double measurement_age_s_ = 0.0;
    double time_until_sample_s_ = 0.0;
    std::mt19937 rng_{42};
    std::normal_distribution<double> standard_normal_{0.0, 1.0};
};

}  // namespace drone::simulator::physics

#endif  // GPS_SIM_H

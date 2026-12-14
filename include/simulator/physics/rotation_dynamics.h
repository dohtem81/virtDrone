#ifndef SIMULATOR_PHYSICS_ROTATION_DYNAMICS_H
#define SIMULATOR_PHYSICS_ROTATION_DYNAMICS_H

#include <array>

#include "drone/drone_data_types.h"

namespace drone::simulator::physics {

struct RotationState {
    std::array<double, 4> orientation{1.0, 0.0, 0.0, 0.0};
    drone::Vector3 angular_velocity_body_rad_s{};
};

struct RotationParams {
    double arm_length_m = 0.25;
    drone::Vector3 inertia_kg_m2{0.02, 0.02, 0.04};
    double damping_nm_per_rad_s = 0.02;
};

void integrateRotation(RotationState& state, const std::array<double, 4>& thrust_n,
                       const std::array<double, 4>& reaction_torque_nm, double dt_s,
                       const RotationParams& params = {});
drone::AttitudeYPR rotationAttitude(const RotationState& state);

}  // namespace drone::simulator::physics

#endif  // SIMULATOR_PHYSICS_ROTATION_DYNAMICS_H

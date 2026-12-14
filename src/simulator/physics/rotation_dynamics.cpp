#include "simulator/physics/rotation_dynamics.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace drone::simulator::physics {

void integrateRotation(RotationState& state, const std::array<double, 4>& thrust_n,
                       const std::array<double, 4>& reaction_torque_nm, double dt_s,
                       const RotationParams& params) {
    const auto finite_positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto valid_force = [](double value) { return std::isfinite(value) && value >= 0.0; };
    if (!finite_positive(dt_s) || dt_s > 1.0 || !finite_positive(params.arm_length_m) ||
        !finite_positive(params.inertia_kg_m2.x) || !finite_positive(params.inertia_kg_m2.y) ||
        !finite_positive(params.inertia_kg_m2.z) ||
        !std::isfinite(params.damping_nm_per_rad_s) || params.damping_nm_per_rad_s < 0.0 ||
        !std::all_of(thrust_n.begin(), thrust_n.end(), valid_force) ||
        !std::all_of(reaction_torque_nm.begin(), reaction_torque_nm.end(), valid_force)) {
        throw std::invalid_argument("Invalid rotational dynamics input");
    }

    constexpr double inv_sqrt_two = 0.7071067811865476;
    const double arm = params.arm_length_m * inv_sqrt_two;
    const drone::Vector3 torque(
        arm * (thrust_n[0] - thrust_n[1] - thrust_n[2] + thrust_n[3]),
        arm * (-thrust_n[0] - thrust_n[1] + thrust_n[2] + thrust_n[3]),
        reaction_torque_nm[0] - reaction_torque_nm[1] +
            reaction_torque_nm[2] - reaction_torque_nm[3]);
    const int steps = static_cast<int>(std::ceil(dt_s / 0.005));
    const double h = dt_s / static_cast<double>(steps);
    for (int i = 0; i < steps; ++i) {
        auto& omega = state.angular_velocity_body_rad_s;
        const auto old_omega = omega;
        omega.x += h * (torque.x - params.damping_nm_per_rad_s * omega.x -
                        (params.inertia_kg_m2.z - params.inertia_kg_m2.y) * omega.y * omega.z) /
                   params.inertia_kg_m2.x;
        omega.y += h * (torque.y - params.damping_nm_per_rad_s * old_omega.y -
                        (params.inertia_kg_m2.x - params.inertia_kg_m2.z) * old_omega.z * old_omega.x) /
                   params.inertia_kg_m2.y;
        omega.z += h * (torque.z - params.damping_nm_per_rad_s * old_omega.z -
                        (params.inertia_kg_m2.y - params.inertia_kg_m2.x) * old_omega.x * old_omega.y) /
                   params.inertia_kg_m2.z;

        const drone::Vector3 average = (old_omega + omega) * 0.5;
        const double magnitude = std::sqrt(average.x * average.x + average.y * average.y + average.z * average.z);
        const double half_angle = magnitude * h * 0.5;
        const double scale = magnitude > 0.0 ? std::sin(half_angle) / magnitude : 0.0;
        const double dw = std::cos(half_angle);
        const double dx = average.x * scale;
        const double dy = average.y * scale;
        const double dz = average.z * scale;
        const auto q = state.orientation;
        state.orientation = {
            q[0] * dw - q[1] * dx - q[2] * dy - q[3] * dz,
            q[0] * dx + q[1] * dw + q[2] * dz - q[3] * dy,
            q[0] * dy - q[1] * dz + q[2] * dw + q[3] * dx,
            q[0] * dz + q[1] * dy - q[2] * dx + q[3] * dw};
        const double norm = std::sqrt(
            state.orientation[0] * state.orientation[0] + state.orientation[1] * state.orientation[1] +
            state.orientation[2] * state.orientation[2] + state.orientation[3] * state.orientation[3]);
        if (!finite_positive(norm) || !std::isfinite(omega.x) ||
            !std::isfinite(omega.y) || !std::isfinite(omega.z)) {
            throw std::runtime_error("Rotational dynamics became non-finite");
        }
        for (auto& component : state.orientation) component /= norm;
    }
}

drone::AttitudeYPR rotationAttitude(const RotationState& state) {
    const auto& q = state.orientation;
    const double roll = std::atan2(2.0 * (q[0] * q[1] + q[2] * q[3]),
                                   1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
    const double pitch = std::asin(std::clamp(2.0 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0));
    const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                  1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    return {yaw, pitch, roll};
}

}  // namespace drone::simulator::physics

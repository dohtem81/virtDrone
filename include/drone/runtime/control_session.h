#ifndef DRONE_RUNTIME_CONTROL_SESSION_H
#define DRONE_RUNTIME_CONTROL_SESSION_H

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>

#include "drone/runtime/real_drone.h"

namespace drone::runtime {

class SimulationGateway;

int RunControlSession(
    SensorSource& sensor_source,
    ActuatorSink& actuator_sink,
    const std::function<void(double)>& advance,
    const std::string& altitude_config_file,
    const std::string& attitude_config_file,
    const std::string& mission_file,
    uint64_t steps,
    double dt_s,
    const std::filesystem::path& logs_dir);

int RunControlSession(
    SimulationGateway& gateway,
    const std::string& altitude_config_file,
    const std::string& attitude_config_file,
    const std::string& mission_file,
    uint64_t steps,
    double dt_s,
    const std::filesystem::path& logs_dir);

}  // namespace drone::runtime

#endif  // DRONE_RUNTIME_CONTROL_SESSION_H
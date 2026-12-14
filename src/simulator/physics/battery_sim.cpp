#include "simulator/physics/battery_sim.h"

#include "simulator/physics/battery_cell_physics.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace drone::simulator::physics {

BatterySim::BatterySim(const std::string& name, const drone::model::components::BatterySpecs& specs,
                       const BatteryModelParams& model)
    : name_(name), specs_(specs), model_(model), temperature_c_(model.ambient_temperature_c) {
    if (specs_.cells <= 0 || !std::isfinite(specs_.cell_specs.capacity_mah) ||
        specs_.cell_specs.capacity_mah <= 0.0 || !std::isfinite(specs_.cell_specs.nominal_voltage_v) ||
        specs_.cell_specs.nominal_voltage_v <= 0.0 ||
        !std::isfinite(model_.cell_resistance_ohm) || model_.cell_resistance_ohm < 0.0 ||
        !std::isfinite(model_.thermal_capacity_j_per_c) || model_.thermal_capacity_j_per_c <= 0.0 ||
        !std::isfinite(model_.cooling_w_per_c) || model_.cooling_w_per_c <= 0.0 ||
        !std::isfinite(model_.ambient_temperature_c)) {
        throw std::invalid_argument("Invalid battery specifications or model parameters");
    }
    cells_.reserve(specs_.cells);
    for (int i = 0; i < specs_.cells; ++i) {
        cells_.emplace_back(
            "Cell_" + std::to_string(i + 1),
            specs_.cell_specs.capacity_mah,
            specs_.cell_specs.nominal_voltage_v);
    }
}

std::string BatterySim::getName() const {
    return name_;
}

double BatterySim::getVoltageV() const {
    double total_voltage = 0.0;
    for (const auto& cell : cells_) {
        total_voltage += (cell.getCapacityMah() < 0.1 ? 0.0 : cell.getVoltageV()); // If capacity is very low, consider voltage to be 0 to simulate cutoff
    }
    const double resistance = model_.cell_resistance_ohm * static_cast<double>(cells_.size());
    return std::max(0.0, total_voltage - getCurrentA() * resistance);
}

double BatterySim::getCurrentA() const {
    if (cells_.empty()) {
        return 0.0;
    }
    return cells_.front().getCurrentA();
}

double BatterySim::getStateOfChargePercent() const {
    if (cells_.empty()) {
        return 0.0;
    }

    double total_soc = 0.0;
    for (const auto& cell : cells_) {
        total_soc += cell.getStateOfChargePercent();
    }
    return total_soc / cells_.size();
}

double BatterySim::getRemainingCapacityMah() const {
    if (cells_.empty()) {
        return 0.0;
    }

    double total_capacity = 0.0;
    for (const auto& cell : cells_) {
        total_capacity += cell.getRemainingCapacityMah();
    }
    return total_capacity / cells_.size();
}

double BatterySim::getRemainingEnergyWh() const {
    double total_energy_wh = 0.0;
    for (const auto& cell : cells_) {
        total_energy_wh += (cell.getRemainingCapacityMah() / 1000.0) * cell.getVoltageV();
    }
    return total_energy_wh;
}

double BatterySim::getWeightKg() const {
    return specs_.weight_kg;
}

double BatterySim::getTemperatureC() const {
    return temperature_c_;
}

void BatterySim::setCurrentA(double current_a) {
    if (!std::isfinite(current_a) || current_a < 0.0) {
        throw std::invalid_argument("Battery discharge current must be finite and non-negative");
    }
    for (auto& cell : cells_) {
        BatteryCellPhysics::setCurrentA(cell, current_a);
    }
}

void BatterySim::setStateOfChargePercent(double soc_percent) {
    if (!std::isfinite(soc_percent)) {
        throw std::invalid_argument("Battery state of charge must be finite");
    }
    for (auto& cell : cells_) {
        BatteryCellPhysics::setStateOfChargePercent(cell, soc_percent);
    }
}

void BatterySim::update(int delta_time_ms) {
    if (delta_time_ms < 0) {
        throw std::invalid_argument("Battery update time must be non-negative");
    }
    const double current_a = getCurrentA();
    const double resistance = model_.cell_resistance_ohm * static_cast<double>(cells_.size());
    const double heat_w = current_a * current_a * resistance;
    const double target_c = model_.ambient_temperature_c + heat_w / model_.cooling_w_per_c;
    const double decay = std::exp(-model_.cooling_w_per_c * (delta_time_ms / 1000.0) /
                                  model_.thermal_capacity_j_per_c);
    temperature_c_ = target_c + (temperature_c_ - target_c) * decay;
    for (auto& cell : cells_) {
        BatteryCellPhysics::update(cell, delta_time_ms);
    }
}

} // namespace drone::simulator::physics

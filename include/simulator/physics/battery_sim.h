#ifndef BATTERY_SIM_H
#define BATTERY_SIM_H

#include <string>
#include <vector>

#include "drone/model/components/battery_base.h"
#include "drone/model/components/battery_cell.h"

namespace drone::simulator::physics {

struct BatteryModelParams {
    double cell_resistance_ohm = 0.003;
    double thermal_capacity_j_per_c = 500.0;
    double cooling_w_per_c = 1.0;
    double ambient_temperature_c = 25.0;
};

class BatterySim final : public drone::model::components::Battery_base {
public:
    BatterySim(const std::string& name, const drone::model::components::BatterySpecs& specs,
               const BatteryModelParams& model = {});

    std::string getName() const override;
    double getVoltageV() const override;
    double getCurrentA() const override;
    double getStateOfChargePercent() const override;
    double getRemainingCapacityMah() const override;
    double getRemainingEnergyWh() const override;
    double getWeightKg() const override;
    double getTemperatureC() const;

    void setCurrentA(double current_a);
    void setStateOfChargePercent(double soc_percent);
    void update(int delta_time_ms = 1000);

private:
    std::string name_;
    drone::model::components::BatterySpecs specs_;
    BatteryModelParams model_;
    double temperature_c_;
    std::vector<drone::model::components::Battery_Cell> cells_;
};

} // namespace drone::simulator::physics

#endif // BATTERY_SIM_H

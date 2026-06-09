#include "types.hpp"
#include "engine.hpp"
#include <iostream>

int main() {
    gnss_ins::core::EngineConfig config;
    config.imu_dt = 0.01;
    config.gps_interval = 0.5;
    config.filter_config.discrete_period = 1.0;
    config.filter_config.measurement_interval = 0.5;
    config.data_dir = "../build";

    gnss_ins::core::NavigationEngine engine(config);

    if (!engine.LoadDataset("../build")) {
        std::cerr << "Failed to load CSV data files. Run export_data.py first.\n";
        return 1;
    }

    engine.Initialize();
    engine.Run();

    return 0;
}

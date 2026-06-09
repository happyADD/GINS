#pragma once
#include "types.hpp"
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iostream>

namespace gnss_ins::data {

inline std::vector<std::string> SplitLine(const std::string& line) {
    std::vector<std::string> result;
    std::stringstream ss(line);
    std::string token;
    while (std::getline(ss, token, ',')) {
        result.push_back(token);
    }
    return result;
}

inline Dataset LoadCsvFiles(const std::string& dir) {
    Dataset ds;

    // 加载 IMU 数据
    {
        std::ifstream f(dir + "/imu.csv");
        if (!f.is_open()) { std::cerr << "Cannot open imu.csv\n"; return ds; }
        std::string line;
        while (std::getline(f, line)) {
            auto cols = SplitLine(line);
            if (cols.size() >= 6) {
                ImuSample s;
                s.gyro(0)  = std::stod(cols[0]);
                s.gyro(1)  = std::stod(cols[1]);
                s.gyro(2)  = std::stod(cols[2]);
                s.accel(0) = std::stod(cols[3]);
                s.accel(1) = std::stod(cols[4]);
                s.accel(2) = std::stod(cols[5]);
                ds.imu_samples.push_back(s);
            }
        }
    }

    // 加载 GPS 数据
    {
        std::ifstream f(dir + "/gps.csv");
        if (!f.is_open()) { std::cerr << "Cannot open gps.csv\n"; return ds; }
        std::string line;
        while (std::getline(f, line)) {
            auto cols = SplitLine(line);
            if (cols.size() >= 6) {
                GpsMeasurement g;
                // GPS CSV列: T=lat, U=lon, V=alt, W=Ve, X=Vn, Y=Vu
                g.latitude  = std::stod(cols[0]);
                g.longitude = std::stod(cols[1]);
                g.altitude  = std::stod(cols[2]);
                g.velo_ned(0) = std::stod(cols[3]);
                g.velo_ned(1) = std::stod(cols[4]);
                g.velo_ned(2) = std::stod(cols[5]);
                g.valid = false;
                ds.gps_measurements.push_back(g);
            }
        }
    }

    // 加载 Heading
    {
        std::ifstream f(dir + "/heading.csv");
        if (f.is_open()) {
            std::string line;
            while (std::getline(f, line)) {
                auto cols = SplitLine(line);
                if (!cols.empty()) {
                    ds.heading_ref.push_back(std::stod(cols[0]));
                }
            }
        }
    }

    // 加载 Truth
    {
        std::ifstream f(dir + "/truth.csv");
        if (f.is_open()) {
            std::string line;
            while (std::getline(f, line)) {
                auto cols = SplitLine(line);
                if (cols.size() >= 9) {
                    NavigationState t;
                    // Truthdata列C-K: C=lat, D=lon, E=h, F=Ve, G=Vn, H=Vu, I=roll, J=pitch, K=yaw
                    t.latitude  = std::stod(cols[0]);  // C = lat
                    t.longitude = std::stod(cols[1]);  // D = lon
                    t.altitude  = std::stod(cols[2]);  // E = h
                    // cols[3] = F, cols[4]=G, cols[5]=H (velocities)
                    t.velo_ned(0) = std::stod(cols[3]);
                    t.velo_ned(1) = std::stod(cols[4]);
                    t.velo_ned(2) = std::stod(cols[5]);
                    // cols[6]=I, cols[7]=J, cols[8]=K (attitude)
                    t.roll  = std::stod(cols[6]);
                    t.pitch = std::stod(cols[7]);
                    t.yaw   = std::stod(cols[8]);
                    ds.ground_truth.push_back(t);
                }
            }
        }
    }

    std::cout << "Loaded: " << ds.imu_samples.size() << " IMU samples, "
              << ds.gps_measurements.size() << " GPS, "
              << ds.ground_truth.size() << " truth\n";
    return ds;
}

} // namespace gnss_ins::data

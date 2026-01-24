#include "radar_simulator.h"
#include <fstream>
#include <iostream>
#include <random>
#include <cmath>
#include <chrono>
#include <nlohmann/json.hpp>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <thread>
#include "signal_processor.h"

using json = nlohmann::json;

RadarSimulator::RadarSimulator() 
    : current_time_(0.0), last_target_added_time_(0.0), next_target_id_(1),
      random_generator_(std::random_device{}()) {
    config_.frequency = 2.4e9;
    config_.prf = 1000.0;
    config_.beamwidth = 2.0;
    config_.max_range = 50000.0;
    config_.min_range = 100.0;
    config_.noise_level = 0.1;
    
    config_.transmit_power = 1000.0;
    config_.antenna_gain = 1000.0;
    config_.system_losses = 2.0;
    config_.min_detectable_signal = 1e-12;
}

RadarSimulator::RadarSimulator(const RadarConfig& config)
    : config_(config), current_time_(0.0), last_target_added_time_(0.0),
      next_target_id_(1), random_generator_(std::random_device{}()) {
}

RadarSimulator::~RadarSimulator() {
}

void RadarSimulator::simulate() {
    detections_.clear();
    
    // Generate all 5 targets immediately
    const int target_count = 5;
    for (int i = 0; i < target_count; ++i) {
        generateRandomTarget();
    }
    last_target_added_time_ = 0.0;
    
    SignalProcessor processor;
    detections_ = processor.processDetections(detections_);
}

void RadarSimulator::simulateStep(double delta_time) {
    current_time_ += delta_time;
    
    updateTargetPositions(delta_time);
    
    // Don't add more targets - we already have 5
    // Just update positions and process signals
    
    SignalProcessor processor;
    detections_ = processor.processDetections(detections_);
}

void RadarSimulator::generateRandomTarget() {
    std::uniform_real_distribution<double> x_dist(-10000.0, 10000.0);
    std::uniform_real_distribution<double> y_dist(-10000.0, 10000.0);
    std::uniform_real_distribution<double> z_dist(100.0, 15000.0);
    std::uniform_real_distribution<double> vx_dist(-200.0, 200.0);
    std::uniform_real_distribution<double> vy_dist(-200.0, 200.0);
    
    TargetType type = static_cast<TargetType>(random_generator_() % 4);
    
    // Different vertical velocity based on target type
    double vz_base = 0.0;
    if (type == TargetType::MISSILE) {
        vz_base = -150.0 + (random_generator_() % 300) * 0.5;
    } else if (type == TargetType::DRONE) {
        vz_base = -50.0 + (random_generator_() % 100) * 0.5;
    } else if (type == TargetType::AIRCRAFT) {
        vz_base = -100.0 + (random_generator_() % 200) * 0.5;
    }
    std::uniform_real_distribution<double> vz_dist(vz_base - 20.0, vz_base + 20.0);
    
    double x = x_dist(random_generator_);
    double y = y_dist(random_generator_);
    double z = z_dist(random_generator_);
    double vx = vx_dist(random_generator_);
    double vy = vy_dist(random_generator_);
    double vz = vz_dist(random_generator_);
    
    generateTarget(type, x, y, z, vx, vy, vz);
}

void RadarSimulator::updateTargetPositions(double delta_time) {
    for (auto& detection : detections_) {
        detection.x += detection.vx * delta_time;
        detection.y += detection.vy * delta_time;
        detection.z += detection.vz * delta_time;
        
        // Recalculate after position update
        detection.range = calculateRange(detection.x, detection.y, detection.z);
        detection.velocity = calculateVelocity(detection.vx, detection.vy, detection.vz, 
                                               detection.x, detection.y, detection.z);
        detection.azimuth = calculateAzimuth(detection.x, detection.y);
        detection.elevation = calculateElevation(detection.x, detection.y, detection.z);
        detection.doppler_frequency = calculateDoppler(detection.velocity, 
                                                       299792458.0 / config_.frequency);
        detection.timestamp = std::chrono::system_clock::now();
    }
}

std::vector<RadarDetection> RadarSimulator::getDetections() const {
    return detections_;
}

void RadarSimulator::outputToJSON(const std::string& filename) const {
    json output;
    json detections_array = json::array();
    
    for (const auto& detection : detections_) {
        json det;
        det["x"] = detection.x;
        det["y"] = detection.y;
        det["z"] = detection.z;
        det["range"] = detection.range;
        det["velocity"] = detection.velocity;
        det["signal_strength"] = detection.signal_strength;
        det["azimuth"] = detection.azimuth;
        det["elevation"] = detection.elevation;
        det["doppler_frequency"] = detection.doppler_frequency;
        det["raw_amplitude"] = detection.raw_amplitude;
        det["target_id"] = detection.target_id;
        
        // Convert TargetType enum to string
        std::string type_str;
        switch (detection.target_type) {
            case TargetType::AIRCRAFT: type_str = "AIRCRAFT"; break;
            case TargetType::DRONE: type_str = "DRONE"; break;
            case TargetType::MISSILE: type_str = "MISSILE"; break;
            default: type_str = "UNKNOWN"; break;
        }
        det["target_type"] = type_str;
        
        // Convert timestamp to string
        auto time_t = std::chrono::system_clock::to_time_t(detection.timestamp);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
        det["timestamp"] = ss.str();
        
        detections_array.push_back(det);
    }
    
    output["detections"] = detections_array;
    output["count"] = detections_.size();
    output["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    
    // Write to file
    std::ofstream file(filename);
    if (file.is_open()) {
        file << output.dump(2); // Pretty print with 2-space indent
        file.close();
    } else {
        std::cerr << "Error: Could not open file " << filename << std::endl;
    }
}

void RadarSimulator::setConfig(const RadarConfig& config) {
    config_ = config;
}

RadarConfig RadarSimulator::getConfig() const {
    return config_;
}

double RadarSimulator::calculateRange(double x, double y, double z) const {
    return std::sqrt(x*x + y*y + z*z);
}

double RadarSimulator::calculateVelocity(double vx, double vy, double vz, 
                                        double x, double y, double z) const {
    // Radial velocity component (toward/away from radar)
    double range = calculateRange(x, y, z);
    if (range < 1e-6) return 0.0;
    
    double radial_velocity = (vx * x + vy * y + vz * z) / range;
    return radial_velocity;
}

double RadarSimulator::calculateDoppler(double velocity, double wavelength) const {
    // fd = 2 * v / lambda
    return 2.0 * velocity / wavelength;
}

double RadarSimulator::generateNoise() const {
    // Generate Gaussian noise
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::normal_distribution<double> noise_dist(0.0, config_.noise_level);
    return noise_dist(gen);
}

double RadarSimulator::calculateRCS(TargetType type) const {
    // RCS varies based on aspect angle, target size, etc.
    static std::uniform_real_distribution<double> variation(0.7, 1.3);
    
    double base_rcs = 0.0;
    switch (type) {
        case TargetType::AIRCRAFT: {
            std::uniform_real_distribution<double> aircraft_rcs(5.0, 15.0);
            base_rcs = aircraft_rcs(random_generator_);
            break;
        }
        case TargetType::DRONE: {
            std::uniform_real_distribution<double> drone_rcs(0.005, 0.1);
            base_rcs = drone_rcs(random_generator_);
            break;
        }
        case TargetType::MISSILE: {
            std::uniform_real_distribution<double> missile_rcs(0.05, 1.0);
            base_rcs = missile_rcs(random_generator_);
            break;
        }
        case TargetType::UNKNOWN:
        default: {
            std::uniform_real_distribution<double> unknown_rcs(0.5, 1.5);
            base_rcs = unknown_rcs(random_generator_);
            break;
        }
    }
    
    return base_rcs * variation(random_generator_);
}

double RadarSimulator::calculateAzimuth(double x, double y) const {
    double azimuth_rad = std::atan2(y, x);
    double azimuth_deg = azimuth_rad * 180.0 / M_PI;
    if (azimuth_deg < 0) {
        azimuth_deg += 360.0;
    }
    return azimuth_deg;
}

double RadarSimulator::calculateElevation(double x, double y, double z) const {
    double range_xy = std::sqrt(x*x + y*y);
    if (range_xy < 1e-6) return 0.0;
    
    double elevation_rad = std::atan2(z, range_xy);
    return elevation_rad * 180.0 / M_PI;
}

double RadarSimulator::calculateSignalStrength(double range, double rcs, double noise) const {
    // P_r = (P_t * G^2 * λ^2 * σ) / ((4π)^3 * R^4 * L)
    if (range < config_.min_range || range > config_.max_range) {
        return 0.0;
    }
    
    const double speed_of_light = 299792458.0;
    double wavelength = speed_of_light / config_.frequency;
    
    double numerator = config_.transmit_power * config_.antenna_gain * config_.antenna_gain 
                      * wavelength * wavelength * rcs;
    double denominator = (4.0 * M_PI) * (4.0 * M_PI) * (4.0 * M_PI) 
                        * range * range * range * range * config_.system_losses;
    double received_power = numerator / denominator;
    
    double signal_power = received_power + noise * config_.min_detectable_signal;
    
    // Normalize to 0-1
    double normalized_signal = signal_power / config_.min_detectable_signal;
    normalized_signal = std::max(0.0, std::min(1.0, normalized_signal));
    
    return normalized_signal;
}

void RadarSimulator::generateTarget(TargetType type, double x, double y, double z,
                                   double vx, double vy, double vz) {
    RadarDetection detection;
    
    detection.x = x;
    detection.y = y;
    detection.z = z;
    detection.range = calculateRange(x, y, z);
    
    if (detection.range < config_.min_range || detection.range > config_.max_range) {
        return;
    }
    
    detection.velocity = calculateVelocity(vx, vy, vz, x, y, z);
    detection.azimuth = calculateAzimuth(x, y);
    detection.elevation = calculateElevation(x, y, z);
    detection.doppler_frequency = calculateDoppler(detection.velocity, 
                                                  299792458.0 / config_.frequency);
    
    double noise = generateNoise();
    double rcs = calculateRCS(type);
    
    detection.signal_strength = calculateSignalStrength(detection.range, rcs, noise);
    detection.raw_amplitude = detection.signal_strength + noise;
    
    detection.target_type = type;
    detection.target_id = next_target_id_++;
    detection.timestamp = std::chrono::system_clock::now();
    detection.vx = vx;
    detection.vy = vy;
    detection.vz = vz;
    
    detections_.push_back(detection);
}
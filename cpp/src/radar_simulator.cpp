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
    : current_time_(0.0), time_since_last_target_(0.0), next_target_id_(1),
      random_generator_(std::random_device{}()),
      target_spawn_interval_(3.0, 8.0) {
    // Default configuration
    config_.frequency = 2.4e9;  // 2.4 GHz
    config_.prf = 1000.0;        // 1000 Hz
    config_.beamwidth = 2.0;     // 2 degrees
    config_.max_range = 50000.0; // 50 km
    config_.min_range = 100.0;   // 100 m
    config_.noise_level = 0.1;
}

RadarSimulator::RadarSimulator(const RadarConfig& config)
    : config_(config), current_time_(0.0), time_since_last_target_(0.0), 
      next_target_id_(1), random_generator_(std::random_device{}()),
      target_spawn_interval_(3.0, 8.0) {
}

RadarSimulator::~RadarSimulator() {
}

void RadarSimulator::simulate() {
    // Start fresh and generate the first target
    detections_.clear();
    generateRandomTarget();
    
    // Clean up the raw detections through signal processing
    SignalProcessor processor;
    detections_ = processor.processDetections(detections_);
}

void RadarSimulator::simulateStep(double delta_time) {
    // Advance simulation time
    current_time_ += delta_time;
    time_since_last_target_ += delta_time;
    
    // Move all existing targets based on their velocity vectors
    updateTargetPositions(delta_time);
    
    // Clean up - remove anything that went out of radar range
    detections_.erase(
        std::remove_if(detections_.begin(), detections_.end(),
            [this](const RadarDetection& det) {
                double range = calculateRange(det.x, det.y, det.z);
                return range > config_.max_range || range < config_.min_range;
            }),
        detections_.end()
    );
    
    // Randomly spawn new targets every 3-8 seconds
    if (time_since_last_target_ >= target_spawn_interval_(random_generator_)) {
        generateRandomTarget();
        time_since_last_target_ = 0.0;
    }
    
    // Run signal processing on the updated detections
    SignalProcessor processor;
    detections_ = processor.processDetections(detections_);
}

void RadarSimulator::generateRandomTarget() {
    // Pick random position within radar coverage area (50km range)
    std::uniform_real_distribution<double> x_dist(-10000.0, 10000.0);
    std::uniform_real_distribution<double> y_dist(-10000.0, 10000.0);
    std::uniform_real_distribution<double> z_dist(100.0, 15000.0);
    
    // Random horizontal velocity
    std::uniform_real_distribution<double> vx_dist(-200.0, 200.0);
    std::uniform_real_distribution<double> vy_dist(-200.0, 200.0);
    
    // Randomly pick target type (aircraft, drone, missile, or unknown)
    TargetType type = static_cast<TargetType>(random_generator_() % 4);
    
    // Different target types have different vertical velocity patterns
    // Missiles are usually descending faster, drones slower, aircraft varies
    double vz_base = 0.0;
    if (type == TargetType::MISSILE) {
        vz_base = -150.0 + (random_generator_() % 300) * 0.5; // descending
    } else if (type == TargetType::DRONE) {
        vz_base = -50.0 + (random_generator_() % 100) * 0.5; // slow movement
    } else if (type == TargetType::AIRCRAFT) {
        vz_base = -100.0 + (random_generator_() % 200) * 0.5; // various altitudes
    }
    std::uniform_real_distribution<double> vz_dist(vz_base - 20.0, vz_base + 20.0);
    
    // Generate random values and create the target
    double x = x_dist(random_generator_);
    double y = y_dist(random_generator_);
    double z = z_dist(random_generator_);
    double vx = vx_dist(random_generator_);
    double vy = vy_dist(random_generator_);
    double vz = vz_dist(random_generator_);
    
    generateTarget(type, x, y, z, vx, vy, vz);
}

void RadarSimulator::updateTargetPositions(double delta_time) {
    // Update positions based on velocity components
    for (auto& detection : detections_) {
        // Update position using velocity components
        detection.x += detection.vx * delta_time;
        detection.y += detection.vy * delta_time;
        detection.z += detection.vz * delta_time;
        
        // Recalculate properties after position update
        detection.range = calculateRange(detection.x, detection.y, detection.z);
        detection.velocity = calculateVelocity(detection.vx, detection.vy, detection.vz, 
                                               detection.x, detection.y, detection.z);
        detection.azimuth = calculateAzimuth(detection.x, detection.y);
        detection.elevation = calculateElevation(detection.x, detection.y, detection.z);
        detection.doppler_frequency = calculateDoppler(detection.velocity, 
                                                       299792458.0 / config_.frequency);
        
        // Update timestamp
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

// Helper Methods Implementation

double RadarSimulator::calculateRange(double x, double y, double z) const {
    return std::sqrt(x*x + y*y + z*z);
}

double RadarSimulator::calculateVelocity(double vx, double vy, double vz, 
                                        double x, double y, double z) const {
    // Calculate radial velocity (component toward/away from radar at origin)
    double range = calculateRange(x, y, z);
    if (range < 1e-6) return 0.0; // Avoid division by zero
    
    // Dot product of velocity vector with unit position vector
    double radial_velocity = (vx * x + vy * y + vz * z) / range;
    return radial_velocity;
}

double RadarSimulator::calculateDoppler(double velocity, double wavelength) const {
    // Doppler frequency: fd = 2 * v / lambda
    // where v is radial velocity, lambda is wavelength
    double doppler = 2.0 * velocity / wavelength;
    return doppler;
}

double RadarSimulator::generateNoise() const {
    // Generate Gaussian noise
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::normal_distribution<double> noise_dist(0.0, config_.noise_level);
    return noise_dist(gen);
}

double RadarSimulator::calculateRCS(TargetType type) const {
    // Radar Cross Section in square meters (simplified)
    switch (type) {
        case TargetType::AIRCRAFT:
            return 10.0;  // ~10 m² for small aircraft
        case TargetType::DRONE:
            return 0.01; // ~0.01 m² for small drone
        case TargetType::MISSILE:
            return 0.1;   // ~0.1 m² for missile
        case TargetType::UNKNOWN:
        default:
            return 1.0;   // Default RCS
    }
}

double RadarSimulator::calculateAzimuth(double x, double y) const {
    // Calculate azimuth angle in degrees (0-360)
    double azimuth_rad = std::atan2(y, x);
    double azimuth_deg = azimuth_rad * 180.0 / M_PI;
    if (azimuth_deg < 0) {
        azimuth_deg += 360.0;
    }
    return azimuth_deg;
}

double RadarSimulator::calculateElevation(double x, double y, double z) const {
    // Calculate elevation angle in degrees (-90 to 90)
    double range_xy = std::sqrt(x*x + y*y);
    if (range_xy < 1e-6) return 0.0;
    
    double elevation_rad = std::atan2(z, range_xy);
    return elevation_rad * 180.0 / M_PI;
}

double RadarSimulator::calculateSignalStrength(double range, double rcs, double noise) const {
    // Simplified radar equation: signal strength proportional to RCS / range^4
    // Add noise
    if (range < config_.min_range || range > config_.max_range) {
        return 0.0; // Out of range
    }
    
    double range_factor = 1.0 / (range * range * range * range); // Range^4
    double signal = rcs * range_factor * 1000.0; // Scale factor
    signal += noise; // Add noise
    
    // Normalize to 0-1 range
    signal = std::max(0.0, std::min(1.0, signal));
    return signal;
}

void RadarSimulator::generateTarget(TargetType type, double x, double y, double z,
                                   double vx, double vy, double vz) {
    RadarDetection detection;
    
    // Position
    detection.x = x;
    detection.y = y;
    detection.z = z;
    
    // Calculate range from position
    detection.range = calculateRange(x, y, z);
    
    // Check if target is within radar range
    if (detection.range < config_.min_range || detection.range > config_.max_range) {
        return; // Skip targets outside range
    }
    
    // Calculate velocity (radial component)
    detection.velocity = calculateVelocity(vx, vy, vz, x, y, z);
    
    // Calculate angles
    detection.azimuth = calculateAzimuth(x, y);
    detection.elevation = calculateElevation(x, y, z);
    
    // Calculate Doppler frequency
    detection.doppler_frequency = calculateDoppler(detection.velocity, 
                                                  299792458.0 / config_.frequency);
    
    // Generate noise (Gaussian)
    double noise = generateNoise();
    
    // Calculate RCS based on target type
    double rcs = calculateRCS(type);
    
    // Calculate signal strength with noise
    detection.signal_strength = calculateSignalStrength(detection.range, rcs, noise);
    detection.raw_amplitude = detection.signal_strength + noise;
    
    // Set target properties
    detection.target_type = type;
    detection.target_id = next_target_id_++;
    detection.timestamp = std::chrono::system_clock::now();
    
    // Store velocity components for position updates
    detection.vx = vx;
    detection.vy = vy;
    detection.vz = vz;
    
    // Add to detections
    detections_.push_back(detection);
}
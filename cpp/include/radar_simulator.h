#pragma once

#include <string>
#include <vector>
#include <chrono>
#include <random>

enum class TargetType {
    AIRCRAFT,
    DRONE,
    MISSILE,
    UNKNOWN
};

struct RadarDetection {
    // position (x, y, z coordinates)
    double x;
    double y;
    double z;
    // Original fields
    double range;
    double velocity;
    double signal_strength;

    // Additional fields
    std::chrono::system_clock::time_point timestamp;
    double azimuth;          // Angle in degrees (0-360)
    double elevation;        // Angle in degrees (-90 to 90)
    double doppler_frequency; // Hz
    double raw_amplitude;     // Raw signal amplitude
    int target_id;            // For tracking (assigned later)
    TargetType target_type;   // Type of target (AIRCRAFT, DRONE, MISSILE, UNKNOWN)
    
    // Velocity components (for movement simulation)
    double vx;
    double vy;
    double vz;
};

// Radar configuration parameters (frequency, PRF, Beamwidth)
struct RadarConfig{
    double frequency; //radar frequency in hz
    double prf; // pulse Repetition frequency in hz
    double beamwidth; // beam width in degrees
    double max_range; // maximum detection range
    double min_range; // minimum detection range
    double noise_level; // noise floor level
};

class RadarSimulator {
    public:
        RadarSimulator();
        RadarSimulator(const RadarConfig& config);
        ~RadarSimulator();
        
        void simulate();
        void simulateStep(double delta_time); // Update existing targets and potentially add new ones
        void generateRandomTarget(); // Generate a single random target
        void updateTargetPositions(double delta_time); // Update positions based on velocity
        std::vector<RadarDetection> getDetections() const;
        void outputToJSON(const std::string& filename) const;
        
        void setConfig(const RadarConfig& config);
        RadarConfig getConfig() const;
    
    private:
        std::vector<RadarDetection> detections_;
        RadarConfig config_;
        
        // Internal simulation state
        double current_time_;
        double time_since_last_target_;
        int next_target_id_;
        std::mt19937 random_generator_;
        std::uniform_real_distribution<double> target_spawn_interval_; // 3-8 seconds
        
        // Helper methods
        double calculateRange(double x, double y, double z) const;
        double calculateVelocity(double vx, double vy, double vz, double x, double y, double z) const;
        double calculateDoppler(double velocity, double wavelength) const;
        double generateNoise() const;
        double calculateRCS(TargetType type) const; // Radar Cross Section
        void generateTarget(TargetType type, double x, double y, double z, 
                           double vx, double vy, double vz);
        double calculateAzimuth(double x, double y) const;
        double calculateElevation(double x, double y, double z) const;
        double calculateSignalStrength(double range, double rcs, double noise) const;
};

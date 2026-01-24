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
    double frequency;      // Radar frequency in Hz
    double prf;            // Pulse Repetition Frequency in Hz
    double beamwidth;      // Beam width in degrees
    double max_range;      // Maximum detection range in meters
    double min_range;      // Minimum detection range in meters
    double noise_level;    // Noise floor level
    
    // Radar equation parameters
    double transmit_power;  // P_t: Peak transmit power in Watts
    double antenna_gain;    // G: Antenna gain (assumes G_t = G_r = G for monostatic)
    double system_losses;   // L: System losses (typically 1.0 for no loss, > 1.0 for losses)
    double min_detectable_signal; // S_min: Minimum detectable signal power in Watts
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
        double last_target_added_time_; // Track when last target was added
        int next_target_id_;
        mutable std::mt19937 random_generator_; // mutable for use in const methods
        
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

#include "signal_processor.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <fftw3.h>

SignalProcessor::SignalProcessor() {
}

SignalProcessor::~SignalProcessor() {
}

std::vector<RadarDetection> SignalProcessor::processDetections(
    const std::vector<RadarDetection>& raw_detections) {
    
    if (raw_detections.empty()) {
        return raw_detections;
    }
    
    // For small datasets, apply lighter filtering
    if (raw_detections.size() < 10) {
        // Step 1: Apply moving average filter (light smoothing)
        std::vector<RadarDetection> filtered = applyMovingAverageFilter(raw_detections, 3);
        
        // Step 2: Apply median filter for outlier removal (light)
        filtered = applyMedianFilter(filtered, 3);
        
        return filtered;
    }
    
    // For larger datasets, apply full processing pipeline
    // Step 1: Apply moving average filter
    std::vector<RadarDetection> filtered = applyMovingAverageFilter(raw_detections);
    
    // Step 2: Apply median filter for outlier removal
    filtered = applyMedianFilter(filtered);
    
    // Step 3: Apply adaptive threshold (less aggressive)
    filtered = applyAdaptiveThreshold(filtered);
    
    // Step 4: Apply CFAR detection (only if enough samples)
    if (filtered.size() >= 20) {
        filtered = applyCFAR(filtered);
    }
    
    return filtered;
}

std::vector<std::complex<double>> SignalProcessor::performFFT(
    const std::vector<double>& time_domain_signal) {
    
    int N = time_domain_signal.size();
    if (N == 0) {
        return std::vector<std::complex<double>>();
    }
    
    // Allocate FFTW arrays
    fftw_complex* in = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * N);
    fftw_complex* out = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * N);
    
    // Create FFTW plan
    fftw_plan plan = fftw_plan_dft_1d(N, in, out, FFTW_FORWARD, FFTW_ESTIMATE);
    
    // Copy input data
    for (int i = 0; i < N; ++i) {
        in[i][0] = time_domain_signal[i]; // Real part
        in[i][1] = 0.0;                    // Imaginary part
    }
    
    // Execute FFT
    fftw_execute(plan);
    
    // Copy output to vector
    std::vector<std::complex<double>> frequency_domain(N);
    for (int i = 0; i < N; ++i) {
        frequency_domain[i] = std::complex<double>(out[i][0], out[i][1]);
    }
    
    // Cleanup
    fftw_destroy_plan(plan);
    fftw_free(in);
    fftw_free(out);
    
    return frequency_domain;
}

std::vector<RadarDetection> SignalProcessor::applyMovingAverageFilter(
    const std::vector<RadarDetection>& detections, int window_size) {
    
    if (detections.size() < window_size) {
        return detections;
    }
    
    std::vector<RadarDetection> filtered = detections;
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    
    for (size_t i = window_size / 2; i < detections.size() - window_size / 2; ++i) {
        double sum = 0.0;
        for (int j = -window_size / 2; j <= window_size / 2; ++j) {
            sum += signal_strengths[i + j];
        }
        filtered[i].signal_strength = sum / window_size;
    }
    
    return filtered;
}

std::vector<RadarDetection> SignalProcessor::applyMedianFilter(
    const std::vector<RadarDetection>& detections, int window_size) {
    
    if (detections.size() < window_size) {
        return detections;
    }
    
    std::vector<RadarDetection> filtered = detections;
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    
    for (size_t i = window_size / 2; i < detections.size() - window_size / 2; ++i) {
        std::vector<double> window;
        for (int j = -window_size / 2; j <= window_size / 2; ++j) {
            window.push_back(signal_strengths[i + j]);
        }
        filtered[i].signal_strength = computeMedian(window);
    }
    
    return filtered;
}

std::vector<RadarDetection> SignalProcessor::applyAdaptiveThreshold(
    const std::vector<RadarDetection>& detections) {
    
    if (detections.empty()) {
        return detections;
    }
    
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    double mean = computeMean(signal_strengths);
    double std_dev = computeStdDev(signal_strengths);
    
    // Adaptive threshold: mean + 1.5*std_dev (less aggressive)
    double threshold = mean + 1.5 * std_dev;
    
    // Ensure minimum threshold to avoid filtering everything
    if (threshold < 0.1) {
        threshold = 0.1;
    }
    
    std::vector<RadarDetection> filtered;
    for (const auto& detection : detections) {
        if (detection.signal_strength >= threshold) {
            filtered.push_back(detection);
        }
    }
    
    return filtered;
}

std::vector<RadarDetection> SignalProcessor::applyCFAR(
    const std::vector<RadarDetection>& detections,
    double false_alarm_rate) {
    
    if (detections.size() < 10) {
        return detections; // Need enough samples for CFAR
    }
    
    std::vector<RadarDetection> filtered;
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    
    int guard_cells = 2;
    int training_cells = 8;
    
    for (size_t i = training_cells + guard_cells; 
         i < detections.size() - training_cells - guard_cells; ++i) {
        
        // Compute noise level from training cells
        std::vector<double> training_samples;
        
        // Left training cells
        for (int j = i - training_cells - guard_cells; 
             j < i - guard_cells; ++j) {
            training_samples.push_back(signal_strengths[j]);
        }
        
        // Right training cells
        for (int j = i + guard_cells + 1; 
             j <= i + guard_cells + training_cells; ++j) {
            training_samples.push_back(signal_strengths[j]);
        }
        
        double noise_level = computeMean(training_samples);
        double threshold = noise_level * (1.0 + false_alarm_rate * 100.0);
        
        // Check if cell under test exceeds threshold
        if (signal_strengths[i] > threshold) {
            filtered.push_back(detections[i]);
        }
    }
    
    return filtered;
}

void SignalProcessor::performSubspaceAnalysis(
    const std::vector<RadarDetection>& detections) {
    
    // Simplified subspace analysis
    // In full implementation, this would use Eigen decomposition
    // For now, we'll use a simplified approach
    
    if (detections.size() < 3) {
        return;
    }
    
    // Compute covariance matrix
    std::vector<std::vector<double>> cov_matrix = computeCovarianceMatrix(detections);
    
    // Simplified: Find dominant signal components
    // Full implementation would use eigenvalue decomposition
}

std::vector<std::vector<double>> SignalProcessor::computeCovarianceMatrix(
    const std::vector<RadarDetection>& detections) {
    
    if (detections.size() < 2) {
        return std::vector<std::vector<double>>();
    }
    
    // Extract features: signal_strength, range, velocity
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    std::vector<double> ranges;
    std::vector<double> velocities;
    
    for (const auto& det : detections) {
        ranges.push_back(det.range);
        velocities.push_back(det.velocity);
    }
    
    // Compute mean
    double mean_signal = computeMean(signal_strengths);
    double mean_range = computeMean(ranges);
    double mean_velocity = computeMean(velocities);
    
    // Compute covariance matrix (3x3)
    std::vector<std::vector<double>> cov(3, std::vector<double>(3, 0.0));
    
    for (size_t i = 0; i < detections.size(); ++i) {
        double ds = signal_strengths[i] - mean_signal;
        double dr = ranges[i] - mean_range;
        double dv = velocities[i] - mean_velocity;
        
        cov[0][0] += ds * ds; // signal-signal
        cov[0][1] += ds * dr; // signal-range
        cov[0][2] += ds * dv; // signal-velocity
        cov[1][0] += dr * ds; // range-signal
        cov[1][1] += dr * dr; // range-range
        cov[1][2] += dr * dv; // range-velocity
        cov[2][0] += dv * ds; // velocity-signal
        cov[2][1] += dv * dr; // velocity-range
        cov[2][2] += dv * dv; // velocity-velocity
    }
    
    // Normalize
    double n = detections.size() - 1.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            cov[i][j] /= n;
        }
    }
    
    return cov;
}

// Helper methods

double SignalProcessor::computeMean(const std::vector<double>& values) {
    if (values.empty()) return 0.0;
    double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / values.size();
}

double SignalProcessor::computeStdDev(const std::vector<double>& values) {
    if (values.size() < 2) return 0.0;
    
    double mean = computeMean(values);
    double sum_sq_diff = 0.0;
    
    for (double val : values) {
        double diff = val - mean;
        sum_sq_diff += diff * diff;
    }
    
    return std::sqrt(sum_sq_diff / (values.size() - 1));
}

double SignalProcessor::computeMedian(std::vector<double> values) {
    if (values.empty()) return 0.0;
    
    std::sort(values.begin(), values.end());
    size_t n = values.size();
    
    if (n % 2 == 0) {
        return (values[n/2 - 1] + values[n/2]) / 2.0;
    } else {
        return values[n/2];
    }
}

std::vector<double> SignalProcessor::extractSignalStrengths(
    const std::vector<RadarDetection>& detections) {
    
    std::vector<double> strengths;
    for (const auto& det : detections) {
        strengths.push_back(det.signal_strength);
    }
    return strengths;
}
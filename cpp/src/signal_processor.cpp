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
    
    // For 5 or fewer targets, pass through without filtering to ensure all targets show
    const int max_targets = 5;
    if (static_cast<int>(raw_detections.size()) <= max_targets) {
        return raw_detections;
    }
    
    // Removed moving average - was blending different targets together
    std::vector<RadarDetection> filtered = raw_detections;
    
    filtered = applyMedianFilter(filtered);
    filtered = applyAdaptiveThreshold(filtered);
    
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

// Moving average removed - was averaging across different targets which blended them together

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
    
    double threshold = mean + 1.5 * std_dev;
    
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
    
    // Placeholder - would use Eigen decomposition in full implementation
    if (detections.size() < 3) {
        return;
    }
    
    std::vector<std::vector<double>> cov_matrix = computeCovarianceMatrix(detections);
}

std::vector<std::vector<double>> SignalProcessor::computeCovarianceMatrix(
    const std::vector<RadarDetection>& detections) {
    
    if (detections.size() < 2) {
        return std::vector<std::vector<double>>();
    }
    
    std::vector<double> signal_strengths = extractSignalStrengths(detections);
    std::vector<double> ranges;
    std::vector<double> velocities;
    
    for (const auto& det : detections) {
        ranges.push_back(det.range);
        velocities.push_back(det.velocity);
    }
    
    double mean_signal = computeMean(signal_strengths);
    double mean_range = computeMean(ranges);
    double mean_velocity = computeMean(velocities);
    
    std::vector<std::vector<double>> cov(3, std::vector<double>(3, 0.0));
    
    for (size_t i = 0; i < detections.size(); ++i) {
        double ds = signal_strengths[i] - mean_signal;
        double dr = ranges[i] - mean_range;
        double dv = velocities[i] - mean_velocity;
        
        cov[0][0] += ds * ds;
        cov[0][1] += ds * dr;
        cov[0][2] += ds * dv;
        cov[1][0] += dr * ds;
        cov[1][1] += dr * dr;
        cov[1][2] += dr * dv;
        cov[2][0] += dv * ds;
        cov[2][1] += dv * dr;
        cov[2][2] += dv * dv;
    }
    
    double n = detections.size() - 1.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            cov[i][j] /= n;
        }
    }
    
    return cov;
}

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
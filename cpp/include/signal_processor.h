#pragma once

#include <vector>
#include <complex>
#include "radar_simulator.h"

class SignalProcessor {
public:
    SignalProcessor();
    ~SignalProcessor();
    
    // Process raw detections and return cleaned detections
    std::vector<RadarDetection> processDetections(
        const std::vector<RadarDetection>& raw_detections);
    
    // FFT-based frequency domain analysis
    std::vector<std::complex<double>> performFFT(
        const std::vector<double>& time_domain_signal);
    
    // Noise filtering methods
    // Note: Moving average removed from pipeline - it incorrectly blends different targets
    // Time-series filtering should be per-target in tracking phase, not across spatial detections
    
    std::vector<RadarDetection> applyMedianFilter(
        const std::vector<RadarDetection>& detections, int window_size = 5);
    
    // Adaptive thresholding
    std::vector<RadarDetection> applyAdaptiveThreshold(
        const std::vector<RadarDetection>& detections);
    
    // CFAR (Constant False Alarm Rate) detection
    std::vector<RadarDetection> applyCFAR(
        const std::vector<RadarDetection>& detections,
        double false_alarm_rate = 1e-6);
    
    // Subspace analysis for signal separation
    void performSubspaceAnalysis(
        const std::vector<RadarDetection>& detections);
    
    // Covariance matrix decomposition
    std::vector<std::vector<double>> computeCovarianceMatrix(
        const std::vector<RadarDetection>& detections);

private:
    // Helper methods
    double computeMean(const std::vector<double>& values);
    double computeStdDev(const std::vector<double>& values);
    double computeMedian(std::vector<double> values);
    std::vector<double> extractSignalStrengths(
        const std::vector<RadarDetection>& detections);
};
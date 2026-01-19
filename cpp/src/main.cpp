#include "radar_simulator.h"
#include <iostream>
#include <chrono>
#include <thread>

int main() {
    RadarSimulator simulator;
    
    // Generate initial target when starting
    simulator.simulate();
    
    // Main simulation loop - runs at 10Hz (every 0.1 seconds)
    // This matches the output rate for Unreal Engine consumption
    const double update_rate = 0.1;
    const int simulation_duration = 60; // Default 60 second run
    int iterations = 0;
    int max_iterations = simulation_duration / update_rate;
    
    std::cout << "Starting radar simulation..." << std::endl;
    std::cout << "New targets spawn every 3-8 seconds randomly" << std::endl;
    std::cout << "Press Ctrl+C to stop early" << std::endl;
    
    while (iterations < max_iterations) {
        // Update simulation
        simulator.simulateStep(update_rate);
        
        // Output JSON
        simulator.outputToJSON("data/radar_output.json");
        
        // Wait for next update
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(update_rate * 1000)));
        
        iterations++;
        
        // Log progress every 10 seconds so we can see it's working
        if (iterations % 100 == 0) {
            auto detections = simulator.getDetections();
            std::cout << "Time: " << (iterations * update_rate) << "s - Active targets: " 
                      << detections.size() << std::endl;
        }
    }
    
    std::cout << "Simulation complete." << std::endl;
    return 0;
}

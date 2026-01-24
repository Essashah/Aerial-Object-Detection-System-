#include "radar_simulator.h"
#include <iostream>
#include <chrono>
#include <thread>

int main() {
    RadarSimulator simulator;
    simulator.simulate();
    
    std::cout << "Starting radar simulation..." << std::endl;
    std::cout << "Generated 5 targets. Outputting to JSON and stopping." << std::endl;
    
    auto detections = simulator.getDetections();
    std::cout << "Targets generated: " << detections.size() << std::endl;
    
    // Output to JSON and stop immediately
    simulator.outputToJSON("../../data/radar_output.json");
    
    std::cout << "Simulation complete. Final target count: " << detections.size() << std::endl;
    return 0;
}

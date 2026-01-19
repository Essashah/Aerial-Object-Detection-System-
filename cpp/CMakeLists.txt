cmake_minimum_required(VERSION 3.16)

set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

project(RadarDetection VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
)

FetchContent_MakeAvailable(nlohmann_json)

# Find FFTW library
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(FFTW3 QUIET fftw3)
endif()

# If pkg-config doesn't work, try find_library
if(NOT FFTW3_FOUND)
    find_library(FFTW3_LIBRARY
        NAMES fftw3
        PATHS /usr/lib /usr/local/lib /opt/homebrew/lib
    )
    find_path(FFTW3_INCLUDE_DIR
        NAMES fftw3.h
        PATHS /usr/include /usr/local/include /opt/homebrew/include
    )
    if(FFTW3_LIBRARY AND FFTW3_INCLUDE_DIR)
        set(FFTW3_FOUND TRUE)
        set(FFTW3_LIBRARIES ${FFTW3_LIBRARY})
        set(FFTW3_INCLUDE_DIRS ${FFTW3_INCLUDE_DIR})
    endif()
endif()

if(NOT FFTW3_FOUND)
    message(WARNING "FFTW3 not found. Signal processing features may not work. Install with: brew install fftw")
endif()

add_executable(radar_simulator
    src/main.cpp
    src/radar_simulator.cpp
    src/signal_processor.cpp
)

target_include_directories(radar_simulator PRIVATE
    include
    ${FFTW3_INCLUDE_DIRS}
)

target_link_libraries(radar_simulator
    nlohmann_json::nlohmann_json
)

if(FFTW3_FOUND)
    target_link_libraries(radar_simulator ${FFTW3_LIBRARIES})
endif()

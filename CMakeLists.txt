cmake_minimum_required(VERSION 3.15)
project(INSSimulation CXX)

# Gunakan C++14 yang didukung penuh dan stabil oleh MinGW GCC 6.3.0
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(
    -DEIGEN_HAS_STD_INVOKE_RESULT=0
    -DEIGEN_DONT_VECTORIZE
    -DEIGEN_DISABLE_UNALIGNED_ARRAY_ASSERT
)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -Wall -Wextra -mstackrealign")

set(SOURCES
    sim/main.cpp
    sim/SensorReader.cpp
    core/INSMechanization.cpp
    core/ExtendedKF.cpp
    core/IMUPreProcessing.cpp
)

add_executable(ins_sim ${SOURCES})

target_include_directories(ins_sim PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/eigen"
    "${CMAKE_CURRENT_SOURCE_DIR}/core"
    "${CMAKE_CURRENT_SOURCE_DIR}/sim"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hw"
    "${CMAKE_CURRENT_SOURCE_DIR}/model"
    "${CMAKE_CURRENT_SOURCE_DIR}/model/Jam"
)

# --- TARGET 2: Program Uji Mandiri Jamming Tahap 1, 2 & GNSSConstellation ---
add_executable(run
    model/Jam/run.cpp
    model/Jam/JammingPropagation.cpp
    model/Jam/JammingCorrelator.cpp
    model/Jam/JammingTrackingLoop.cpp
    model/Jam/JammingEngine.cpp
    model/GNSSConstellation.cpp
)

target_include_directories(run PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/eigen"
    "${CMAKE_CURRENT_SOURCE_DIR}/model"
    "${CMAKE_CURRENT_SOURCE_DIR}/model/Jam"
)

# --- TARGET 3: Unit Test Validasi Fisika Jamming (Kaplan & Groves) ---
add_executable(test_jam
    model/Jam/TestJam.cpp
    model/Jam/JammingPropagation.cpp
    model/Jam/JammingCorrelator.cpp
    model/Jam/JammingTrackingLoop.cpp
)

target_include_directories(test_jam PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/eigen"
    "${CMAKE_CURRENT_SOURCE_DIR}/model"
    "${CMAKE_CURRENT_SOURCE_DIR}/model/Jam"
)
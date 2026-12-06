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
    Sim/main.cpp
    Sim/SensorReader.cpp
    Core/INSMechanization.cpp
    Core/ExtendedKF.cpp
    Core/IMUPreProcessing.cpp
)

add_executable(ins_sim ${SOURCES})

target_include_directories(ins_sim PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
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
    model/Spoof/GNSSConstellation.cpp
)

target_include_directories(run PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/model"
    "${CMAKE_CURRENT_SOURCE_DIR}/model/Jam"
    "${CMAKE_CURRENT_SOURCE_DIR}/model/Spoof"
)
cmake_minimum_required(VERSION 3.22)
project(AltitudeFusionHost LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()

add_library(altitude_fusion ../../Core/Modules/Src/AltitudeFusion.c)
target_include_directories(altitude_fusion PUBLIC ../../Core/Modules/Inc)
if(NOT MSVC)
    target_compile_options(altitude_fusion PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(altitude_fusion PUBLIC m)
endif()

add_executable(altitude_fusion_tests test_fusion.c)
target_link_libraries(altitude_fusion_tests PRIVATE altitude_fusion)
add_test(NAME altitude_fusion COMMAND altitude_fusion_tests)

add_executable(altitude_fusion_flight_control
    flight_control.c
    ../../Core/Modules/Src/SensorAcquisition.c
    ../../Core/Modules/Src/CoreHelpers.c
    ../../Core/Modules/Src/AppError.c
    ../../Core/Src/FlightControl.c
    ../../Core/Src/PID.c)
target_include_directories(altitude_fusion_flight_control PRIVATE hal ../../Core/Inc)
target_link_libraries(altitude_fusion_flight_control PRIVATE altitude_fusion)
add_test(NAME altitude_fusion_flight_control COMMAND altitude_fusion_flight_control)

add_executable(altitude_fusion_replay replay.c)
target_link_libraries(altitude_fusion_replay PRIVATE altitude_fusion)

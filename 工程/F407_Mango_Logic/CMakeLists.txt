cmake_minimum_required(VERSION 3.16)
project(mango_control LANGUAGES C)

add_library(mango_control STATIC
    robot_loop.c mission.c nav.c base_bus.c motor_can.c
    arms.c wire.c pc_pick.c wit_imu.c bench_profile.c)
target_compile_features(mango_control PUBLIC c_std_11)
target_include_directories(mango_control PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
if(NOT MSVC)
    target_link_libraries(mango_control PUBLIC m)
endif()


cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(imu_attitude)

target_sources(app PRIVATE src/main.c src/madgwick.c)
if(NOT CONFIG_APP_MOCK_IMU)
  target_sources(app PRIVATE src/lsm6dsv16x.c)
endif()

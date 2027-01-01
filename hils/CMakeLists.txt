# SPDX-License-Identifier: Apache-2.0
# The controller node for hilspy. See README.md.
cmake_minimum_required(VERSION 3.16)
project(si_sil C CXX)
set(CMAKE_CXX_STANDARD 17)
set(HILSPY_INCLUDE "" CACHE PATH "directory of hilspy_sil.h")
option(SANITIZE "AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

set(ACTUATION_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../actuation_module)
find_package(CycloneDDS REQUIRED)  # headers and idlc only
find_package(Eigen3 REQUIRED)
include(${ACTUATION_DIR}/cmake/actuation_core.cmake)
add_subdirectory(${ACTUATION_DIR}/src/autoware/autoware_msgs autoware_msgs)

set(CONFIG_LOG_LEVEL 1)
set(CONFIG_LOG_THROTTLE_RATE 1)
set(CONFIG_DDS_DOMAIN_ID 2)
set(CONFIG_DDS_NETWORK_INTERFACE "")
set(CONFIG_DDS_LOG_LEVEL 0)
set(CONFIG_CONTROL_CMD_OUTPUT_DDS_ONLY 1)
set(CONFIG_CONTROL_CMD_OUTPUT_CAN_ONLY 0)
set(CONFIG_CONTROL_CMD_OUTPUT_DDS_AND_CAN 0)
set(CONFIG_CONTROL_CMD_CAN_OUTPUT 0)
set(CONFIG_CONTROL_CMD_DDS_OUTPUT 1)
set(CONFIG_THREAD_STACK_SIZE 8388608)
set(CONFIG_NET_DHCPV4_INITIAL_DELAY_MAX 0)
configure_file(${ACTUATION_DIR}/include/platform/freertos/freertos_config_generated.h.in
  ${CMAKE_CURRENT_BINARY_DIR}/generated/freertos_config_generated.h)

add_executable(si_sil sil_main.cpp ${APP_SOURCES})
target_include_directories(si_sil BEFORE PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/shadow ${ACTUATION_DIR}/include
  ${CMAKE_CURRENT_BINARY_DIR}/generated ${APP_INCLUDE_DIRS} ${HILSPY_INCLUDE})
target_include_directories(si_sil SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIR})
target_compile_definitions(si_sil PRIVATE PLATFORM_FREERTOS)
target_link_libraries(si_sil PRIVATE autoware_msgs pthread)
if(SANITIZE)
  target_compile_options(si_sil PRIVATE -O1 -g -fsanitize=address,undefined
    -fno-sanitize-recover=undefined)
  target_link_options(si_sil PRIVATE -fsanitize=address,undefined)
else()
  target_compile_options(si_sil PRIVATE -O2 -g)
endif()

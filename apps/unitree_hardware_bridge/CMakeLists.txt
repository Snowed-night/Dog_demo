cmake_minimum_required(VERSION 3.16)
project(dogwalk_unitree_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(UNITREE_SDK2_DIR "${CMAKE_SOURCE_DIR}/../../third_party/unitree_sdk2" CACHE PATH "unitree_sdk2 path")
set(D1_SDK_DIR "${CMAKE_SOURCE_DIR}/../../third_party/Robot_arm/D1_SDK" CACHE PATH "D1 SDK path")

add_executable(dogwalk_unitree_bridge
  src/dogwalk_unitree_bridge.cpp
  ${D1_SDK_DIR}/src/msg/ArmString_.cpp
)

target_include_directories(dogwalk_unitree_bridge PRIVATE
  ${UNITREE_SDK2_DIR}/include
  ${UNITREE_SDK2_DIR}/thirdparty/include
  ${UNITREE_SDK2_DIR}/thirdparty/include/ddscxx
  ${D1_SDK_DIR}/src
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(UNITREE_SDK2_ARCH "aarch64")
else()
  set(UNITREE_SDK2_ARCH "x86_64")
endif()

target_link_libraries(dogwalk_unitree_bridge PRIVATE
  ${UNITREE_SDK2_DIR}/lib/${UNITREE_SDK2_ARCH}/libunitree_sdk2.a
  ${UNITREE_SDK2_DIR}/thirdparty/lib/${UNITREE_SDK2_ARCH}/libddscxx.so
  ${UNITREE_SDK2_DIR}/thirdparty/lib/${UNITREE_SDK2_ARCH}/libddsc.so
  pthread
)

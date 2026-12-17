cmake_minimum_required(VERSION 2.8.3)
project(quadrotor_dynamics)

add_compile_options(-std=c++11)
set(CMAKE_CXX_STANDARD 14)

find_package(catkin REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES quadrotor_dynamics
  DEPENDS Eigen3
)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/ode
  ${EIGEN3_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

add_library(quadrotor_dynamics STATIC
  src/dynamics/Quadrotor.cpp
)


target_compile_options(quadrotor_dynamics PRIVATE -O3)

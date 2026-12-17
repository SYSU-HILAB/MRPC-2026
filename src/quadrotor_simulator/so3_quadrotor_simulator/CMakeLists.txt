cmake_minimum_required(VERSION 2.8.3)
project(so3_quadrotor_simulator)

add_compile_options(-std=c++11)
set( CMAKE_CXX_STANDARD 14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosgraph_msgs
  quadrotor_msgs
  quadrotor_dynamics
  #uav_utils
  #cmake_utils
)

###########
## Build ##
###########

find_package(Eigen3 REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
##
find_package(Armadillo REQUIRED)
include_directories(${ARMADILLO_INCLUDE_DIRS})

catkin_package(
  INCLUDE_DIRS include
#  LIBRARIES irobot_msgs
  CATKIN_DEPENDS roscpp quadrotor_msgs  #uav_utils
  DEPENDS Eigen3 system_lib
)

include_directories(include)
include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Declare a cpp executable
#add_executable(odom_visualization src/odom_visualization.cpp)
add_executable(quadrotor_simulator_so3
  src/quadrotor_simulator_so3.cpp)

# Dynamics parameters come from the static library built by quadrotor_dynamics.

target_link_libraries(quadrotor_simulator_so3
   ${catkin_LIBRARIES}
   quadrotor_dynamics
)
if(TARGET quadrotor_dynamics)
  add_dependencies(quadrotor_simulator_so3 quadrotor_dynamics)
endif()

target_compile_options(quadrotor_simulator_so3 PRIVATE -O3)

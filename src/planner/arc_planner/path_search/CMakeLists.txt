cmake_minimum_required(VERSION 2.8.3)
project(path_search)

set(CMAKE_VERBOSE_MAKEFILE "true")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++14 -g ${TORCH_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall")


find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)



find_package(PCL REQUIRED)
find_package(catkin REQUIRED COMPONENTS
    roscpp
    visualization_msgs
    std_msgs
    tools
    cv_bridge
    se2_grid_core
    se2_grid_ros
    se2_grid_msgs
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OMPL_INCLUDE_DIRS}
    /usr/include/ompl-1.5
)


#if this catkin packge's header is used by other packages, use catkin_package to
#declare the include directories of this package.
catkin_package(
    INCLUDE_DIRS include 
)

add_library(kino_astar
    src/kino_astar.cpp
)
target_link_libraries(kino_astar 
    ompl
    ${catkin_LIBRARIES}

)
add_library(astar
    src/astar.cpp
)
target_link_libraries(astar 
    ${catkin_LIBRARIES}
)

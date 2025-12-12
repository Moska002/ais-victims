cmake_minimum_required(VERSION 3.0.2)
project(ais-victims)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH "/usr/lib/x86_64-linux-gnu")
add_compile_options(-std=c++17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  obstacles_msgs
  message_generation
)
find_package(OpenCV REQUIRED)

add_library(clipper2 STATIC
  external/Clipper2/CPP/Clipper2Lib/src/clipper.engine.cpp
  external/Clipper2/CPP/Clipper2Lib/src/clipper.offset.cpp
  external/Clipper2/CPP/Clipper2Lib/src/clipper.rectclip.cpp
)

target_include_directories(clipper2 
PUBLIC 
  external/Clipper2/CPP/Clipper2Lib/include
)

include_directories(
  include
  /usr/include/coin
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

set(LIB_FULL_gfortran "/usr/lib/libgfortran.so" CACHE FILEPATH "")

set(WITH_IPOPT ON CACHE BOOL "Enable IPOPT support")

set(IPOPT_INCLUDE_DIRS "/usr/include/coin" CACHE PATH "")
set(IPOPT_INCLUDE_DIR "/usr/include/coin" CACHE PATH "")
set(IPOPT_LIBRARIES "/usr/lib/libipopt.so" CACHE STRING "")
set(IPOPT_LIBRARY "/usr/lib/libipopt.so" CACHE STRING "")

set(WITH_BONMIN ON CACHE BOOL "Enable BONMIN support")
set(BONMIN_INCLUDE_DIRS "/usr/include/coin" CACHE PATH "")
set(BONMIN_LIBRARIES "/usr/lib/libbonmin.so" CACHE STRING "")
set(BONMIN_LIBRARY "/usr/lib/libbonmin.so" CACHE STRING "")

add_subdirectory(external/casadi)

add_executable(roadmap 
  src/roadmap.cpp src/draw.cpp src/dubins.cpp
  src/prm.cpp
)

target_include_directories(roadmap PRIVATE
  ${catkin_INCLUDE_DIRS}
  $<TARGET_PROPERTY:casadi,INTERFACE_INCLUDE_DIRECTORIES>
  /usr/include/coin
  external/clipper2
)

target_link_libraries(roadmap 
PUBLIC
  ${catkin_LIBRARIES}   # for ROS
  ${OpenCV_LIBS}        # link OpenCV
  Cbc
  OsiClp
  Clp
  CoinUtils
PRIVATE
  clipper2
  casadi
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs obstacles_msgs
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE)

install(TARGETS roadmap
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
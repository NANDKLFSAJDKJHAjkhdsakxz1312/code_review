cmake_minimum_required(VERSION 3.5)

#set(CMAKE_BUILD_TYPE Debug)

project(ws_ZDL_EC_MoveCapture LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
)
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib/cmake")
list(APPEND CMAKE_PREFIX_PATH "/home/pi/software/yaml_cpp_install/lib/cmake/yaml-cpp")
list(APPEND CMAKE_PREFIX_PATH "/home/pi/software/eigen_install/share/eigen3/cmake")

set(Eigen3_DIR "/home/pi/software/eigen_install/share/eigen3/cmake")
find_package(Eigen3 REQUIRED)

set(yaml-cpp_DIR "/home/pi/software/yaml_cpp_install/lib/cmake/yaml-cpp")
find_package(yaml-cpp REQUIRED)

set(Eigen3_DIR "/home/pi/software/eigen_install/share/eigen3/cmake")
find_package(Eigen3 REQUIRED)

set(yaml-cpp_DIR "/home/pi/software/yaml_cpp_install/lib/cmake/yaml-cpp")
find_package(yaml-cpp REQUIRED)

find_package(Qt5 COMPONENTS Widgets Core Gui REQUIRED)
find_package(ethercat-cpp REQUIRED)

find_package(spdlog REQUIRED)


  add_executable(ws_ZDL_EC_MoveCapture
    
    src/GlobalData.cpp
    src/mainwindow.ui
    src/humanoidrobot.cpp
    src/main.cpp
    src/mainwindow.cpp
    src/excute_motion_capture_data.cpp
    src/calculate.cpp
    src/identifier.cc
    src/zero_force_drag.cc
    src/robot_model.cc

    inc/basic_struct.h
    inc/GlobalData.h
    inc/mainwindow.h
    inc/humanoidrobot.h
    inc/joint_data_saver.h
    inc/excute_motion_capture_data.h
    inc/calculate.h
    inc/identifier.h
    inc/zero_force_drag.h
    inc/robot_model.h

    inc/device.h
    inc/device_manager.h
    


  )


target_include_directories(ws_ZDL_EC_MoveCapture
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    "/home/pi/software/eigen_install/include/eigen3"

)
target_link_libraries(ws_ZDL_EC_MoveCapture PRIVATE Qt5::Widgets)
target_link_libraries(ws_ZDL_EC_MoveCapture PRIVATE ethercat-cpp::ethercat-cpp)
target_link_libraries(ws_ZDL_EC_MoveCapture PRIVATE yaml-cpp)

target_link_libraries(ws_ZDL_EC_MoveCapture PRIVATE Eigen3::Eigen)

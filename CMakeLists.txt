cmake_minimum_required(VERSION 3.5)
set(CMAKE_BUILD_TYPE Debug)
project(ws_ZDL_EC_MoveCapture LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ==================== 库路径变量配置 ====================
# 用户只需修改这里的路径即可适应自己的环境
set(LOCAL_LIBRARY_BASE "/home/root/software")  # 修改为您的基础路径

set(QT5_PATH "${LOCAL_LIBRARY_BASE}/qtbase5.15.7_install")
set(ETHERCAT_PATH "${LOCAL_LIBRARY_BASE}/ethercat_igh_1.6_install")
set(SPDLOG_PATH "${LOCAL_LIBRARY_BASE}/spdlog_1.16_install")
set(EIGEN3_PATH "${LOCAL_LIBRARY_BASE}/eigen340_install")
set(YAML_CPP_PATH "${LOCAL_LIBRARY_BASE}/yaml-cpp_0.70_install")

# 输出路径信息用于调试
message(STATUS "QT5路径: ${QT5_PATH}")
message(STATUS "EtherCAT路径: ${ETHERCAT_PATH}")
message(STATUS "spdlog路径: ${SPDLOG_PATH}")
message(STATUS "Eigen3路径: ${EIGEN3_PATH}")
message(STATUS "yaml-cpp路径: ${YAML_CPP_PATH}")

# ==================== 添加库搜索路径 ====================
list(APPEND CMAKE_PREFIX_PATH 
    ${QT5_PATH}
    ${ETHERCAT_PATH}
    ${SPDLOG_PATH}
    ${EIGEN3_PATH}
    #${YAML_CPP_PATH}
)

# ==================== 包含目录设置 ====================
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/ecmaster
    ${EIGEN3_PATH}/include/eigen3
    ${SPDLOG_PATH}/include
    #${YAML_CPP_PATH}/include  # 使用手动设置的头文件目录
)

# ==================== 查找包 ====================

# 查找 Qt
find_package(QT NAMES Qt6 Qt5 COMPONENTS Widgets REQUIRED)
find_package(Qt${QT_VERSION_MAJOR} COMPONENTS Widgets Core Gui REQUIRED)

# 查找 EtherCAT
find_package(EtherCAT REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(ws_ZDL_EC_MoveCapture
    ui/mainwindow.ui
    ui/mainwindow.h
    ui/mainwindow.cpp
    ui/main.cpp

    src/GlobalData.cpp
    src/humanoidrobot.cpp
    src/excute_motion_capture_data.cpp
    src/calculate.cpp

    ecmaster/ecmaster.cpp
    ecmaster/config_parser.cpp

    controller/identifier.cpp
    controller/zero_force_drag.cpp
    controller/my_robot_model.cpp
    controller/impedance_controller.cpp
    controller/lowpass_filter.cpp
    controller/control_loop.cpp
    controller/control_types.cpp
    controller/duration.cpp
    controller/robot_state.cpp
    controller/rate_limiting.cpp
)

# ==================== 目标包含目录 ====================
target_include_directories(ws_ZDL_EC_MoveCapture
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include
    ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${EIGEN3_PATH}/include/eigen3
    ${SPDLOG_PATH}/include
    ${YAML_CPP_INCLUDE_DIR}
)

# ==================== 链接库 ====================
target_link_libraries(ws_ZDL_EC_MoveCapture 
  PRIVATE 
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Gui
    yaml-cpp::yaml-cpp  # 使用手动创建的目标
    EtherLab::ethercat
    spdlog::spdlog
)

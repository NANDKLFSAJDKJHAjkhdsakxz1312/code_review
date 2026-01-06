cmake_minimum_required(VERSION 3.10)
set(CMAKE_BUILD_TYPE Debug)
project(ws_ZDL_EC_MoveCapture LANGUAGES CXX)

set(CMAKE_CXX_VISIBILITY_PRESET hidden) # 默认隐藏所有符号
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 建议避免使用全局设置include_directories() ，应改用target_include_directories()
# ==================== 1.设置包路径 ====================

# 用户只需修改这里的路径即可适应自己的环境
set(LOCAL_LIBRARY_BASE "/home/root/software")  # 修改为您的基础路径

set(EIGEN3_PATH "${LOCAL_LIBRARY_BASE}/eigen3.4.0_install")
set(QT5_PATH "${LOCAL_LIBRARY_BASE}/qt5.15.18_install")
set(ETHERCAT_PATH "${LOCAL_LIBRARY_BASE}/ethercat_igh1.6_install")
set(YAML_CPP_PATH "${LOCAL_LIBRARY_BASE}/yaml-cpp0.8.0_install")
set(SPDLOG_PATH "${LOCAL_LIBRARY_BASE}/spdlog1.16.0_install")

# set(EIGEN3_PATH "${LOCAL_LIBRARY_BASE}/eigen340_install")
# set(QT5_PATH "${LOCAL_LIBRARY_BASE}/qtbase5.15.7_install")
# set(ETHERCAT_PATH "${LOCAL_LIBRARY_BASE}/ethercat_install")
# set(YAML_CPP_PATH "${LOCAL_LIBRARY_BASE}/yaml-cpp_0.70_install")
# set(SPDLOG_PATH "${LOCAL_LIBRARY_BASE}/spdlog_install")

list(APPEND CMAKE_PREFIX_PATH 
    ${QT5_PATH}
    ${ETHERCAT_PATH}
    ${SPDLOG_PATH}
    ${EIGEN3_PATH}
    ${YAML_CPP_PATH}
)

# ==================== 2.查找包 ====================
# head only 不需要查找包，只需要添加到target_include_directories()中
message("EtherCAT_DIR = ${EtherCAT_DIR}")
# 1/5 Qt5
find_package(Qt5 COMPONENTS Widgets Core Gui REQUIRED)
if(Qt5_FOUND)
    message(STATUS "1/5 Found Qt5")
endif()

# 2/5 EtherCAT
find_package(EtherCAT REQUIRED)
if(EtherCAT_FOUND)
    message(STATUS "2/5 Found EtherCAT")
endif()

# 3/5 yaml-cpp
find_package(yaml-cpp REQUIRED)
if(yaml-cpp_FOUND)
    message(STATUS "3/5 Found yaml-cpp")
endif()

# 4/5 Eigen3
find_package(Eigen3 REQUIRED)
if(Eigen3_FOUND)
    message(STATUS "4/5 Found Eigen3")
endif()

# 5/5 spdlog
find_package(spdlog REQUIRED)
if(spdlog_FOUND)
    message(STATUS "5/5 Found spdlog")
endif()

# ==================== 3.添加目标 ====================

set(SDK_DIR "/home/root/software/zdl-ecmaster")
include_directories(${SDK_DIR})
link_directories(${SDK_DIR})


set(SDK_DIR "/home/root/software/zdl-ecmaster")
include_directories(${SDK_DIR})
link_directories(${SDK_DIR})

add_executable(ws_ZDL_EC_MoveCapture
    ui/mainwindow.ui
    ui/mainwindow.h
    ui/mainwindow.cpp
    ui/main.cpp

    src/GlobalData.cpp
    src/humanoidrobot.cpp

    motionCapture/excute_motion_capture_data.cpp
    motionCapture/calculate.cpp

    controller/controller_thread.cpp
    controller/identifier.cpp
    controller/zero_force_drag.cpp
    controller/my_robot_model.cpp
    controller/impedance_controller.cpp
    controller/lowpass_filter.cpp
    controller/control_loop.cpp
    controller/control_types.cpp
    controller/duration.cpp
    # controller/robot_state.cpp
    controller/rate_limiting.cpp
    controller/controller_impl.cpp

    communication/MotionCommunicator.cpp
    device/joint_manager.cpp
)

add_executable(demo
    demo/mainwindow.ui
    demo/mainwindow.h
    demo/mainwindow.cpp
    demo/main.cpp

    src/GlobalData.cpp
    src/humanoidrobot.cpp

    motionCapture/excute_motion_capture_data.cpp
    motionCapture/calculate.cpp

    controller/controller_thread.cpp
    controller/identifier.cpp
    controller/zero_force_drag.cpp
    controller/my_robot_model.cpp
    controller/impedance_controller.cpp
    controller/lowpass_filter.cpp
    controller/control_loop.cpp
    controller/control_types.cpp
    controller/duration.cpp
    # controller/robot_state.cpp
    controller/rate_limiting.cpp
    controller/controller_impl.cpp
    controller/controller_impl.cpp

    communication/MotionCommunicator.cpp
    device/joint_manager.cpp
)

# ==================== 4.目标包含目录 ====================
target_include_directories(ws_ZDL_EC_MoveCapture
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/device
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include # if head only
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib # if head only
    # ${EIGEN3_PATH}/include/eigen3 # if head only
    # ${SPDLOG_PATH}/include #  if head only
)

target_include_directories(demo
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/device
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include # if head only
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib # if head only
    # ${EIGEN3_PATH}/include/eigen3 # if head only
    # ${SPDLOG_PATH}/include #  if head only
)

target_include_directories(demo
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/device
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/include # if head only
    # ${CMAKE_CURRENT_SOURCE_DIR}/ethercat/lib # if head only
    # ${EIGEN3_PATH}/include/eigen3 # if head only
    # ${SPDLOG_PATH}/include #  if head only
)

# ==================== 5.目标链接库 ====================
target_link_libraries(ws_ZDL_EC_MoveCapture 
  PRIVATE 
    Qt5::Widgets
    Qt5::Core
    Qt5::Gui
    EtherLab::ethercat
    yaml-cpp::yaml-cpp
    spdlog::spdlog
    Eigen3::Eigen
    zdl_ecmaster
)

target_link_libraries(demo
  PRIVATE 
    Qt5::Widgets
    Qt5::Core
    Qt5::Gui
    EtherLab::ethercat
    yaml-cpp::yaml-cpp
    spdlog::spdlog
    Eigen3::Eigen
    zdl_ecmaster
    zdl_ecmaster
)

target_link_libraries(demo
  PRIVATE 
    Qt5::Widgets
    Qt5::Core
    Qt5::Gui
    EtherLab::ethercat
    yaml-cpp::yaml-cpp
    spdlog::spdlog
    Eigen3::Eigen
    zdl_ecmaster
)

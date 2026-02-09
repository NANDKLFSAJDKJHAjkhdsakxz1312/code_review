cmake_minimum_required(VERSION 3.16)

#cmake_policy(SET CMP0167 OLD)  # 必须在 project() 前设置
project(ws_ZDL_EC_MoveCapture LANGUAGES CXX)

set(IGH_PDO_TYPE STATIC)   

if(${IGH_PDO_TYPE} STREQUAL "STATIC")
    add_definitions(-DCOMPILE_IGH_PDO_STATIC)
elseif(${IGH_PDO_TYPE} STREQUAL "DYNAMIC")
    add_definitions(-DCOMPILE_IGH_PDO_DYNAMIC)
else()
    message(FATAL_ERROR "[CMake ERROR] The IGH_PDO_TYPE is error")
endif()

set(CMAKE_BUILD_TYPE Debug)

set(CMAKE_CXX_VISIBILITY_PRESET hidden) # 默认隐藏所有符号
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(Boost_FILESYSTEM_LIBRARY "/home/root/software/boost_1.85.0_install/lib/libboost_filesystem.so")
set(Boost_SERIALIZATION_LIBRARY "/home/root/software/boost_1.85.0_install/lib/libboost_serialization.so")
set(Boost_SYSTEM_LIBRARY "/home/root/software/boost_1.85.0_install/lib/libboost_system.so")
set(Boost_INCLUDE_DIR "/home/root/software/boost_1.85.0_install/include")


# 建议避免使用全局设置include_directories() ，应改用target_include_directories()
# ==================== 1.设置包路径 ====================

set(SDK_DIR "/home/root/software/zdl-ecmaster")
include_directories(${SDK_DIR})
link_directories(${SDK_DIR})

# 用户只需修改这里的路径即可适应自己的环境
set(LOCAL_LIBRARY_BASE "/home/root/software")  # 修改为您的基础路径

set(EIGEN3_PATH "${LOCAL_LIBRARY_BASE}/eigen3.4.0_install")
set(QT5_PATH "${LOCAL_LIBRARY_BASE}/qt5.15.18_install")
set(ETHERCAT_PATH "${LOCAL_LIBRARY_BASE}/ethercat_igh1.6_install")
set(YAML_CPP_PATH "${LOCAL_LIBRARY_BASE}/yaml-cpp0.8.0_install")
set(SPDLOG_PATH "${LOCAL_LIBRARY_BASE}/spdlog1.16.0_install")
set(pinocchio_PATH "${LOCAL_LIBRARY_BASE}/pinocchio380_install")
set(boost_PATH "${LOCAL_LIBRARY_BASE}/boost_1.85.0_install") # for pinocchio
set(ecmaster_PATH "${LOCAL_LIBRARY_BASE}/zdl_ecmaster")
list(APPEND CMAKE_PREFIX_PATH 
    ${QT5_PATH}
    ${ETHERCAT_PATH}
    ${SPDLOG_PATH}
    ${EIGEN3_PATH}
    ${YAML_CPP_PATH}
    ${pinocchio_PATH}
    ${boost_PATH}
    ${ecmaster_PATH}
)

message(STATUS "CMAKE_PREFIX_PATH = ${CMAKE_PREFIX_PATH}")

# ==================== 2.查找包 ====================
# head only 不需要查找包，只需要添加到target_include_directories()中
message("EtherCAT_DIR = ${EtherCAT_DIR}")
# 1/6 Qt5
find_package(Qt5 COMPONENTS Widgets Core Gui REQUIRED)
if(Qt5_FOUND)
    message(STATUS "1/6 Found Qt5")
endif()
qt_add_resources(RESOURCES resources.qrc)

# 2/6 EtherCAT
find_package(EtherCAT REQUIRED)
if(EtherCAT_FOUND)
    message(STATUS "2/6 Found EtherCAT")
endif()

# 3/6 yaml-cpp
find_package(yaml-cpp REQUIRED)
if(yaml-cpp_FOUND)
    message(STATUS "3/6 Found yaml-cpp")
endif()

# 4/6 Eigen3
find_package(Eigen3 REQUIRED)
if(Eigen3_FOUND)
    message(STATUS "4/6 Found Eigen3")
endif()

# 5/6 spdlog
find_package(spdlog REQUIRED)
if(spdlog_FOUND)
    message(STATUS "5/6 Found spdlog")
endif()

# 6/6 pinocchio
find_package(pinocchio REQUIRED)
if(pinocchio_FOUND)
    message(STATUS "6/6 Found pinocchio")
endif()

# ==================== ws_ZDL_EC_MoveCapture ====================

# add_executable(ws_ZDL_EC_MoveCapture
#     ui/mainwindow.ui
#     ui/mainwindow.h
#     ui/mainwindow.cpp
#     ui/main.cpp

#     src/GlobalData.cpp
#     src/humanoidrobot.cpp

#     motionCapture/excute_motion_capture_data.cpp
#     motionCapture/calculate.cpp

#     controller/controller_thread.cpp
#     controller/identifier.cpp
#     controller/zero_force_drag.cpp
#     controller/impedance_controller.cpp
#     controller/lowpass_filter.cpp
#     controller/control_loop.cpp
#     controller/control_types.cpp
#     controller/duration.cpp
#     controller/rate_limiting.cpp
#     controller/controller_impl.cpp
#     controller/robot_model_self.cpp
#     controller/robot_model_pino.cpp

#     communication/MotionCommunicator.cpp
#     device/joint_manager.cpp
#     fsm/robot_fsm.cpp
# )

# target_include_directories(ws_ZDL_EC_MoveCapture
#   PUBLIC
#     ${CMAKE_CURRENT_SOURCE_DIR}/inc
#     ${CMAKE_CURRENT_SOURCE_DIR}/src
#     ${CMAKE_CURRENT_SOURCE_DIR}/device
#     ${CMAKE_CURRENT_SOURCE_DIR}/fsm
#     ${pinocchio_INCLUDE_DIRS}
# )

# target_link_libraries(ws_ZDL_EC_MoveCapture
#   PRIVATE 
#     Qt5::Widgets
#     Qt5::Core
#     Qt5::Gui
#     EtherLab::ethercat
#     yaml-cpp::yaml-cpp
#     spdlog::spdlog
#     Eigen3::Eigen
#     pinocchio::pinocchio
#     zdl_ecmaster
# )

# ==================== demo ====================

# target_include_directories(ws_ZDL_EC_MoveCapture
#   PUBLIC
#     ${CMAKE_CURRENT_SOURCE_DIR}/inc
#     ${CMAKE_CURRENT_SOURCE_DIR}/src
#     ${CMAKE_CURRENT_SOURCE_DIR}/device
#     ${CMAKE_CURRENT_SOURCE_DIR}/fsm
#     ${pinocchio_INCLUDE_DIRS}
# )

# target_link_libraries(ws_ZDL_EC_MoveCapture
#   PRIVATE 
#     Qt5::Widgets
#     Qt5::Core
#     Qt5::Gui
#     EtherLab::ethercat
#     yaml-cpp::yaml-cpp
#     spdlog::spdlog
#     Eigen3::Eigen
#     pinocchio::pinocchio
#     zdl_ecmaster
# )

# ==================== demo ====================
add_executable(demo
    demo/mainwindow.ui
    demo/mainwindow.h
    demo/mainwindow.cpp
    demo/main.cpp

    controller/control_types_local.cpp
    motionCapture/ringbuffer.cpp
    controller/controller_thread.cpp
    controller/identifier.cpp
    controller/zero_force_drag.cpp
    controller/impedance_controller_new.cpp
    controller/lowpass_filter.cpp
    controller/rate_limiting.cpp
    controller/controller_impl.cpp
    controller/robot_model_self.cpp
    controller/robot_model_pino.cpp
    
    controller/device/GlobalData.cpp
    controller/device/humanoidrobot.cpp
    controller/device/joint_manager.cpp
    controller/device/robot_fsm.cpp
    motionCapture/excute_motion_capture_data.cpp
    motionCapture/calculate.cpp
    communication/MotionCommunicator.cpp

    ${RESOURCES}
)

if(IGH_PDO_TYPE STREQUAL "STATIC")
  target_compile_definitions(demo PRIVATE IGH_PDO_STATIC)
elseif(IGH_PDO_TYPE STREQUAL "DYNAMIC")
  target_compile_definitions(demo PRIVATE IGH_PDO_DYNAMIC)
else()
  message(FATAL_ERROR "IGH_PDO_TYPE must be STATIC or DYNAMIC")
endif()

target_include_directories(demo
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/controller
    ${CMAKE_CURRENT_SOURCE_DIR}/controller/device
    ${pinocchio_INCLUDE_DIRS}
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
    pinocchio::pinocchio
    zdl_ecmaster
)
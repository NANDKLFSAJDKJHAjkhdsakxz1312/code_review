cmake_minimum_required(VERSION 3.10)
project(ZdlController LANGUAGES CXX)

# ==================== 1. 编译设置 ====================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release) 

# 隐藏非 API 符号
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)

# ==================== 2. 路径设置 ====================
set(LOCAL_LIBRARY_BASE "/home/root/software")

set(ETHERCAT_PATH   "${LOCAL_LIBRARY_BASE}/ethercat_igh1.6_install")
set(SPDLOG_PATH     "${LOCAL_LIBRARY_BASE}/spdlog1.16.0_install")
set(YAML_CPP_PATH   "${LOCAL_LIBRARY_BASE}/yaml-cpp0.8.0_install")
set(EIGEN3_PATH     "${LOCAL_LIBRARY_BASE}/eigen3.4.0_install")
set(PINOCCHIO_PATH  "${LOCAL_LIBRARY_BASE}/pinocchio380_install")
set(BOOST_PATH      "${LOCAL_LIBRARY_BASE}/boost_1.85.0_install")
set(ECMASTER_SDK    "${LOCAL_LIBRARY_BASE}/zdl-ecmaster")

# 统一提取各依赖的动态库目录 (注意检查是 lib 还是 lib64)
set(YAML_LIB_DIR    "${YAML_CPP_PATH}/lib64")
set(SPDLOG_LIB_DIR  "${SPDLOG_PATH}/lib64")
set(PINO_LIB_DIR    "${PINOCCHIO_PATH}/lib64")
set(BOOST_LIB_DIR   "${BOOST_PATH}/lib")
set(ETHERCAT_LIB_DIR "${ETHERCAT_PATH}/lib")

# ==================== 3. 生成动态库 ====================
set(CONTROLLER_SRCS
    controller_impl.cpp
    controller_thread.cpp
    control_loop.cpp
    control_types_local.cpp
    duration.cpp
    identifier.cpp
    impedance_controller.cpp
    lowpass_filter.cpp
    rate_limiting.cpp
    robot_model_pino.cpp
    robot_model_self.cpp
    zero_force_drag.cpp

    device/GlobalData.cpp
    device/hand_manager.cpp
    device/joint_manager.cpp
    device/humanoidrobot.cpp
    device/robot_fsm.cpp
)

add_library(zdl_controller SHARED ${CONTROLLER_SRCS})

# --- 核心修复：设置 RPATH 传递逻辑 ---
# 这样在编译 Demo 时，链接器会自动顺着 zdl_controller 找到它的“小伙伴”
set_target_properties(zdl_controller PROPERTIES
    VERSION 1.0.0
    SOVERSION 1
    OUTPUT_NAME "zdl_controller"
    BUILD_WITH_INSTALL_RPATH FALSE
    INSTALL_RPATH_USE_LINK_PATH TRUE
    # 注入依赖库的绝对路径，解决 Demo 编译时的 Warning
    INSTALL_RPATH "${YAML_LIB_DIR};${ETHERCAT_LIB_DIR};${SPDLOG_LIB_DIR};${PINO_LIB_DIR};${BOOST_LIB_DIR};/usr/local/lib64;$ORIGIN"
)

target_compile_definitions(zdl_controller PRIVATE BUILDING_CONTROLLER_LIB)

# ==================== 4. 包含路径 ====================
target_include_directories(zdl_controller
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}           
    ${CMAKE_CURRENT_SOURCE_DIR}/device    
    ${CMAKE_CURRENT_SOURCE_DIR}/..        
    ${BOOST_PATH}/include
    ${ETHERCAT_PATH}/include
    ${YAML_CPP_PATH}/include
    ${ECMASTER_SDK}
    ${SPDLOG_PATH}/include
    ${EIGEN3_PATH}/include/eigen3
    ${PINOCCHIO_PATH}/include
)

# ==================== 5. 链接依赖 ====================
target_link_libraries(zdl_controller 
  PRIVATE 
    "${YAML_LIB_DIR}/libyaml-cpp.so"
    "${ETHERCAT_LIB_DIR}/libethercat.so"
    "${ECMASTER_SDK}/libzdl_ecmaster.so"
    "${SPDLOG_LIB_DIR}/libspdlog.so"
    
    # Pinocchio 核心 + 解析库 (对应 libpinocchio_parsers.so)
    "${PINO_LIB_DIR}/libpinocchio_default.so"
    "${PINO_LIB_DIR}/libpinocchio_parsers.so"    # <--- 解析 URDF 的符号在这里
    
    # Boost 完整家族 (解决警告和依赖)
    "${BOOST_LIB_DIR}/libboost_system.so"
    "${BOOST_LIB_DIR}/libboost_filesystem.so"
    "${BOOST_LIB_DIR}/libboost_serialization.so" # 解决 pinocchio 依赖警告
    "${BOOST_LIB_DIR}/libboost_atomic.so"        # 解决 filesystem 依赖警告
    
    pthread rt dl
)

# 强制链接器搜索这些路径以解决编译时的间接引用
target_link_options(zdl_controller PRIVATE 
    "-Wl,-rpath-link,${SPDLOG_LIB_DIR}"
    "-Wl,-rpath-link,${PINO_LIB_DIR}"
    "-Wl,-rpath-link,${ETHERCAT_LIB_DIR}"
)

# ==================== 6. 安装与发布 (make install) ====================
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${LOCAL_LIBRARY_BASE}/zdl-controller-sdk" CACHE PATH "..." FORCE)
endif()

install(TARGETS zdl_controller
    LIBRARY DESTINATION .    
    COMPONENT Runtime
)

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/"
    DESTINATION include
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

# 安装依赖的 yaml-cpp 库到 SDK 根目录，实现自包含
install(FILES 
    "${YAML_LIB_DIR}/libyaml-cpp.so.0.8"
    "${YAML_LIB_DIR}/libyaml-cpp.so"
    DESTINATION .
)

install(CODE "MESSAGE(\"--------------------------------------------------\")")
install(CODE "MESSAGE(\" [Success] zdl_controller_sdk r1.0.0 已安装至: \${CMAKE_INSTALL_PREFIX}\")")
install(CODE "MESSAGE(\"--------------------------------------------------\")")
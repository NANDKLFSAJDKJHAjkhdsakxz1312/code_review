cmake_minimum_required(VERSION 3.10)
project(ZdlEthercatMaster LANGUAGES CXX)

# ==================== 1. 商业保护与编译设置 ====================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release) 

# 【核心保护】: 默认隐藏所有符号
# 这样除了你明确开放的接口，IGH 的符号和内部逻辑对外部不可见
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)

# ==================== 2. 依赖路径设置 ====================
# 请根据实际情况修改这个 base path
set(LOCAL_LIBRARY_BASE "/home/root/software")

set(ETHERCAT_PATH "${LOCAL_LIBRARY_BASE}/ethercat_igh1.6_install")
set(YAML_CPP_PATH "${LOCAL_LIBRARY_BASE}/yaml-cpp0.8.0_install")
set(SPDLOG_PATH   "${LOCAL_LIBRARY_BASE}/spdlog1.16.0_install")

# 添加 cmake 搜索路径以便 find_package 能找到配置文件
list(APPEND CMAKE_PREFIX_PATH ${ETHERCAT_PATH} ${SPDLOG_PATH} ${YAML_CPP_PATH})

# ==================== 3. 查找依赖包 ====================
message(STATUS "========== Dependency Check ==========")

# 3.1 EtherCAT (我们要用静态库，手动指定)
set(ETHERCAT_STATIC_LIB "${ETHERCAT_PATH}/lib/libethercat.a")

if(EXISTS "${ETHERCAT_STATIC_LIB}")
    message(STATUS " [OK] EtherCAT Static Lib found: ${ETHERCAT_STATIC_LIB}")
else()
    message(FATAL_ERROR " [ERROR] EtherCAT Static Lib NOT found at: ${ETHERCAT_STATIC_LIB}\n Please ensure IGH is compiled and installed.")
endif()

# 3.2 yaml-cpp (保持标准查找，通常是动态库)
find_package(yaml-cpp REQUIRED)
if(yaml-cpp_FOUND)
    message(STATUS " [OK] yaml-cpp found")
else()
    message(FATAL_ERROR " [ERROR] yaml-cpp NOT found")
endif()

# 3.3 spdlog (保持标准查找，通常是动态库)
find_package(spdlog REQUIRED)
if(spdlog_FOUND)
    message(STATUS " [OK] spdlog found")
else()
    message(FATAL_ERROR " [ERROR] spdlog NOT found")
endif()

message(STATUS "======================================")

# ==================== 4. 生成动态库 ====================
add_library(zdl_ecmaster SHARED
    ../ecmaster.cpp
    ../ec_sdo_api.cpp
    ../config_parser.cpp
)

target_compile_definitions(zdl_ecmaster PRIVATE BUILDING_MY_LIB)

# ==================== 5. 包含路径 ====================
target_include_directories(zdl_ecmaster
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${ETHERCAT_PATH}/include  # IGH 头文件
    ${SPDLOG_PATH}/include    
    ${YAML_CPP_PATH}/include  # 显式添加 yaml 头文件路径以防万一
)

# ==================== 6. 链接依赖 (混合模式) ====================
target_link_libraries(zdl_ecmaster 
  PRIVATE 
    # 【静态链接 IGH】：彻底解决符号版本不匹配问题
    ${ETHERCAT_STATIC_LIB}
    
    # 【动态链接其他库】：省去重编译这些库的麻烦
    yaml-cpp::yaml-cpp
    spdlog::spdlog
    
    # 静态链接 IGH 通常需要手动补充它依赖的底层系统库
    pthread
    rt
)

# 【关键】：防止静态链接进来的 IGH 符号泄露出去
# 这会把 libethercat.a 中的符号全部变成 LOCAL，避免和你同事系统里的库冲突
target_link_options(zdl_ecmaster PRIVATE "-Wl,--exclude-libs,libethercat.a")

# ==================== 7. 脱衣 (Strip) ====================
# if(UNIX AND NOT APPLE)
#     add_custom_command(TARGET zdl_ecmaster POST_BUILD
#         COMMAND strip --strip-unneeded $<TARGET_FILE:zdl_ecmaster>
#         COMMENT "Stripping symbols from library for security"
#     )
# endif()

# ==================== 8. 自动化打包 (Final Packaging) ====================

# 1. 定义打包目标的路径
# ${CMAKE_BINARY_DIR} 代表你的 build 目录
# 所以 ../release 就代表 build 的同级目录下创建一个 release 文件夹
get_filename_component(PARENT_DIR ${CMAKE_BINARY_DIR} DIRECTORY)
set(RELEASE_DIR "/home/root/software/zdl-ecmaster")

# 2. 定义需要打包的头文件列表
# 根据你的 ls 输出和之前的 ../ecmaster 路径结构
set(MY_HEADERS
    "${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster/ecmaster.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster/ec_sdo_api.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster/config_parser.h"
    # 如果 config.h 是必须暴露给客户的配置定义，也请加上：
    "${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster/config.h"
)

# 3. 添加打包命令
add_custom_command(TARGET zdl_ecmaster POST_BUILD
    COMMENT "正在打包发布文件到: ${RELEASE_DIR} ..."

    # (A) 创建目录 (如果不存在)
    COMMAND ${CMAKE_COMMAND} -E make_directory ${RELEASE_DIR}

    # (B) 复制库文件 (.so)
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:zdl_ecmaster> ${RELEASE_DIR}

    # (C) 复制头文件
    COMMAND ${CMAKE_COMMAND} -E copy ${MY_HEADERS} ${RELEASE_DIR}

    # (D) (可选) 如果你想把那个 yaml 配置文件也一起带上作为示例
    # COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/../ecmaster/config_master.yaml" ${RELEASE_DIR}

    # (E) 打印成功提示
    COMMAND ${CMAKE_COMMAND} -E echo "--------------------------------------------------"
    COMMAND ${CMAKE_COMMAND} -E echo " [Package Success] 发布包已生成！"
    COMMAND ${CMAKE_COMMAND} -E echo " 路径: ${RELEASE_DIR}"
    COMMAND ${CMAKE_COMMAND} -E echo " 包含: libzdl_ecmaster.so 及相关头文件"
    COMMAND ${CMAKE_COMMAND} -E echo "--------------------------------------------------"
)
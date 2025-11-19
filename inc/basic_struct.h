#ifndef BASIC_STRUCT_H_
#define BASIC_STRUCT_H_

#include "spdlog/spdlog.h"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"

#include <yaml-cpp/yaml.h>

// TestOnly--需要控制运动的关节
static const size_t ACTIVE_MOTORS_COUNT = 1;
// 实际上需要连接和读取的关节
static const size_t NUM_OF_JOINTS = 7;
// 总共有多少个关节(取决于轨迹规划算法用了多少个关节)
static const size_t JOINTS_NUM = 17;

static constexpr double ANGLE_OFFSET = 180.0;
static constexpr double FULL_CIRCLE_DEG = 360.0;
static constexpr int HALF_ROTATION_OFFSET = 32768;
static constexpr int FULL_ROTATION_PULSES = 65536;
// 关节零位偏置、减速比、旋转方向、关节限位
struct JointParam
{
    int32_t offset;
    int32_t ratio;
    bool round_flag;
    int32_t upper_limit;
    int32_t lower_limit;
    JointParam() : offset(0), ratio(1), round_flag(false),upper_limit(999999),lower_limit(-999999) {}
};
// PDO注册用数据报文
struct MotorDatagram
{
    volatile uint16_t *control_word = nullptr;                  // 控制字
    volatile const uint16_t *error_code = nullptr;              // 错误码
    volatile const uint16_t *status_word = nullptr;             // 状态字
    volatile int8_t *mode_of_operation = nullptr;               // 运行模式
    volatile const int8_t *mode_of_operation_display = nullptr; // 当前模式

    volatile int32_t *target_position = nullptr;                // 目标位置
    volatile int32_t *target_velocity = nullptr;                // 目标速度
    volatile int32_t *target_torque = nullptr;                  // 目标转矩

    volatile const int32_t *position_actual_value = nullptr;    // 实际位置
    volatile const int32_t *velocity_actual_value = nullptr;    // 实际速度
    volatile const int32_t *torque_actual_value = nullptr;      // 实际转矩
    volatile const int16_t *torque_motor_value = nullptr;      // 实际转矩

    //volatile const float *actual_velocity_rad_s = nullptr;      // 实际速度（弧度/秒）
    //volatile const float *actual_position_rad = nullptr;        // 实际位置（弧度）
    //volatile const uint32_t *motor_current_max;                 // 电机最大电流             
    //volatile const int16_t *actual_current_rate;                // 实际电流-与最大电流的比例（0~1000）
    //volatile float *kp = nullptr;                               // 位置/速度环增益 kp
    //volatile float *kd = nullptr;                               // 速度环增益 kd
    //volatile float *target_position_rad = nullptr;              // 目标位置（弧度）
    //volatile float *target_torque_nm = nullptr;                 // 目标转矩（牛米）
    //volatile float *target_velocity_rad_s = nullptr;            // 目标速度（弧度/秒）
    //volatile uint32_t *profile_velocity = nullptr;              // PP轮廓速度
    //volatile uint32_t *profile_acceleration = nullptr;          // PP轮廓加速度
    //volatile uint32_t *max_profile_velocity = nullptr;          // maxPP轮廓加速度

    volatile uint16_t *brake_ctrl = nullptr;                     // 抱闸控制

};

struct JointModule
{
    int joint_id; // 关节ID
    int slave_id; // 所属的从站ID
    int sub_id;   // 在该从站下的子ID
    int card_slave_id;    // 电机控制卡的slaveID
    int16_t brake_addr; // 刹车pdo在控制卡的地址
    int32_t torque_addr;

    JointParam jointParams;
    MotorDatagram data;

    bool isValid; //表示该关节是否成功在config.yaml文件中读取到相关配置
    // 默认构造函数
    JointModule() 
        : joint_id(-1)
        , slave_id(-1)
        , sub_id(-1)
        , card_slave_id(-1)
        , brake_addr(-1)
        , isValid(false)
        , jointParams()
        , data()
    {

    }
};

// 枚举表示当前电机的运行模式，增加可读性
enum OP_MODE : int8_t
{

    CST_Mode = 0x0A,
    CSP_Mode = 0x08,
    CSV_Mode = 0x09,
    Not_Init = 0x00
};

// 映射关节与从站ID
enum jointMap
{
    righrArm0 = 0,
    righrArm1 = 1,  // 自动为1
    righrArm2 = 2,  // 自动为2
    righrArm3 = 3,  // 自动为3
    righrArm4 = 4,  // 自动为4
    righrArm5 = 5,  // 自动为5
    righrArm6 = 6,  // 自动为6
    leftArm7 = 7,   // 自动为7
    leftArm8 = 8,   // 自动为8
    leftArm9 = 9,   // 自动为9
    leftArm10 = 10, // 自动为10
    leftArm11 = 11, // 自动为11
    leftArm12 = 12, // 自动为12
    leftArm13 = 13, // 自动为13
    neck14 = 14,    // 自动为14
    neck15 = 15,    // 自动为15
    waist16 = 16,   // 自动为16
};

// CIA402 使能序列控制字 (4个步骤)
static constexpr std::array<uint16_t, 4> ENABLE_SEQUENCE = {
    0x0080,
    0x0006, // 保持使能 (维持状态)
    0x0007, // 维持状态
    0x000F, // 维持状态
};
// 状态管理
enum class EnableState
{
    DISABLED, // 已禁用
    ENABLING, // 使能中
    ENABLED,  // 已使能
    DISABLING // 下使能中
};

// // 简化的使能阶段表，仅包含控制字
// static const uint16_t enableControlWords[] = {
//     0x06, // Reset fault -> Switch on disabled
//     0x86, // Disable voltage -> Ready to switch on
//     0x86, // Disable voltage -> Ready to switch on
//     0x06, // Shutdown -> Switch on disabled
//     0x07, // Switch on -> Switched on
//     0x0F, // Enable operation -> Operation enabled
//     0x1F, // Maintain operation enabled
// };

// 状态位-掩码定义 - 所有模式共用
constexpr uint16_t READY_TO_SWITCH_ON_MASK = 0x0001;    // Bit0
constexpr uint16_t SWITCH_ON_MASK = 0x0002;             // Bit1
constexpr uint16_t OPERATION_ENABLED_MASK = 0x0004;     // Bit2
constexpr uint16_t FAULT_MASK = 0x0008;                 // Bit3
constexpr uint16_t VOLTAGE_ENABLED_MASK = 0x0010;       // Bit4
constexpr uint16_t QUICK_STOP_MASK = 0x0020;            // Bit5
constexpr uint16_t SWITCH_ON_DISABLED_MASK = 0x0040;    // Bit6
constexpr uint16_t WARNING_MASK = 0x0080;               // Bit7
constexpr uint16_t REMOTE_MASK = 0x0200;                // Bit9
constexpr uint16_t TARGET_REACH_MASK = 0x0400;          // Bit10
constexpr uint16_t INTERNAL_LIMIT_ACTIVE_MASK = 0x0800; // Bit11
constexpr uint16_t DRIVE_FOLLOW_COMMAND_MASK = 0x1000;  // Bit12

// 状态位掩码定义 - 轮廓位置模式专用
constexpr uint16_t TARGET_REACHED_MASK_PP = 0x0400;        // Bit6 (PP模式)
constexpr uint16_t SET_POINT_ACKNOWLEDGE_MASK_PP = 0x1000; // Bit12 (PP模式)
constexpr uint16_t FOLLOWING_ERROR_MASK_PP = 0x2000;       // Bit13 (PP模式)

constexpr uint16_t DISABLE_SELF_MODULE = 0x0002;       // 下使能命令


// Task的初始化参数
struct TaskInitParams
{
    int affinity;
    int64_t cycle_time;
    int priority;
    int master_id;
    std::string eni_file;

    // 构造函数
    TaskInitParams() : affinity(0), cycle_time(0), priority(0), master_id(0) {}

    // 带参数的构造函数
    TaskInitParams(int aff, int64_t cycle, int prio, int master, const std::string &eni)
        : affinity(aff), cycle_time(cycle), priority(prio), master_id(master), eni_file(eni) {}

};

// // 定义任务配置结构体
// struct TaskConfig {
//     int cpu_affinity = 0;
//     uint64_t cycle_time = 8000000;
//     int priority = 99;
//     int master_id = 0;
//     std::string eni_file = "../joint_config/pdo_using.xml";
// };

// // 从YAML文件加载任务配置的函数
// TaskConfig loadTaskConfigFromYaml(const std::string& config_path) {
//     TaskConfig config;
    
//     try {
//         YAML::Node yaml_config = YAML::LoadFile(config_path);
        
//         if (yaml_config["task"] && yaml_config["task"].IsSequence() && yaml_config["task"].size() > 0) {
//             const YAML::Node& task_node = yaml_config["task"][0];
            
//             if (task_node["cpu_affinity"]) {
//                 config.cpu_affinity = task_node["cpu_affinity"].as<int>(0);
//             }
            
//             if (task_node["cycle_time"]) {
//                 config.cycle_time = task_node["cycle_time"].as<uint64_t>(8000000);
//             }
            
//             if (task_node["priority"]) {
//                 config.priority = task_node["priority"].as<int>(99);
//             }
            
//             if (task_node["master_id"]) {
//                 config.master_id = task_node["master_id"].as<int>(0);
//             }
            
//             if (task_node["eni_file"]) {
//                 config.eni_file = task_node["eni_file"].as<std::string>("../joint_config/pdo_using.xml");
//             }
//         }
        
//         spdlog::info("任务配置加载成功: CPU亲和性={}, 周期={}ns, 优先级={}, 主站ID={}, ENI文件={}",
//                     config.cpu_affinity, config.cycle_time, config.priority, 
//                     config.master_id, config.eni_file);
//     }
//     catch (const YAML::Exception& e) {
//         spdlog::error("YAML解析错误: {}", e.what());
//     }
//     catch (const std::exception& e) {
//         spdlog::error("加载任务配置时发生错误: {}", e.what());
//     }
    
//     return config;
// }

#endif
#pragma once

#include <string>
#include <cstdint>
#include <vector>

namespace config {

struct ServerConfig {
    std::string host = "0.0.0.0";
    uint16_t port = 1502;  // 非 root 可绑定；与 cbct_client 默认值一致
    uint32_t max_connections = 16;
    uint32_t timeout_ms = 30000;
};

struct DeviceConfig {
    uint8_t unit_id = 1;
    std::string name = "PLC-Simulator-01";
};

struct RegistersConfig {
    size_t coil_count = 1000;
    size_t discrete_count = 500;
    size_t holding_count = 2000;
    size_t input_count = 1000;
};

struct LoggingConfig {
    std::string level = "info";
    std::string file = "plc_server.log";
    bool console = true;
};

/// CBCT 旋转轴仿真参数（关闭时退化为纯寄存器模拟器）
struct SimulationConfig {
    bool enabled = true;
    uint32_t tick_ms = 5;              ///< 运动积分/状态刷新周期
    double start_angle_deg = 0.0;      ///< 参数块未携带起始角时的兜底
    uint32_t frames_per_rotation = 720;///< 参数块 expectedFrames=0 时的兜底
    double trigger_step_deg = 0.0;     ///< >0 时覆盖 frames_per_rotation 推导的步长
    double default_speed_deg_s = 18.0; ///< 参数块 speed=0 时的兜底
    uint32_t homing_ms = 300;          ///< 归位耗时（当前实现为瞬时，保留字段）
};

struct AppConfig {
    ServerConfig server;
    DeviceConfig device;
    RegistersConfig registers;
    LoggingConfig logging;
    SimulationConfig simulation;
};

class ConfigLoader {
public:
    static AppConfig load(const std::string& config_path);
    static AppConfig load_defaults();
    static std::string generate_default_config();

private:
    static std::string trim(const std::string& s);
    static std::string to_lower(const std::string& s);
};

}  // namespace config

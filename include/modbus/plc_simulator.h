#pragma once

// CBCT 旋转轴仿真：在通用 Modbus 寄存器层之上模拟一台 PLC。
//
// 契约（与 cbct_client/core/device/plc/plc_blocks.h 保持一致）：
//   holding 0..3   命令块：hostState / commandBits / heartbeatOut(u32)
//   holding 4..14  参数块：target / speed / kv / ma / exposure /
//                  startAngle / expectedFrames / crc16
//   input   0..34  状态块：state / fault / heartbeatIn / angle / velocity /
//                  triggerCount / traceHead / traceTotal / 8 项角度环
//
// 线程模型：所有回调都跑在 ModbusServer 的单个 io_context 线程里，
// 与 Session 串行，因此访问 RegisterManager 不需要加锁。

#include <boost/asio.hpp>

#include <chrono>
#include <cstdint>
#include <memory>

#include "config/config.h"
#include "modbus/registers.h"

namespace modbus {

class PlcSimulator {
public:
    PlcSimulator(boost::asio::io_context& io_context,
                 std::shared_ptr<RegisterManager> registers,
                 const config::SimulationConfig& config);
    ~PlcSimulator();

    void start();
    void stop();

    bool is_running() const { return running_; }

private:
    // 与客户端契约一致的位定义
    enum CommandBit : uint16_t {
        CmdStart = 1u << 0,
        CmdStop = 1u << 1,
        CmdReset = 1u << 2,
        CmdHome = 1u << 3,
        CmdExposureEnable = 1u << 4,
        CmdQuickStop = 1u << 5,
        CmdAbort = 1u << 6,
    };
    enum StatusBit : uint16_t {
        PlcRunning = 1u << 0,
        PlcInPosition = 1u << 1,
        PlcHomingDone = 1u << 2,
        PlcServoEnabled = 1u << 3,
        PlcInterlockOk = 1u << 4,
        PlcEstopPressed = 1u << 5,
        PlcFault = 1u << 6,
    };

    static constexpr int kTraceDepth = 8;

    struct TraceItem {
        uint16_t idx = 0;
        int32_t angleMilliDeg = 0;
    };

    void schedule();
    void on_tick(const boost::system::error_code& ec);

    void process_commands();
    void begin_scan();
    void update_motion(double dt_sec);
    void reset_axis_to_start();
    void emit_trigger(double angle_deg);
    void publish_status();

    static double normalize_deg(double deg);
    static void split_i32(int32_t value, uint16_t* hi, uint16_t* lo);
    static int32_t join_i32(uint16_t hi, uint16_t lo);

    boost::asio::steady_timer timer_;
    std::shared_ptr<RegisterManager> registers_;
    config::SimulationConfig config_;

    bool running_ = false;
    std::chrono::steady_clock::time_point last_tick_;

    // ---- 轴状态 ----
    double start_angle_deg_ = 0.0;
    double angle_deg_ = 0.0;
    double target_angle_deg_ = 360.0;
    double speed_deg_s_ = 18.0;
    double velocity_deg_s_ = 0.0;
    bool servo_enabled_ = true;
    bool interlock_ok_ = true;
    bool homing_done_ = true;
    bool moving_ = false;
    bool start_latched_ = false;

    // ---- 触发角环 ----
    uint32_t expected_frames_ = 0;
    double trigger_step_deg_ = 0.5;
    double next_trigger_deg_ = 0.0;
    uint32_t scan_triggers_ = 0;
    uint32_t trigger_count_ = 0;
    uint16_t trace_total_ = 0;
    uint16_t trace_head_ = 0;
    TraceItem trace_[kTraceDepth] = {};

    // ---- 心跳 ----
    uint16_t heartbeat_in_ = 0;
    uint16_t last_cmd_heartbeat_ = 0;  ///< 客户端命令块心跳（判命令是否还在更新）
    std::chrono::steady_clock::time_point last_cmd_at_;
};

}  // namespace modbus

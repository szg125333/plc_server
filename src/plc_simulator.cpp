#include "modbus/plc_simulator.h"

#include <algorithm>
#include <cmath>

#include "log/logger.h"

namespace modbus {

namespace {
constexpr uint16_t kCommandCount = 4;   // holding 0..3
constexpr uint16_t kParamCount = 11;    // holding 4..14
constexpr uint16_t kParamStart = 4;
constexpr uint16_t kStatusCount = 35;   // input 0..34
constexpr double kEpsilonDeg = 1e-9;
}  // namespace

PlcSimulator::PlcSimulator(boost::asio::io_context& io_context,
                           std::shared_ptr<RegisterManager> registers,
                           const config::SimulationConfig& config)
    : timer_(io_context),
      registers_(std::move(registers)),
      config_(config) {
    start_angle_deg_ = config_.start_angle_deg;
    angle_deg_ = start_angle_deg_;
    target_angle_deg_ = start_angle_deg_ + 360.0;
    speed_deg_s_ = config_.default_speed_deg_s > 0.0 ? config_.default_speed_deg_s : 18.0;
    expected_frames_ =
        config_.frames_per_rotation > 0 ? config_.frames_per_rotation : 720;
    trigger_step_deg_ = config_.trigger_step_deg > 0.0
                            ? config_.trigger_step_deg
                            : 360.0 / static_cast<double>(expected_frames_);
}

PlcSimulator::~PlcSimulator() {
    stop();
}

void PlcSimulator::start() {
    if (running_) {
        return;
    }
    running_ = true;
    last_tick_ = std::chrono::steady_clock::now();
    last_cmd_at_ = last_tick_;
    // 先发布一帧初始状态，避免客户端在第一个 tick 前读到全 0
    publish_status();
    LOG_INFO("PlcSimulator started (tick=%ums, start=%.3f deg, frames/rot=%u)",
             config_.tick_ms, start_angle_deg_, expected_frames_);
    schedule();
}

void PlcSimulator::stop() {
    if (!running_) {
        return;
    }
    running_ = false;
    boost::system::error_code ec;
    timer_.cancel(ec);
    LOG_INFO("PlcSimulator stopped");
}

void PlcSimulator::schedule() {
    if (!running_) {
        return;
    }
    timer_.expires_after(
        std::chrono::milliseconds(std::max<uint32_t>(1, config_.tick_ms)));
    timer_.async_wait([this](const boost::system::error_code& ec) { on_tick(ec); });
}

void PlcSimulator::on_tick(const boost::system::error_code& ec) {
    if (ec || !running_) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_tick_).count();
    last_tick_ = now;
    if (dt < 0.0) {
        dt = 0.0;
    }
    if (dt > 0.1) {
        dt = 0.1;  // 调试暂停后不要让角度一次跳很远
    }

    process_commands();
    update_motion(dt);
    publish_status();

    schedule();
}

void PlcSimulator::process_commands() {
    const std::vector<uint16_t> cmd =
        registers_->read_holding_registers(0, kCommandCount);
    const std::vector<uint16_t> param =
        registers_->read_holding_registers(kParamStart, kParamCount);
    if (cmd.size() < kCommandCount || param.size() < kParamCount) {
        return;
    }

    const uint16_t host_state = cmd[0];
    const uint16_t bits = cmd[1];
    const uint16_t cmd_heartbeat = cmd[3];  // 客户端 heartbeatOut 实际只用低 16 位

    // 参数块布局：target(0..1) speed(2..3) kv(4) ma(5) exposure(6)
    //             startAngle(7..8) expectedFrames(9) crc(10)
    target_angle_deg_ = static_cast<double>(join_i32(param[0], param[1])) / 1000.0;
    speed_deg_s_ = static_cast<double>(join_i32(param[2], param[3])) / 1000.0;
    start_angle_deg_ = static_cast<double>(join_i32(param[7], param[8])) / 1000.0;
    expected_frames_ = param[9] > 0 ? param[9] : config_.frames_per_rotation;
    if (expected_frames_ == 0) {
        expected_frames_ = 720;
    }
    if (speed_deg_s_ <= 0.001) {
        speed_deg_s_ = config_.default_speed_deg_s > 0.0 ? config_.default_speed_deg_s : 18.0;
    }

    // 命令优先级：Abort > Reset > QuickStop/Stop > Home > Start
    if (bits & CmdAbort) {
        moving_ = false;
        velocity_deg_s_ = 0.0;
        servo_enabled_ = false;
        start_latched_ = false;
    } else if (bits & CmdReset) {
        servo_enabled_ = true;
        interlock_ok_ = true;
        homing_done_ = true;
        moving_ = false;
        velocity_deg_s_ = 0.0;
        start_latched_ = false;
        reset_axis_to_start();
    } else if (bits & (CmdQuickStop | CmdStop)) {
        // 客户端 Stopping 等 velocity == 0，直接停住即可（不做减速曲线）
        moving_ = false;
        velocity_deg_s_ = 0.0;
        start_latched_ = false;
    } else if (bits & CmdHome) {
        moving_ = false;
        velocity_deg_s_ = 0.0;
        reset_axis_to_start();
        homing_done_ = true;
        start_latched_ = false;
    } else {
        const bool start_bit = (bits & CmdStart) != 0;
        if (start_bit && !start_latched_) {
            start_latched_ = true;  // 上升沿：一次扫描只起一次
            begin_scan();
        } else if (!start_bit) {
            start_latched_ = false;
        }
    }

    // 命令块是否还在更新：客户端每拍都写并递增心跳。超过 1s 没变化，
    // 视为上位机断开/卡死，停止运动（避免服务端自己一直转）。
    const auto now = std::chrono::steady_clock::now();
    if (cmd_heartbeat != last_cmd_heartbeat_) {
        last_cmd_heartbeat_ = cmd_heartbeat;
        last_cmd_at_ = now;
    } else if (std::chrono::duration<double>(now - last_cmd_at_).count() > 1.0) {
        moving_ = false;
        velocity_deg_s_ = 0.0;
        start_latched_ = false;
    }

    // 非采集状态下没有 Start 命令就不应继续运动。
    if (host_state != 3 /*Acquiring*/ && !(bits & CmdStart)) {
        moving_ = false;
        velocity_deg_s_ = 0.0;
    }

    // 客户端 Abort 后不会发 CmdReset；命令清零且回到 Idle 时自动恢复伺服。
    if (!(bits & CmdAbort) && host_state == 0 && !moving_) {
        servo_enabled_ = true;
        interlock_ok_ = true;
    }

    // Idle/Preparing/Ready 且未运动：把轴摆回参数起始角，保证下一次扫描
    // 从起点开始（第二次扫描的关键）。
    if (!moving_ && (host_state == 0 || host_state == 1 || host_state == 2)) {
        reset_axis_to_start();
        homing_done_ = true;
    }
}

void PlcSimulator::begin_scan() {
    reset_axis_to_start();

    double span = normalize_deg(target_angle_deg_ - start_angle_deg_);
    if (span < 0.001) {
        span = 360.0;  // 起止同角视为整圈
    }
    // 内部用展开角度（可能超过 360），终点仍相对起始角
    target_angle_deg_ = start_angle_deg_ + span;

    if (expected_frames_ == 0) {
        expected_frames_ = config_.frames_per_rotation;
    }
    trigger_step_deg_ = config_.trigger_step_deg > 0.0
                            ? config_.trigger_step_deg
                            : span / static_cast<double>(expected_frames_);
    if (trigger_step_deg_ <= 0.0) {
        expected_frames_ = 1;
        trigger_step_deg_ = span;
    }

    next_trigger_deg_ = start_angle_deg_;
    scan_triggers_ = 0;

    moving_ = true;
    velocity_deg_s_ = speed_deg_s_;

    // 起扫先记一条起始角触发，保证帧 0 ↔ 0°
    emit_trigger(next_trigger_deg_);
    ++scan_triggers_;
    next_trigger_deg_ += trigger_step_deg_;

    LOG_DEBUG("Scan begin: start=%.3f end=%.3f speed=%.3f step=%.4f frames=%u",
              start_angle_deg_, target_angle_deg_, speed_deg_s_, trigger_step_deg_,
              expected_frames_);
}

void PlcSimulator::update_motion(double dt_sec) {
    if (!moving_) {
        velocity_deg_s_ = 0.0;
        return;
    }

    // 停在目标前 1 milli-degree，避免 360° 被客户端归一化成 0°
    const double stop_angle = target_angle_deg_ - 0.001;
    double next_angle = angle_deg_ + speed_deg_s_ * dt_sec;
    bool reached = false;
    if (next_angle >= stop_angle) {
        next_angle = stop_angle;
        reached = true;
    }

    // 跨过多少个触发边界就补多少条；本扫描最多 expected_frames 条
    while (scan_triggers_ < expected_frames_
           && next_trigger_deg_ <= next_angle + kEpsilonDeg) {
        emit_trigger(next_trigger_deg_);
        ++scan_triggers_;
        next_trigger_deg_ += trigger_step_deg_;
    }

    angle_deg_ = next_angle;
    velocity_deg_s_ = speed_deg_s_;
    if (reached) {
        moving_ = false;
        velocity_deg_s_ = 0.0;
        LOG_DEBUG("Scan reached end: angle=%.3f triggers=%u", angle_deg_, scan_triggers_);
    }
}

void PlcSimulator::reset_axis_to_start() {
    angle_deg_ = start_angle_deg_;
}

void PlcSimulator::emit_trigger(double angle_deg) {
    TraceItem& item = trace_[trace_head_];
    item.idx = trace_total_;
    item.angleMilliDeg =
        static_cast<int32_t>(std::llround(normalize_deg(angle_deg) * 1000.0));
    trace_head_ = static_cast<uint16_t>((trace_head_ + 1) % kTraceDepth);
    ++trace_total_;  // u16 回绕
    ++trigger_count_;
}

void PlcSimulator::publish_status() {
    std::vector<uint16_t> regs(kStatusCount, 0);

    uint16_t state = 0;
    state |= moving_ ? PlcRunning : PlcInPosition;
    state |= PlcHomingDone;
    if (servo_enabled_) {
        state |= PlcServoEnabled;
    }
    if (interlock_ok_) {
        state |= PlcInterlockOk;
    }

    regs[0] = state;
    regs[1] = 0;  // faultCode
    regs[2] = heartbeat_in_++;

    split_i32(static_cast<int32_t>(std::llround(angle_deg_ * 1000.0)), &regs[3], &regs[4]);
    split_i32(static_cast<int32_t>(std::llround(velocity_deg_s_ * 1000.0)), &regs[5],
              &regs[6]);
    split_i32(static_cast<int32_t>(trigger_count_), &regs[7], &regs[8]);

    regs[9] = trace_head_;
    regs[10] = trace_total_;

    int base = 11;
    for (int i = 0; i < kTraceDepth; ++i) {
        regs[base] = trace_[i].idx;
        split_i32(trace_[i].angleMilliDeg, &regs[base + 1], &regs[base + 2]);
        base += 3;
    }

    // 状态块在 Input 区（FC04 读），不能走 write_multiple_registers（Holding 区）
    registers_->set_input_values(regs);
}

double PlcSimulator::normalize_deg(double deg) {
    double d = std::fmod(deg, 360.0);
    if (d < 0.0) {
        d += 360.0;
    }
    return d;
}

void PlcSimulator::split_i32(int32_t value, uint16_t* hi, uint16_t* lo) {
    const uint32_t u = static_cast<uint32_t>(value);
    if (hi) {
        *hi = static_cast<uint16_t>((u >> 16) & 0xFFFFu);
    }
    if (lo) {
        *lo = static_cast<uint16_t>(u & 0xFFFFu);
    }
}

int32_t PlcSimulator::join_i32(uint16_t hi, uint16_t lo) {
    const uint32_t u = (static_cast<uint32_t>(hi) << 16) | static_cast<uint32_t>(lo);
    return static_cast<int32_t>(u);
}

}  // namespace modbus

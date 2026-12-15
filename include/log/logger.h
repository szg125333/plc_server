#pragma once

#include <string>
#include <fstream>
#include <iostream>
#include <mutex>
#include <cstdarg>

namespace app_log {

enum class LogLevel {
    TRACE,
    DEBUG,
    INFO,
    WARN,
    ERROR,
    CRITICAL
};

class Logger {
public:
    static void init(const std::string& level = "info",
                     const std::string& file = "plc_server.log",
                     bool console = true);

    static void log(LogLevel level, const char* fmt, ...);

    static LogLevel get_level() { return current_level_; }

private:
    static LogLevel parse_level(const std::string& level);
    static const char* level_to_string(LogLevel level);
    static std::string format_message(LogLevel level, const char* fmt, va_list args);

    static LogLevel current_level_;
    static std::ofstream log_file_;
    static bool console_output_;
    static std::mutex mutex_;
};

// Convenience macros
#define LOG_TRACE(...) app_log::Logger::log(app_log::LogLevel::TRACE, __VA_ARGS__)
#define LOG_DEBUG(...) app_log::Logger::log(app_log::LogLevel::DEBUG, __VA_ARGS__)
#define LOG_INFO(...) app_log::Logger::log(app_log::LogLevel::INFO, __VA_ARGS__)
#define LOG_WARN(...) app_log::Logger::log(app_log::LogLevel::WARN, __VA_ARGS__)
#define LOG_ERROR(...) app_log::Logger::log(app_log::LogLevel::ERROR, __VA_ARGS__)
#define LOG_CRITICAL(...) app_log::Logger::log(app_log::LogLevel::CRITICAL, __VA_ARGS__)

}  // namespace app_log

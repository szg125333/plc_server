#include "log/logger.h"
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace app_log {

LogLevel Logger::current_level_ = LogLevel::INFO;
std::ofstream Logger::log_file_;
bool Logger::console_output_ = true;
std::mutex Logger::mutex_;

void Logger::init(const std::string& level,
                  const std::string& file,
                  bool console) {
    current_level_ = parse_level(level);
    console_output_ = console;

    if (!file.empty()) {
        log_file_.open(file, std::ios::app);
    }
}

void Logger::log(LogLevel level, const char* fmt, ...) {
    if (level < current_level_) {
        return;
    }

    va_list args;
    va_start(args, fmt);
    std::string message = format_message(level, fmt, args);
    va_end(args);

    std::lock_guard<std::mutex> lock(mutex_);

    if (console_output_) {
        std::cout << message << std::endl;
    }

    if (log_file_.is_open()) {
        log_file_ << message << std::endl;
        log_file_.flush();
    }
}

LogLevel Logger::parse_level(const std::string& level) {
    if (level == "trace") return LogLevel::TRACE;
    if (level == "debug") return LogLevel::DEBUG;
    if (level == "info") return LogLevel::INFO;
    if (level == "warn") return LogLevel::WARN;
    if (level == "error") return LogLevel::ERROR;
    if (level == "critical") return LogLevel::CRITICAL;
    return LogLevel::INFO;
}

const char* Logger::level_to_string(LogLevel level) {
    switch (level) {
        case LogLevel::TRACE:    return "TRACE";
        case LogLevel::DEBUG:    return "DEBUG";
        case LogLevel::INFO:     return "INFO ";
        case LogLevel::WARN:     return "WARN ";
        case LogLevel::ERROR:    return "ERROR";
        case LogLevel::CRITICAL: return "CRIT ";
        default:                 return "?????";
    }
}

std::string Logger::format_message(LogLevel level, const char* fmt, va_list args) {
    // Get timestamp
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;

    std::tm tm_buf;
    localtime_r(&time, &tm_buf);

    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
        << '.' << std::setfill('0') << std::setw(3) << ms.count()
        << " [" << level_to_string(level) << "] ";

    // Format the message
    char buf[1024];
    vsnprintf(buf, sizeof(buf), fmt, args);
    oss << buf;

    return oss.str();
}

}  // namespace app_log

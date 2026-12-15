#include "config/config.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <algorithm>

namespace config {

std::string ConfigLoader::trim(const std::string& s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

std::string ConfigLoader::to_lower(const std::string& s) {
    std::string result = s;
    std::transform(result.begin(), result.end(), result.begin(), ::tolower);
    return result;
}

AppConfig ConfigLoader::load(const std::string& config_path) {
    std::ifstream file(config_path);
    if (!file.is_open()) {
        std::cerr << "Failed to open config file: " << config_path << std::endl;
        return load_defaults();
    }

    AppConfig config;
    std::string line;
    std::string current_section;

    while (std::getline(file, line)) {
        line = trim(line);

        // Skip empty lines and comments
        if (line.empty() || line[0] == '#' || line[0] == ';') {
            continue;
        }

        // Section header
        if (line[0] == '[' && line.back() == ']') {
            current_section = to_lower(trim(line.substr(1, line.size() - 2)));
            continue;
        }

        // Key-value pair
        size_t eq_pos = line.find('=');
        if (eq_pos == std::string::npos) {
            continue;
        }

        std::string key = to_lower(trim(line.substr(0, eq_pos)));
        std::string value = trim(line.substr(eq_pos + 1));

        // Parse based on section and key
        if (current_section == "server") {
            if (key == "host") config.server.host = value;
            else if (key == "port") config.server.port = static_cast<uint16_t>(std::stoul(value));
            else if (key == "max_connections") config.server.max_connections = std::stoul(value);
            else if (key == "timeout_ms") config.server.timeout_ms = std::stoul(value);
        } else if (current_section == "device") {
            if (key == "unit_id") config.device.unit_id = static_cast<uint8_t>(std::stoul(value));
            else if (key == "name") config.device.name = value;
        } else if (current_section == "registers") {
            if (key == "coils") config.registers.coil_count = std::stoul(value);
            else if (key == "discrete_inputs") config.registers.discrete_count = std::stoul(value);
            else if (key == "holding_registers") config.registers.holding_count = std::stoul(value);
            else if (key == "input_registers") config.registers.input_count = std::stoul(value);
        } else if (current_section == "logging") {
            if (key == "level") config.logging.level = value;
            else if (key == "file") config.logging.file = value;
            else if (key == "console") config.logging.console = (to_lower(value) == "true" || value == "1");
        } else if (current_section == "simulation") {
            if (key == "enabled") config.simulation.enabled = (to_lower(value) == "true" || value == "1");
            else if (key == "tick_ms") config.simulation.tick_ms = std::stoul(value);
            else if (key == "start_angle_deg") config.simulation.start_angle_deg = std::stod(value);
            else if (key == "frames_per_rotation") config.simulation.frames_per_rotation = std::stoul(value);
            else if (key == "trigger_step_deg") config.simulation.trigger_step_deg = std::stod(value);
            else if (key == "default_speed_deg_s") config.simulation.default_speed_deg_s = std::stod(value);
            else if (key == "homing_ms") config.simulation.homing_ms = std::stoul(value);
        }
    }

    return config;
}

AppConfig ConfigLoader::load_defaults() {
    AppConfig config;
    return config;
}

std::string ConfigLoader::generate_default_config() {
    return R"(# PLC Modbus TCP Simulator Configuration

[server]
host = 0.0.0.0
port = 1502
max_connections = 16
timeout_ms = 30000

[device]
unit_id = 1
name = PLC-Simulator-01

[registers]
coils = 1000
discrete_inputs = 500
holding_registers = 2000
input_registers = 1000

[simulation]
enabled = true
tick_ms = 5
start_angle_deg = 0
frames_per_rotation = 720
trigger_step_deg = 0
default_speed_deg_s = 18
homing_ms = 300

[logging]
level = info
file = plc_server.log
console = true
)";
}

}  // namespace config

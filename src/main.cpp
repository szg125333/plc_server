#include <iostream>
#include <string>
#include <csignal>
#include <fstream>
#include <boost/asio.hpp>
#include "config/config.h"
#include "log/logger.h"
#include "modbus/server.h"

void print_usage(const char* program_name) {
    std::cout << "PLC Modbus TCP Simulator v1.0.0" << std::endl;
    std::cout << "Usage: " << program_name << " [options]" << std::endl;
    std::cout << "Options:" << std::endl;
    std::cout << "  -c, --config <file>    Configuration file (default: config/plc_server.conf)" << std::endl;
    std::cout << "  -p, --port <port>      Server port (overrides config)" << std::endl;
    std::cout << "  -d, --debug            Enable debug logging" << std::endl;
    std::cout << "  --init                 Generate default config file" << std::endl;
    std::cout << "  -v, --version          Show version" << std::endl;
    std::cout << "  -h, --help             Show this help" << std::endl;
}

int main(int argc, char* argv[]) {
    std::string config_file;
    bool config_explicit = false;
    bool debug_mode = false;
    uint16_t port_override = 0;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-c" || arg == "--config") && i + 1 < argc) {
            config_file = argv[++i];
            config_explicit = true;
        } else if ((arg == "-p" || arg == "--port") && i + 1 < argc) {
            port_override = static_cast<uint16_t>(std::stoi(argv[++i]));
        } else if (arg == "-d" || arg == "--debug") {
            debug_mode = true;
        } else if (arg == "--init") {
            std::cout << config::ConfigLoader::generate_default_config() << std::endl;
            return 0;
        } else if (arg == "-v" || arg == "--version") {
            std::cout << "PLC Modbus TCP Simulator v1.0.0" << std::endl;
            return 0;
        } else if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << std::endl;
            print_usage(argv[0]);
            return 1;
        }
    }

    // Load configuration：显式 -c 优先；否则依次找 config/ 与 ../config/，
    // 保证从项目根目录或 build/ 目录启动都能读到同一份配置。
    if (!config_explicit) {
        const char* candidates[] = {"config/plc_server.conf", "../config/plc_server.conf"};
        for (const char* candidate : candidates) {
            std::ifstream probe(candidate);
            if (probe.good()) {
                config_file = candidate;
                break;
            }
        }
    }

    config::AppConfig config;
    if (!config_file.empty() && std::ifstream(config_file).good()) {
        config = config::ConfigLoader::load(config_file);
    } else {
        if (config_explicit) {
            std::cerr << "Config file not found: " << config_file
                      << ", using built-in defaults" << std::endl;
        }
        config = config::ConfigLoader::load_defaults();
    }

    if (port_override > 0) {
        config.server.port = port_override;
    }
    if (debug_mode) {
        config.logging.level = "debug";
    }

    app_log::Logger::init(config.logging.level, config.logging.file, config.logging.console);

    try {
        boost::asio::io_context io_context;
        auto server = std::make_unique<modbus::ModbusServer>(io_context, config);

        // 在 io_context 线程里处理信号，避免在信号上下文中调用非异步安全代码
        boost::asio::signal_set signals(io_context, SIGINT, SIGTERM);
        signals.async_wait([&io_context, &server](const boost::system::error_code& ec,
                                                  int signal_number) {
            if (ec) {
                return;
            }
            LOG_INFO("Received signal %d, shutting down...", signal_number);
            if (server) {
                server->stop();
            }
            io_context.stop();
        });

        server->start();
        LOG_INFO("Server is running. Press Ctrl+C to stop.");

        io_context.run();
    } catch (const std::exception& e) {
        LOG_CRITICAL("Fatal error: %s", e.what());
        return 1;
    }

    return 0;
}

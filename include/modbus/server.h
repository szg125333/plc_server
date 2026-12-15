#pragma once

#include <memory>
#include <set>
#include <boost/asio.hpp>
#include "modbus/session.h"
#include "modbus/plc_simulator.h"
#include "modbus/registers.h"
#include "config/config.h"

namespace modbus {

class ModbusServer {
public:
    ModbusServer(boost::asio::io_context& io_context, const config::AppConfig& config);
    ~ModbusServer();

    void start();
    void stop();

    bool is_running() const { return running_; }
    size_t active_connections() const { return sessions_.size(); }

    std::shared_ptr<RegisterManager> registers() { return registers_; }

private:
    void do_accept();

    boost::asio::io_context& io_context_;
    boost::asio::ip::tcp::acceptor acceptor_;
    std::shared_ptr<RegisterManager> registers_;
    std::shared_ptr<PlcSimulator> simulator_;
    std::set<std::shared_ptr<Session>> sessions_;

    config::AppConfig config_;
    bool running_ = false;
};

}  // namespace modbus

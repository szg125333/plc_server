#include "modbus/server.h"
#include "log/logger.h"

namespace modbus {

ModbusServer::ModbusServer(boost::asio::io_context& io_context, const config::AppConfig& config)
    : io_context_(io_context),
      acceptor_(io_context_, boost::asio::ip::tcp::endpoint(
          boost::asio::ip::address::from_string(config.server.host),
          config.server.port)),
      config_(config) {
    registers_ = std::make_shared<RegisterManager>();
    registers_->init(
        config.registers.coil_count,
        config.registers.discrete_count,
        config.registers.holding_count,
        config.registers.input_count
    );

    if (config_.simulation.enabled) {
        simulator_ = std::make_shared<PlcSimulator>(io_context_, registers_,
                                                    config_.simulation);
    }

    acceptor_.set_option(boost::asio::ip::tcp::acceptor::reuse_address(true));
}

ModbusServer::~ModbusServer() {
    stop();
}

void ModbusServer::start() {
    running_ = true;
    LOG_INFO("Starting Modbus TCP server on %s:%d", config_.server.host.c_str(), config_.server.port);
    LOG_INFO("Device: %s (Unit ID: %d)", config_.device.name.c_str(), config_.device.unit_id);
    LOG_INFO("Registers: Coils=%zu, Discrete=%zu, Holding=%zu, Input=%zu",
             registers_->coil_count(), registers_->discrete_count(),
             registers_->holding_count(), registers_->input_count());
    if (simulator_) {
        simulator_->start();
    }
    do_accept();
}

void ModbusServer::stop() {
    if (running_) {
        running_ = false;
        boost::system::error_code ec;
        acceptor_.close(ec);

        if (simulator_) {
            simulator_->stop();
        }

        for (auto& session : sessions_) {
            session->stop();
        }
        sessions_.clear();

        LOG_INFO("Server stopped");
    }
}

void ModbusServer::do_accept() {
    if (!running_) return;

    acceptor_.async_accept(
        [this](const boost::system::error_code& ec, boost::asio::ip::tcp::socket socket) {
            if (ec) {
                if (running_) {
                    LOG_ERROR("Accept error: %s", ec.message().c_str());
                }
                return;
            }

            // 清理已断开的旧 session，避免反复重连后占满 max_connections
            for (auto it = sessions_.begin(); it != sessions_.end();) {
                if (!(*it)->is_active()) {
                    it = sessions_.erase(it);
                } else {
                    ++it;
                }
            }

            if (sessions_.size() >= config_.server.max_connections) {
                LOG_WARN("Connection limit reached, rejecting connection");
                boost::system::error_code close_ec;
                socket.close(close_ec);
            } else {
                auto session = std::make_shared<Session>(
                    std::move(socket), registers_, config_.server.timeout_ms);
                sessions_.insert(session);
                session->start();
            }

            do_accept();
        });
}

}  // namespace modbus

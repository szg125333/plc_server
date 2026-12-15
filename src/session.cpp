#include "modbus/session.h"
#include "modbus/protocol.h"
#include "log/logger.h"
#include <algorithm>

namespace modbus {

Session::Session(boost::asio::ip::tcp::socket socket,
                 std::shared_ptr<RegisterManager> registers,
                 uint32_t timeout_ms)
    : socket_(std::move(socket)),
      timer_(socket_.get_executor()),
      registers_(registers),
      timeout_ms_(timeout_ms) {
}

void Session::start() {
    active_ = true;
    LOG_INFO("New client connected: %s", socket_.remote_endpoint().address().to_string().c_str());
    do_read();
}

void Session::stop() {
    if (active_) {
        active_ = false;
        boost::system::error_code ec;
        socket_.shutdown(boost::asio::ip::tcp::socket::shutdown_both, ec);
        socket_.close(ec);
        timer_.cancel();
        tx_queue_.clear();
        writing_ = false;
        rx_buffer_.clear();
        LOG_INFO("Client disconnected");
    }
}

void Session::do_read() {
    if (!active_) return;

    // Set timeout
    timer_.expires_after(std::chrono::milliseconds(timeout_ms_));
    timer_.async_wait([this, self = shared_from_this()](const boost::system::error_code& ec) {
        handle_timeout(ec);
    });

    socket_.async_read_some(
        boost::asio::buffer(read_chunk_),
        [this, self = shared_from_this()](const boost::system::error_code& ec, size_t bytes_transferred) {
            timer_.cancel();

            if (ec) {
                if (ec != boost::asio::error::eof) {
                    LOG_WARN("Read error: %s", ec.message().c_str());
                }
                stop();
                return;
            }

            rx_buffer_.insert(rx_buffer_.end(), read_chunk_.begin(),
                              read_chunk_.begin() + bytes_transferred);
            process_frames();
            if (active_) {
                do_read();
            }
        });
}

void Session::process_frames() {
    while (active_) {
        // MBAP 头 6 字节（事务 2 + 协议 2 + 长度 2），长度含 unit id
        if (rx_buffer_.size() < 6) {
            return;
        }
        const uint16_t length =
            (static_cast<uint16_t>(rx_buffer_[4]) << 8) | rx_buffer_[5];
        // Modbus TCP：unit id + PDU 最大 254 字节
        if (length < 2 || length > 254) {
            LOG_WARN("Invalid MBAP length: %u", length);
            stop();
            return;
        }
        const size_t total = 6 + static_cast<size_t>(length);
        if (rx_buffer_.size() < total) {
            return;  // 半帧：等下一次 read
        }

        // 拷贝出精确一帧再处理，随后从累积缓冲移除
        std::vector<uint8_t> frame(rx_buffer_.begin(), rx_buffer_.begin() + total);
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + total);
        process_request(frame.data(), frame.size());
    }
}

void Session::process_request(const uint8_t* data, size_t length) {
    Request request;
    if (!parse_request(data, length, request)) {
        LOG_WARN("Invalid request received");
        return;
    }

    LOG_DEBUG("Request: FC=0x%02X, Start=%d, Qty=%d",
              static_cast<uint8_t>(request.function_code),
              request.start_address,
              request.quantity);

    Response response;

    switch (request.function_code) {
        case FunctionCode::READ_COILS: {
            if (!registers_->is_coil_address_valid(request.start_address) ||
                !registers_->is_coil_address_valid(request.start_address + request.quantity - 1)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                auto values = registers_->read_coils(request.start_address, request.quantity);
                response = create_read_bits_response(request, values);
            }
            break;
        }
        case FunctionCode::READ_DISCRETE_INPUTS: {
            if (!registers_->is_discrete_address_valid(request.start_address) ||
                !registers_->is_discrete_address_valid(request.start_address + request.quantity - 1)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                auto values = registers_->read_discrete_inputs(request.start_address, request.quantity);
                response = create_read_bits_response(request, values);
            }
            break;
        }
        case FunctionCode::READ_HOLDING_REGISTERS: {
            if (!registers_->is_holding_address_valid(request.start_address) ||
                !registers_->is_holding_address_valid(request.start_address + request.quantity - 1)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                auto values = registers_->read_holding_registers(request.start_address, request.quantity);
                response = create_read_registers_response(request, values);
            }
            break;
        }
        case FunctionCode::READ_INPUT_REGISTERS: {
            if (!registers_->is_input_address_valid(request.start_address) ||
                !registers_->is_input_address_valid(request.start_address + request.quantity - 1)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                auto values = registers_->read_input_registers(request.start_address, request.quantity);
                response = create_read_registers_response(request, values);
            }
            break;
        }
        case FunctionCode::WRITE_SINGLE_COIL: {
            bool value = (request.data[0] == 0xFF || request.data[0] == 0x01);
            if (!registers_->write_coil(request.start_address, value)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                response = create_write_response(request);
            }
            break;
        }
        case FunctionCode::WRITE_SINGLE_REGISTER: {
            uint16_t value = (request.data[0] << 8) | request.data[1];
            if (!registers_->write_register(request.start_address, value)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                response = create_write_response(request);
            }
            break;
        }
        case FunctionCode::WRITE_MULTIPLE_COILS: {
            std::vector<bool> values;
            for (size_t i = 0; i < request.quantity; ++i) {
                size_t byte_index = i / 8;
                size_t bit_index = i % 8;
                bool value = (request.data[byte_index] >> bit_index) & 0x01;
                values.push_back(value);
            }
            if (!registers_->write_multiple_coils(request.start_address, values)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                response = create_write_response(request);
            }
            break;
        }
        case FunctionCode::WRITE_MULTIPLE_REGISTERS: {
            std::vector<uint16_t> values;
            for (size_t i = 0; i < request.quantity; ++i) {
                uint16_t value = (request.data[i * 2] << 8) | request.data[i * 2 + 1];
                values.push_back(value);
            }
            if (!registers_->write_multiple_registers(request.start_address, values)) {
                response = create_exception_response(request, ExceptionCode::ILLEGAL_DATA_ADDRESS);
            } else {
                response = create_write_response(request);
            }
            break;
        }
        default:
            response = create_exception_response(request, ExceptionCode::ILLEGAL_FUNCTION);
            break;
    }

    send_response(response);
}

void Session::send_response(const Response& response) {
    if (!active_) return;

    tx_queue_.push_back(serialize_response(response));
    // 同一 socket 上并发 async_write 会交错，必须串行发送
    if (!writing_) {
        do_write_next();
    }
}

void Session::do_write_next() {
    if (!active_ || writing_ || tx_queue_.empty()) {
        return;
    }
    writing_ = true;

    auto buffer = std::make_shared<std::vector<uint8_t>>(std::move(tx_queue_.front()));
    tx_queue_.pop_front();

    boost::asio::async_write(
        socket_,
        boost::asio::buffer(*buffer),
        [this, self = shared_from_this(), buffer](const boost::system::error_code& ec,
                                                  size_t /*bytes_transferred*/) {
            writing_ = false;
            if (ec) {
                LOG_WARN("Write error: %s", ec.message().c_str());
                stop();
                return;
            }
            do_write_next();
        });
}

void Session::handle_timeout(const boost::system::error_code& ec) {
    if (ec == boost::asio::error::operation_aborted) {
        return;  // Timer was cancelled, not a timeout
    }

    LOG_WARN("Session timeout");
    stop();
}

}  // namespace modbus

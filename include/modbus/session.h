#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>
#include <boost/asio.hpp>
#include "modbus/protocol.h"
#include "modbus/registers.h"

namespace modbus {

class Session : public std::enable_shared_from_this<Session> {
public:
    Session(boost::asio::ip::tcp::socket socket,
            std::shared_ptr<RegisterManager> registers,
            uint32_t timeout_ms);

    void start();
    void stop();

    bool is_active() const { return active_; }

private:
    void do_read();
    void process_frames();
    void process_request(const uint8_t* data, size_t length);
    void send_response(const Response& response);
    void do_write_next();
    void handle_timeout(const boost::system::error_code& ec);

    boost::asio::ip::tcp::socket socket_;
    boost::asio::steady_timer timer_;
    std::shared_ptr<RegisterManager> registers_;
    uint32_t timeout_ms_;
    bool active_ = false;

    // 接收：TCP 是字节流，必须自己按 MBAP length 分帧并跨 read 保留半帧
    std::array<uint8_t, 4096> read_chunk_;
    std::vector<uint8_t> rx_buffer_;

    // 发送：同一 socket 只允许一个 async_write 在飞，响应排队串行化
    std::deque<std::vector<uint8_t>> tx_queue_;
    bool writing_ = false;
};

}  // namespace modbus

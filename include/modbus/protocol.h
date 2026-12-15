#pragma once

#include <cstdint>
#include <vector>
#include <array>

namespace modbus {

// Modbus TCP default port
constexpr uint16_t MODBUS_TCP_PORT = 502;

// Function codes
enum class FunctionCode : uint8_t {
    READ_COILS = 0x01,
    READ_DISCRETE_INPUTS = 0x02,
    READ_HOLDING_REGISTERS = 0x03,
    READ_INPUT_REGISTERS = 0x04,
    WRITE_SINGLE_COIL = 0x05,
    WRITE_SINGLE_REGISTER = 0x06,
    WRITE_MULTIPLE_COILS = 0x0F,
    WRITE_MULTIPLE_REGISTERS = 0x10,
};

// Exception codes
enum class ExceptionCode : uint8_t {
    ILLEGAL_FUNCTION = 0x01,
    ILLEGAL_DATA_ADDRESS = 0x02,
    ILLEGAL_DATA_VALUE = 0x03,
    SLAVE_DEVICE_FAILURE = 0x04,
    ACKNOWLEDGE = 0x05,
    SLAVE_DEVICE_BUSY = 0x06,
    MEMORY_PARITY_ERROR = 0x08,
    GATEWAY_PATH_UNAVAILABLE = 0x0A,
    GATEWAY_TARGET_FAILED = 0x0B,
};

// Modbus TCP header
struct MbapHeader {
    uint16_t transaction_id;
    uint16_t protocol_id;  // Always 0 for Modbus
    uint16_t length;
    uint8_t unit_id;
};

// Parsed Modbus request
struct Request {
    MbapHeader header;
    FunctionCode function_code;
    uint16_t start_address;
    uint16_t quantity;
    std::vector<uint8_t> data;
};

// Modbus response
struct Response {
    MbapHeader header;
    FunctionCode function_code;
    std::vector<uint8_t> data;
};

// Create exception response
Response create_exception_response(const Request& req, ExceptionCode code);

// Parse raw bytes into Request
bool parse_request(const uint8_t* buffer, size_t length, Request& request);

// Serialize Response to bytes
std::vector<uint8_t> serialize_response(const Response& response);

// Create read response for coils/discrete inputs
Response create_read_bits_response(const Request& req, const std::vector<bool>& values);

// Create read response for registers
Response create_read_registers_response(const Request& req, const std::vector<uint16_t>& values);

// Create write response
Response create_write_response(const Request& req);

}  // namespace modbus

#include "modbus/protocol.h"
#include <cstring>

namespace modbus {

Response create_exception_response(const Request& req, ExceptionCode code) {
    Response response;
    response.header.transaction_id = req.header.transaction_id;
    response.header.protocol_id = 0;
    response.header.unit_id = req.header.unit_id;
    response.function_code = static_cast<FunctionCode>(
        static_cast<uint8_t>(req.function_code) | 0x80);
    response.data.push_back(static_cast<uint8_t>(code));
    response.header.length = 3;  // unit_id + function_code + exception_code
    return response;
}

bool parse_request(const uint8_t* buffer, size_t length, Request& request) {
    if (length < 12) {  // Minimum MBAP header (7) + function code + at least 1 param
        return false;
    }

    // Parse MBAP header
    request.header.transaction_id = (buffer[0] << 8) | buffer[1];
    request.header.protocol_id = (buffer[2] << 8) | buffer[3];
    request.header.length = (buffer[4] << 8) | buffer[5];
    request.header.unit_id = buffer[6];

    // Verify protocol ID (must be 0 for Modbus)
    if (request.header.protocol_id != 0) {
        return false;
    }

    // Verify length
    if (request.header.length < 2 || request.header.length > length - 6) {
        return false;
    }

    // Parse function code
    request.function_code = static_cast<FunctionCode>(buffer[7]);

    // Parse based on function code
    switch (request.function_code) {
        case FunctionCode::READ_COILS:
        case FunctionCode::READ_DISCRETE_INPUTS:
        case FunctionCode::READ_HOLDING_REGISTERS:
        case FunctionCode::READ_INPUT_REGISTERS: {
            if (request.header.length != 6) {
                return false;
            }
            request.start_address = (buffer[8] << 8) | buffer[9];
            request.quantity = (buffer[10] << 8) | buffer[11];
            break;
        }
        case FunctionCode::WRITE_SINGLE_COIL:
        case FunctionCode::WRITE_SINGLE_REGISTER: {
            if (request.header.length != 6) {
                return false;
            }
            request.start_address = (buffer[8] << 8) | buffer[9];
            request.data.assign(buffer + 10, buffer + 12);
            break;
        }
        case FunctionCode::WRITE_MULTIPLE_COILS:
        case FunctionCode::WRITE_MULTIPLE_REGISTERS: {
            if (request.header.length < 7) {
                return false;
            }
            request.start_address = (buffer[8] << 8) | buffer[9];
            request.quantity = (buffer[10] << 8) | buffer[11];
            uint8_t byte_count = buffer[12];
            if (request.header.length != 7 + byte_count) {
                return false;
            }
            request.data.assign(buffer + 13, buffer + 13 + byte_count);
            break;
        }
        default:
            return false;
    }

    return true;
}

std::vector<uint8_t> serialize_response(const Response& response) {
    std::vector<uint8_t> buffer;

    // MBAP header
    buffer.push_back((response.header.transaction_id >> 8) & 0xFF);
    buffer.push_back(response.header.transaction_id & 0xFF);
    buffer.push_back((response.header.protocol_id >> 8) & 0xFF);
    buffer.push_back(response.header.protocol_id & 0xFF);
    buffer.push_back((response.header.length >> 8) & 0xFF);
    buffer.push_back(response.header.length & 0xFF);
    buffer.push_back(response.header.unit_id);

    // Function code
    buffer.push_back(static_cast<uint8_t>(response.function_code));

    // Data
    buffer.insert(buffer.end(), response.data.begin(), response.data.end());

    return buffer;
}

Response create_read_bits_response(const Request& req, const std::vector<bool>& values) {
    Response response;
    response.header.transaction_id = req.header.transaction_id;
    response.header.protocol_id = 0;
    response.header.unit_id = req.header.unit_id;
    response.function_code = req.function_code;

    // Convert bits to bytes
    uint8_t byte_count = (values.size() + 7) / 8;
    response.data.push_back(byte_count);

    for (uint8_t i = 0; i < byte_count; ++i) {
        uint8_t byte = 0;
        for (int bit = 0; bit < 8; ++bit) {
            size_t index = i * 8 + bit;
            if (index < values.size() && values[index]) {
                byte |= (1 << bit);
            }
        }
        response.data.push_back(byte);
    }

    response.header.length = 3 + byte_count;  // unit_id + function_code + byte_count + data
    return response;
}

Response create_read_registers_response(const Request& req, const std::vector<uint16_t>& values) {
    Response response;
    response.header.transaction_id = req.header.transaction_id;
    response.header.protocol_id = 0;
    response.header.unit_id = req.header.unit_id;
    response.function_code = req.function_code;

    uint8_t byte_count = values.size() * 2;
    response.data.push_back(byte_count);

    for (uint16_t value : values) {
        response.data.push_back((value >> 8) & 0xFF);
        response.data.push_back(value & 0xFF);
    }

    response.header.length = 3 + byte_count;  // unit_id + function_code + byte_count + data
    return response;
}

Response create_write_response(const Request& req) {
    Response response;
    response.header.transaction_id = req.header.transaction_id;
    response.header.protocol_id = 0;
    response.header.unit_id = req.header.unit_id;
    response.function_code = req.function_code;

    // Echo back address and value
    response.data.push_back((req.start_address >> 8) & 0xFF);
    response.data.push_back(req.start_address & 0xFF);

    if (req.function_code == FunctionCode::WRITE_SINGLE_COIL ||
        req.function_code == FunctionCode::WRITE_SINGLE_REGISTER) {
        response.data.insert(response.data.end(), req.data.begin(), req.data.end());
    } else {
        // For multiple write, echo back address and quantity
        response.data.push_back((req.quantity >> 8) & 0xFF);
        response.data.push_back(req.quantity & 0xFF);
    }

    response.header.length = 2 + response.data.size();  // unit_id + function_code + data
    return response;
}

}  // namespace modbus

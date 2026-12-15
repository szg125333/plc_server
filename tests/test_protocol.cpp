#include <gtest/gtest.h>
#include "modbus/protocol.h"

using namespace modbus;

class ProtocolTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(ProtocolTest, ParseReadHoldingRegistersRequest) {
    // MBAP Header (7 bytes) + Function Code (1 byte) + Start Address (2 bytes) + Quantity (2 bytes)
    uint8_t buffer[] = {
        0x00, 0x01,  // Transaction ID
        0x00, 0x00,  // Protocol ID
        0x00, 0x06,  // Length
        0x01,        // Unit ID
        0x03,        // Function Code: Read Holding Registers
        0x00, 0x00,  // Start Address: 0
        0x00, 0x0A   // Quantity: 10
    };

    Request request;
    ASSERT_TRUE(parse_request(buffer, sizeof(buffer), request));
    EXPECT_EQ(request.header.transaction_id, 1);
    EXPECT_EQ(request.header.protocol_id, 0);
    EXPECT_EQ(request.header.length, 6);
    EXPECT_EQ(request.header.unit_id, 1);
    EXPECT_EQ(request.function_code, FunctionCode::READ_HOLDING_REGISTERS);
    EXPECT_EQ(request.start_address, 0);
    EXPECT_EQ(request.quantity, 10);
}

TEST_F(ProtocolTest, ParseWriteSingleRegisterRequest) {
    uint8_t buffer[] = {
        0x00, 0x02,  // Transaction ID
        0x00, 0x00,  // Protocol ID
        0x00, 0x06,  // Length
        0x01,        // Unit ID
        0x06,        // Function Code: Write Single Register
        0x00, 0x05,  // Address: 5
        0x01, 0x00   // Value: 256
    };

    Request request;
    ASSERT_TRUE(parse_request(buffer, sizeof(buffer), request));
    EXPECT_EQ(request.function_code, FunctionCode::WRITE_SINGLE_REGISTER);
    EXPECT_EQ(request.start_address, 5);
    EXPECT_EQ(request.data.size(), 2);
    EXPECT_EQ(request.data[0], 0x01);
    EXPECT_EQ(request.data[1], 0x00);
}

TEST_F(ProtocolTest, ParseMultipleWriteRequest) {
    uint8_t buffer[] = {
        0x00, 0x03,  // Transaction ID
        0x00, 0x00,  // Protocol ID
        0x00, 0x09,  // Length
        0x01,        // Unit ID
        0x10,        // Function Code: Write Multiple Registers
        0x00, 0x00,  // Start Address: 0
        0x00, 0x02,  // Quantity: 2
        0x04,        // Byte Count: 4
        0x00, 0x64,  // Value 1: 100
        0x00, 0xC8   // Value 2: 200
    };

    Request request;
    ASSERT_TRUE(parse_request(buffer, sizeof(buffer), request));
    EXPECT_EQ(request.function_code, FunctionCode::WRITE_MULTIPLE_REGISTERS);
    EXPECT_EQ(request.start_address, 0);
    EXPECT_EQ(request.quantity, 2);
    EXPECT_EQ(request.data.size(), 4);
}

TEST_F(ProtocolTest, RejectTooShortBuffer) {
    uint8_t buffer[] = {0x00, 0x01, 0x00, 0x00, 0x00};
    Request request;
    EXPECT_FALSE(parse_request(buffer, sizeof(buffer), request));
}

TEST_F(ProtocolTest, RejectInvalidProtocolId) {
    uint8_t buffer[] = {
        0x00, 0x01,  // Transaction ID
        0x00, 0x01,  // Protocol ID (invalid, should be 0)
        0x00, 0x06,  // Length
        0x01, 0x03, 0x00, 0x00, 0x00, 0x0A
    };
    Request request;
    EXPECT_FALSE(parse_request(buffer, sizeof(buffer), request));
}

TEST_F(ProtocolTest, CreateExceptionResponse) {
    Request req;
    req.header.transaction_id = 100;
    req.header.unit_id = 1;
    req.function_code = FunctionCode::READ_HOLDING_REGISTERS;

    Response response = create_exception_response(req, ExceptionCode::ILLEGAL_DATA_ADDRESS);

    EXPECT_EQ(response.header.transaction_id, 100);
    EXPECT_EQ(response.header.unit_id, 1);
    EXPECT_EQ(static_cast<uint8_t>(response.function_code), 0x83);  // 0x03 | 0x80
    EXPECT_EQ(response.data.size(), 1);
    EXPECT_EQ(response.data[0], 0x02);  // ILLEGAL_DATA_ADDRESS
}

TEST_F(ProtocolTest, CreateReadBitsResponse) {
    Request req;
    req.header.transaction_id = 1;
    req.header.unit_id = 1;
    req.function_code = FunctionCode::READ_COILS;

    std::vector<bool> values = {true, false, true, true, false, false, true, false, true};
    Response response = create_read_bits_response(req, values);

    EXPECT_EQ(response.header.transaction_id, 1);
    EXPECT_EQ(response.data[0], 2);  // Byte count for 9 bits = 2 bytes
    // First byte: 10110010 = 0xB2
    EXPECT_EQ(response.data[1], 0xB2);
    // Second byte: 00000001 = 0x01
    EXPECT_EQ(response.data[2], 0x01);
}

TEST_F(ProtocolTest, CreateReadRegistersResponse) {
    Request req;
    req.header.transaction_id = 2;
    req.header.unit_id = 1;
    req.function_code = FunctionCode::READ_HOLDING_REGISTERS;

    std::vector<uint16_t> values = {100, 200, 300};
    Response response = create_read_registers_response(req, values);

    EXPECT_EQ(response.header.transaction_id, 2);
    EXPECT_EQ(response.data[0], 6);  // Byte count for 3 registers = 6 bytes
    EXPECT_EQ(response.data[1], 0);   // 100 = 0x0064
    EXPECT_EQ(response.data[2], 100);
    EXPECT_EQ(response.data[3], 0);   // 200 = 0x00C8
    EXPECT_EQ(response.data[4], 200);
    EXPECT_EQ(response.data[5], 1);   // 300 = 0x012C
    EXPECT_EQ(response.data[6], 44);
}

TEST_F(ProtocolTest, SerializeResponse) {
    Response response;
    response.header.transaction_id = 1;
    response.header.protocol_id = 0;
    response.header.length = 3;
    response.header.unit_id = 1;
    response.function_code = FunctionCode::READ_HOLDING_REGISTERS;
    response.data = {0x02, 0x00, 0x64};

    auto bytes = serialize_response(response);

    EXPECT_EQ(bytes.size(), 12);
    EXPECT_EQ(bytes[0], 0x00);  // Transaction ID high byte
    EXPECT_EQ(bytes[1], 0x01);  // Transaction ID low byte
    EXPECT_EQ(bytes[6], 0x01);  // Unit ID
    EXPECT_EQ(bytes[7], 0x03);  // Function Code
    EXPECT_EQ(bytes[8], 0x02);  // Byte count
    EXPECT_EQ(bytes[9], 0x00);  // Register high byte
    EXPECT_EQ(bytes[10], 0x64); // Register low byte
}

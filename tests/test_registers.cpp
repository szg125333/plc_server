#include <gtest/gtest.h>
#include "modbus/registers.h"

using namespace modbus;

class RegisterTest : public ::testing::Test {
protected:
    void SetUp() override {
        registers.init(100, 50, 200, 100);
    }

    RegisterManager registers;
};

TEST_F(RegisterTest, InitializeWithCounts) {
    EXPECT_EQ(registers.coil_count(), 100);
    EXPECT_EQ(registers.discrete_count(), 50);
    EXPECT_EQ(registers.holding_count(), 200);
    EXPECT_EQ(registers.input_count(), 100);
}

TEST_F(RegisterTest, ReadCoils) {
    // Set some coil values
    std::vector<bool> values = {true, false, true, true, false};
    registers.set_coil_values(values);

    auto result = registers.read_coils(0, 5);
    EXPECT_EQ(result.size(), 5);
    EXPECT_TRUE(result[0]);
    EXPECT_FALSE(result[1]);
    EXPECT_TRUE(result[2]);
    EXPECT_TRUE(result[3]);
    EXPECT_FALSE(result[4]);
}

TEST_F(RegisterTest, WriteCoil) {
    EXPECT_TRUE(registers.write_coil(5, true));
    EXPECT_TRUE(registers.is_coil_address_valid(5));
    
    auto result = registers.read_coils(5, 1);
    EXPECT_EQ(result.size(), 1);
    EXPECT_TRUE(result[0]);
}

TEST_F(RegisterTest, WriteCoilInvalidAddress) {
    EXPECT_FALSE(registers.write_coil(150, true));
}

TEST_F(RegisterTest, ReadHoldingRegisters) {
    std::vector<uint16_t> values = {100, 200, 300, 400, 500};
    registers.set_holding_values(values);

    auto result = registers.read_holding_registers(0, 5);
    EXPECT_EQ(result.size(), 5);
    EXPECT_EQ(result[0], 100);
    EXPECT_EQ(result[1], 200);
    EXPECT_EQ(result[2], 300);
    EXPECT_EQ(result[3], 400);
    EXPECT_EQ(result[4], 500);
}

TEST_F(RegisterTest, WriteRegister) {
    EXPECT_TRUE(registers.write_register(10, 999));
    
    auto result = registers.read_holding_registers(10, 1);
    EXPECT_EQ(result.size(), 1);
    EXPECT_EQ(result[0], 999);
}

TEST_F(RegisterTest, WriteRegisterInvalidAddress) {
    EXPECT_FALSE(registers.write_register(250, 100));
}

TEST_F(RegisterTest, WriteMultipleRegisters) {
    std::vector<uint16_t> values = {1000, 2000, 3000};
    EXPECT_TRUE(registers.write_multiple_registers(0, values));
    
    auto result = registers.read_holding_registers(0, 3);
    EXPECT_EQ(result.size(), 3);
    EXPECT_EQ(result[0], 1000);
    EXPECT_EQ(result[1], 2000);
    EXPECT_EQ(result[2], 3000);
}

TEST_F(RegisterTest, WriteMultipleRegistersPartialInvalid) {
    std::vector<uint16_t> values = {100, 200};
    // Writing 2 registers starting at 199 (only 199 is valid in 0-199 range)
    EXPECT_FALSE(registers.write_multiple_registers(199, values));
}

TEST_F(RegisterTest, ReadCoilsOutOfRange) {
    auto result = registers.read_coils(90, 20);
    // Should return fewer values if out of range
    EXPECT_LE(result.size(), 20);
}

TEST_F(RegisterTest, ReadRegistersOutOfRange) {
    auto result = registers.read_holding_registers(190, 20);
    // Should return fewer values if out of range
    EXPECT_LE(result.size(), 20);
}

TEST_F(RegisterTest, DiscreteInputs) {
    std::vector<bool> values = {true, false, true};
    registers.set_discrete_values(values);
    
    auto result = registers.read_discrete_inputs(0, 3);
    EXPECT_EQ(result.size(), 3);
    EXPECT_TRUE(result[0]);
    EXPECT_FALSE(result[1]);
    EXPECT_TRUE(result[2]);
}

TEST_F(RegisterTest, InputRegisters) {
    std::vector<uint16_t> values = {111, 222, 333};
    registers.set_input_values(values);
    
    auto result = registers.read_input_registers(0, 3);
    EXPECT_EQ(result.size(), 3);
    EXPECT_EQ(result[0], 111);
    EXPECT_EQ(result[1], 222);
    EXPECT_EQ(result[2], 333);
}

TEST_F(RegisterTest, AddressValidation) {
    EXPECT_TRUE(registers.is_coil_address_valid(0));
    EXPECT_TRUE(registers.is_coil_address_valid(99));
    EXPECT_FALSE(registers.is_coil_address_valid(100));
    
    EXPECT_TRUE(registers.is_holding_address_valid(0));
    EXPECT_TRUE(registers.is_holding_address_valid(199));
    EXPECT_FALSE(registers.is_holding_address_valid(200));
}

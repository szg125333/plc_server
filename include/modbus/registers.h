#pragma once

#include <vector>
#include <cstdint>
#include <memory>

namespace modbus {

class RegisterManager {
public:
    RegisterManager();

    // Initialize with counts
    void init(size_t coil_count, size_t discrete_count,
              size_t holding_count, size_t input_count);

    // Set initial values
    void set_coil_values(const std::vector<bool>& values);
    void set_discrete_values(const std::vector<bool>& values);
    void set_holding_values(const std::vector<uint16_t>& values);
    void set_input_values(const std::vector<uint16_t>& values);

    // Read operations
    std::vector<bool> read_coils(uint16_t address, uint16_t count) const;
    std::vector<bool> read_discrete_inputs(uint16_t address, uint16_t count) const;
    std::vector<uint16_t> read_holding_registers(uint16_t address, uint16_t count) const;
    std::vector<uint16_t> read_input_registers(uint16_t address, uint16_t count) const;

    // Write operations
    bool write_coil(uint16_t address, bool value);
    bool write_register(uint16_t address, uint16_t value);
    bool write_multiple_coils(uint16_t address, const std::vector<bool>& values);
    bool write_multiple_registers(uint16_t address, const std::vector<uint16_t>& values);

    // Validation
    bool is_coil_address_valid(uint16_t address) const;
    bool is_discrete_address_valid(uint16_t address) const;
    bool is_holding_address_valid(uint16_t address) const;
    bool is_input_address_valid(uint16_t address) const;

    // Get counts
    size_t coil_count() const { return coils_.size(); }
    size_t discrete_count() const { return discrete_inputs_.size(); }
    size_t holding_count() const { return holding_registers_.size(); }
    size_t input_count() const { return input_registers_.size(); }

private:
    std::vector<bool> coils_;
    std::vector<bool> discrete_inputs_;
    std::vector<uint16_t> holding_registers_;
    std::vector<uint16_t> input_registers_;
};

}  // namespace modbus

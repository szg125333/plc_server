#include "modbus/registers.h"
#include <algorithm>

namespace modbus {

RegisterManager::RegisterManager() = default;

void RegisterManager::init(size_t coil_count, size_t discrete_count,
                           size_t holding_count, size_t input_count) {
    coils_.resize(coil_count, false);
    discrete_inputs_.resize(discrete_count, false);
    holding_registers_.resize(holding_count, 0);
    input_registers_.resize(input_count, 0);
}

void RegisterManager::set_coil_values(const std::vector<bool>& values) {
    size_t count = std::min(values.size(), coils_.size());
    std::copy(values.begin(), values.begin() + count, coils_.begin());
}

void RegisterManager::set_discrete_values(const std::vector<bool>& values) {
    size_t count = std::min(values.size(), discrete_inputs_.size());
    std::copy(values.begin(), values.begin() + count, discrete_inputs_.begin());
}

void RegisterManager::set_holding_values(const std::vector<uint16_t>& values) {
    size_t count = std::min(values.size(), holding_registers_.size());
    std::copy(values.begin(), values.begin() + count, holding_registers_.begin());
}

void RegisterManager::set_input_values(const std::vector<uint16_t>& values) {
    size_t count = std::min(values.size(), input_registers_.size());
    std::copy(values.begin(), values.begin() + count, input_registers_.begin());
}

std::vector<bool> RegisterManager::read_coils(uint16_t address, uint16_t count) const {
    std::vector<bool> result;
    result.reserve(count);
    for (uint16_t i = 0; i < count && (address + i) < coils_.size(); ++i) {
        result.push_back(coils_[address + i]);
    }
    return result;
}

std::vector<bool> RegisterManager::read_discrete_inputs(uint16_t address, uint16_t count) const {
    std::vector<bool> result;
    result.reserve(count);
    for (uint16_t i = 0; i < count && (address + i) < discrete_inputs_.size(); ++i) {
        result.push_back(discrete_inputs_[address + i]);
    }
    return result;
}

std::vector<uint16_t> RegisterManager::read_holding_registers(uint16_t address, uint16_t count) const {
    std::vector<uint16_t> result;
    result.reserve(count);
    for (uint16_t i = 0; i < count && (address + i) < holding_registers_.size(); ++i) {
        result.push_back(holding_registers_[address + i]);
    }
    return result;
}

std::vector<uint16_t> RegisterManager::read_input_registers(uint16_t address, uint16_t count) const {
    std::vector<uint16_t> result;
    result.reserve(count);
    for (uint16_t i = 0; i < count && (address + i) < input_registers_.size(); ++i) {
        result.push_back(input_registers_[address + i]);
    }
    return result;
}

bool RegisterManager::write_coil(uint16_t address, bool value) {
    if (!is_coil_address_valid(address)) {
        return false;
    }
    coils_[address] = value;
    return true;
}

bool RegisterManager::write_register(uint16_t address, uint16_t value) {
    if (!is_holding_address_valid(address)) {
        return false;
    }
    holding_registers_[address] = value;
    return true;
}

bool RegisterManager::write_multiple_coils(uint16_t address, const std::vector<bool>& values) {
    for (size_t i = 0; i < values.size(); ++i) {
        if (!is_coil_address_valid(address + i)) {
            return false;
        }
    }
    for (size_t i = 0; i < values.size(); ++i) {
        coils_[address + i] = values[i];
    }
    return true;
}

bool RegisterManager::write_multiple_registers(uint16_t address, const std::vector<uint16_t>& values) {
    for (size_t i = 0; i < values.size(); ++i) {
        if (!is_holding_address_valid(address + i)) {
            return false;
        }
    }
    for (size_t i = 0; i < values.size(); ++i) {
        holding_registers_[address + i] = values[i];
    }
    return true;
}

bool RegisterManager::is_coil_address_valid(uint16_t address) const {
    return address < coils_.size();
}

bool RegisterManager::is_discrete_address_valid(uint16_t address) const {
    return address < discrete_inputs_.size();
}

bool RegisterManager::is_holding_address_valid(uint16_t address) const {
    return address < holding_registers_.size();
}

bool RegisterManager::is_input_address_valid(uint16_t address) const {
    return address < input_registers_.size();
}

}  // namespace modbus

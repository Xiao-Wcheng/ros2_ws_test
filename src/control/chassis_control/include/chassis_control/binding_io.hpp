#pragma once

#include "chassis_control/plc_session.hpp"

#include <array>
#include <charconv>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>

namespace plc {
using FeedbackMap = std::array<S7Address, 6>;

// Accept only the absolute bit formats M62.1, I1.0 and DB12.DBX4.3.
inline S7Address parseFeedback(const std::string& address) {
    std::string_view rest(address);
    auto invalid = [&]() { return std::invalid_argument("Invalid binding bit address: " + address); };
    auto number = [&](std::string_view separator) {
        unsigned value{};
        auto result = std::from_chars(rest.data(), rest.data() + rest.size(), value, 10);
        if (result.ec != std::errc{} || value > 65535) throw invalid();
        rest.remove_prefix(static_cast<std::size_t>(result.ptr - rest.data()));
        if (rest.substr(0, separator.size()) != separator) throw invalid();
        rest.remove_prefix(separator.size());
        return static_cast<int>(value);
    };

    S7Address a{S7_AREA_MK, 0, 0, 0, 0, 1};
    if (rest.substr(0, 2) == "DB") {
        rest.remove_prefix(2);
        a.area = S7_AREA_DB;
        a.dbNumber = number(".DBX");
    } else if (!rest.empty() && (rest.front() == 'M' || rest.front() == 'I')) {
        a.area = rest.front() == 'M' ? S7_AREA_MK : S7_AREA_PE;
        rest.remove_prefix(1);
    } else {
        throw invalid();
    }
    a.startByte = number(".");
    if (rest.size() != 1 || rest.front() < '0' || rest.front() > '7') throw invalid();
    a.startBit = rest.front() - '0';
    return a;
}

namespace binding_detail {
inline bool validBit(const S7Address& a) {
    return (a.area == S7_AREA_MK || a.area == S7_AREA_PE || a.area == S7_AREA_DB) &&
           a.dbNumber >= 0 && a.dbNumber <= 65535 && (a.area == S7_AREA_DB || !a.dbNumber) &&
           a.startByte >= 0 && a.startByte <= 65535 && a.startBit >= 0 && a.startBit <= 7 &&
           a.dataType == 0 && a.dataSize == 1;
}

inline bool sameByte(const S7Address& a, const S7Address& b) {
    return a.area == b.area && a.dbNumber == b.dbNumber && a.startByte == b.startByte;
}
}  // namespace binding_detail

template<std::size_t N>
inline void validateBinding(const Addresses& chassis, const std::array<S7Address,N>& feedback) {
    const auto found = chassis.find(CMD_BINDING);
    if (found == chassis.end()) throw std::invalid_argument("Missing binding trigger");
    const auto& trigger = found->second;
    if (!binding_detail::validBit(trigger) || trigger.area == S7_AREA_PE)
        throw std::invalid_argument("Binding trigger must be one M or DB bit");

    // Reserve chassis register ranges, including the dedicated completion bytes.
    auto checkRange = [&](const S7Address& bit) {
        for (const auto& [cmd, other] : chassis) {
            if (cmd == CMD_BINDING || bit.area != other.area || bit.dbNumber != other.dbNumber)
                continue;
            if (bit.startByte >= other.startByte &&
                int64_t(bit.startByte) - other.startByte < other.dataSize)
                throw std::invalid_argument("Binding byte conflicts with chassis command " +
                                            std::to_string(cmd));
        }
    };
    checkRange(trigger);
    for (std::size_t i = 0; i < feedback.size(); ++i) {
        const auto& bit = feedback[i];
        if (!binding_detail::validBit(bit)) throw std::invalid_argument("Invalid binding feedback");
        checkRange(bit);
        auto matches = [&](const S7Address& other) {
            return binding_detail::sameByte(bit, other) && bit.startBit == other.startBit;
        };
        if (matches(trigger) || std::any_of(feedback.begin(), feedback.begin() + i, matches))
            throw std::invalid_argument("Binding signals must have distinct bit addresses");
    }
}

inline void validateBinding(const Addresses& chassis) {
    validateBinding(chassis, std::array<S7Address,0>{});
}

template<class Bus>
bool readTrigger(Bus& bus, const S7Address& trigger, std::array<bool,7>& out) {
    uint8_t byte{};
    if (!binding_detail::validBit(trigger) || !bus.read(trigger,byte)) return false;
    out.fill(false);
    out[0]=(byte & (1u << trigger.startBit)) != 0;
    return true;
}

// A byte is sampled once per call. Different bytes may span PLC scan cycles.
// A failed read leaves the caller's output unchanged.
template<class Bus>
bool readBinding(Bus& bus, const S7Address& trigger, const FeedbackMap& feedback,
                 std::array<bool, 7>& out) {
    auto point = [&](std::size_t i) -> const S7Address& {
        return i == 0 ? trigger : feedback[i - 1];
    };
    std::array<uint8_t, 7> bytes{};
    std::array<bool, 7> bits{};
    for (std::size_t i = 0; i < bits.size(); ++i) {
        const auto& a = point(i);
        if (!binding_detail::validBit(a)) return false;
        std::size_t j = 0;
        while (j < i && !binding_detail::sameByte(a, point(j))) ++j;
        if (j < i) bytes[i] = bytes[j];
        else if (!bus.read(a, bytes[i])) return false;
        bits[i] = (bytes[i] & (1u << a.startBit)) != 0;
    }
    out = bits;
    return true;
}
}  // namespace plc

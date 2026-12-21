#pragma once
#include "chassis_control/s7_address.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

// No ROS, Snap7 or clock dependencies. The bridge supplies steady-clock seconds.
namespace plc {
using Addresses = std::map<uint8_t, S7Address>;

enum class Port { Auto, Manual, Setpoint };

inline bool allowed(Port port, uint8_t cmd, uint64_t id, size_t publishers, size_t bridges) {
    if (publishers != 1 || bridges != 1) return false;
    if (port == Port::Auto) return id != 0 && cmd >= 8 && cmd <= 15;
    if (id != 0) return false;
    if (port == Port::Setpoint) return cmd >= 12 && cmd <= 15;
    return cmd >= 7 && cmd <= 11;
}

struct Transport {
    virtual ~Transport() = default;
    virtual bool read(const S7Address& a, uint8_t& value) = 0;
    // BIT/BIT_CLEAR addresses carry a logical 1/0, never a byte image.
    virtual bool write(const S7Address& a, const uint8_t* data) = 0;
};

inline std::string validate(const Addresses& m) {
    for (const auto& entry : m) {
        const auto& a = entry.second;
        if ((a.area != S7_AREA_DB && a.area != S7_AREA_MK && a.area != S7_AREA_PA)
            || a.dbNumber < 0 || a.dbNumber > 65535 || a.startByte < 0
            || a.startByte > 65536 - a.dataSize || a.startBit < 0 || a.startBit > 7
            || (a.area != S7_AREA_DB && a.dbNumber != 0))
            return "Invalid PLC area, DB, byte or bit for cmd " + std::to_string(entry.first);
    }
    for (auto cmd : {CMD_HORIZONTAL_COMPLETE_READ, CMD_VERTICAL_COMPLETE_READ}) {
        const auto& a = m.at(cmd);
        const auto& b = m.at(cmd + 1);
        if (a.area != b.area || a.dbNumber != b.dbNumber || a.startByte != b.startByte)
            return "Completion and reset addresses must share a byte";
    }
    for (auto i = m.begin(); i != m.end(); ++i) {
        for (auto j = std::next(i); j != m.end(); ++j) {
            const auto& a = i->second;
            const auto& b = j->second;
            if (a.area != b.area || a.dbNumber != b.dbNumber ||
                a.startByte + a.dataSize <= b.startByte || b.startByte + b.dataSize <= a.startByte)
                continue;
            if (a.dataType == 0 && b.dataType == 0 && a.startBit != b.startBit) continue;
            if ((i->first == CMD_HORIZONTAL_COMPLETE_READ || i->first == CMD_VERTICAL_COMPLETE_READ)
                && j->first == i->first + 1) continue;
            return "Overlapping PLC commands " + std::to_string(i->first) + "/" + std::to_string(j->first);
        }
    }
    return {};
}

inline std::string idSuffix(uint64_t id) {
    return id ? ";id=" + std::to_string(id) : "";
}

inline std::string ack(uint8_t cmd, bool success, uint64_t id) {
    return "cmd=" + std::to_string(cmd) + (success ? ";ok=1" : ";ok=0") + idSuffix(id);
}

inline std::array<uint8_t, 4> encode32(float value, bool real) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    uint32_t bits{};
    if (real) std::memcpy(&bits, &value, sizeof(bits));
    else bits = static_cast<uint32_t>(value);
    return {uint8_t(bits >> 24), uint8_t(bits >> 16), uint8_t(bits >> 8), uint8_t(bits)};
}

class Session {
public:
    Session(Transport& io, Addresses map, double timeout, double pitch)
        : io_(io), map_(std::move(map)), timeout_(timeout), pitch_(pitch) {
        const auto error = validate(map_);
        if (!error.empty()) throw std::invalid_argument(error);
        if (!(std::isfinite(timeout) && timeout > 0 && std::isfinite(pitch) && pitch > 0))
            throw std::invalid_argument("Invalid motion timeout or rebar pitch");
    }

    bool active() const { return completion_ != 0; }
    bool hasSetpoints() const { return distance_ || count_ || forward_speed_ || side_speed_; }
    bool faulted() const { return !fault_.empty(); }
    const std::string& fault() const { return fault_; }

    std::string fail(const std::string& why) {
        if (!faulted()) fault_ = why;
        return fault_;
    }

    void disconnected() {
        clearSetpoints();
        if (active()) fail("Lost communication during motion; physical state unknown");
    }

    bool ready() { return !active() && !faulted() && probe(); }

    bool probe() {
        uint8_t h{}, v{};
        if (!io_.read(map_.at(CMD_HORIZONTAL_COMPLETE_READ), h) ||
            !io_.read(map_.at(CMD_VERTICAL_COMPLETE_READ), v)) {
            disconnected();
            return false;
        }
        return validHorizontal(h);
    }

    // Empty result means the write succeeded. Triggers are never replayed.
    std::string send(uint8_t cmd, float value, uint64_t id, double now) {
        if (faulted()) return fault_;
        if (active()) return fail("Another command arrived during an unfinished motion");
        if (cmd == CMD_BINDING) return "Use the interlocked binding service";
        if (!std::isfinite(value) || !map_.count(cmd) || cmd >= CMD_HORIZONTAL_COMPLETE_READ)
            return fail("Invalid or reserved command");
        if (id) {
            if (std::find(recent_.begin(), recent_.end(), id) != recent_.end())
                return fail("Duplicate command ID");
            recent_.push_back(id);
            if (recent_.size() > 128) recent_.pop_front();
        }
        const auto& addr = map_.at(cmd);
        if (addr.dataType != 0) {
            const bool real = cmd == CMD_SET_FORWARD_DISTANCE;
            if (value <= 0 || (!real && (value < 1 || double(value) > UINT32_MAX)))
                return fail("Invalid setpoint or DWORD overflow");
            if (cmd == CMD_SET_HORIZONTAL_REBAR_COUNT && std::trunc(value) != value)
                return fail("Horizontal count must be a positive integer");
            const auto bytes = encode32(value, real);
            if (!io_.write(addr, bytes.data())) return fail("Setpoint write failed");
            const auto v = real ? double(value) : double(static_cast<uint32_t>(value));
            setpoint_ids_[cmd - CMD_SET_FORWARD_DISTANCE] = id;
            switch (cmd) {
                case CMD_SET_FORWARD_DISTANCE: distance_ = v; break;
                case CMD_SET_FORWARD_SPEED: forward_speed_ = v; break;
                case CMD_SET_HORIZONTAL_REBAR_COUNT: count_ = v; break;
                case CMD_SET_HORIZONTAL_SPEED: side_speed_ = v; break;
            }
            return {};
        }
        const bool horizontal = cmd == CMD_HORIZONTAL_FWD || cmd == CMD_HORIZONTAL_BWD;
        const bool longitudinal = cmd == CMD_VERTICAL_FWD || cmd == CMD_VERTICAL_BWD;
        if (horizontal || longitudinal) {
            const double mm = horizontal ? count_ * pitch_ * 1000. : distance_;
            const double speed = horizontal ? side_speed_ : forward_speed_;
            if (mm <= 0 || speed <= 0) return fail("Missing fresh distance/count or speed");
            const int axis = horizontal ? 1 : 0;
            const auto first = setpoint_ids_[axis], second = setpoint_ids_[axis + 2];
            // The executor numbers distance/count, speed and trigger consecutively.
            // An explicit manual set uses ID 0 for all three.
            if (id ? (id < 3 || first != id - 2 || second != id - 1 ||
                      (first >> 32) != (id >> 32)) : (first != 0 || second != 0))
                return fail("Trigger does not match the setpoint sequence");
            completion_ = horizontal ? CMD_HORIZONTAL_COMPLETE_READ : CMD_VERTICAL_COMPLETE_READ;
            if (!resetAndVerify()) return fail("Could not verify completion reset before trigger");
            deadline_ = now + timeout_ + mm / speed;
            motion_id_ = id;
            clearSetpoints();
        }
        if (!writeBit(addr, true)) return fail("Unconfirmed trigger; physical state unknown");
        return {};
    }

    // Empty means pending/idle, or a latched fault. A failed reset never reports success.
    std::string poll(double now) {
        if (!active() || faulted()) return {};
        if (now >= deadline_) {
            fail("Timeout waiting for PLC completion; physical state unknown");
            return {};
        }
        uint8_t raw{};
        if (!io_.read(map_.at(completion_), raw)) {
            disconnected();
            return {};
        }
        const bool horizontal = completion_ == CMD_HORIZONTAL_COMPLETE_READ;
        if (horizontal && !validHorizontal(raw)) return {};
        if (raw) {
            if (!resetAndVerify()) {
                fail("Completion seen but reset not verified");
                return {};
            }
            completion_ = 0;
            return (horizontal ? "horizontal" : "longitudinal") + idSuffix(motion_id_);
        }
        return {};
    }

private:
    void clearSetpoints() {
        distance_ = forward_speed_ = count_ = side_speed_ = 0;
        setpoint_ids_.fill(0);
    }

    bool validHorizontal(uint8_t raw) {
        const auto mask = 1u << map_.at(CMD_HORIZONTAL_COMPLETE_RESET).startBit;
        if (raw & ~mask) {
            fail("Unexpected bits in horizontal completion byte; verify PLC contract");
            return false;
        }
        return true;
    }

    bool writeBit(const S7Address& a, bool set) {
        if (!set) {
            uint8_t raw{};
            if (!io_.read(a, raw) || !validHorizontal(raw)) return false;
        }
        const uint8_t bit = set ? 1 : 0;
        return io_.write(a, &bit);
    }

    bool resetAndVerify() {
        const auto& reset = map_.at(completion_ + 1);
        const uint8_t zero = 0;
        const bool ok = completion_ == CMD_HORIZONTAL_COMPLETE_READ
            ? writeBit(reset, false) : io_.write(reset, &zero);
        uint8_t raw{};
        return ok && io_.read(map_.at(completion_), raw) && raw == 0;
    }

    Transport& io_;
    const Addresses map_;
    const double timeout_, pitch_;
    std::deque<uint64_t> recent_;
    std::array<uint64_t, 4> setpoint_ids_{};
    std::string fault_;
    double distance_{}, forward_speed_{}, count_{}, side_speed_{}, deadline_{};
    uint8_t completion_{};
    uint64_t motion_id_{};
};
}  // namespace plc

#pragma once

#include "chassis_control/plc_session.hpp"
#include <snap7.h>

namespace plc {
// All external I/O is confined to this adapter. No background writes or retries.
class Snap7Transport final : public Transport {
public:
    Snap7Transport() : client_(Cli_Create()) {
        if (!client_) throw std::runtime_error("Snap7 client creation failed");
    }
    ~Snap7Transport() override {
        disconnect();
        Cli_Destroy(&client_);
    }
    Snap7Transport(const Snap7Transport&) = delete;
    Snap7Transport& operator=(const Snap7Transport&) = delete;

    bool connected() const { return connected_; }
    const std::string& error() const { return error_; }

    bool connect(const std::string& ip, int rack, int slot) {
        if (!connected_) connected_ = check(Cli_ConnectTo(client_, ip.c_str(), rack, slot));
        return connected_;
    }

    bool read(const S7Address& a, uint8_t& value) override {
        return connected_ && check(Cli_ReadArea(client_, a.area, a.dbNumber, a.startByte,
                                                 1, S7WLByte, &value));
    }

    bool triggerBit(const S7Address& a) {
        const uint8_t one = 1;
        return a.dataType == 0 && write(a, &one);
    }

    bool write(const S7Address& a, const uint8_t* data) override {
        // S7WLBit takes an absolute bit offset. Never write a stale byte back.
        if (a.dataType == 0 || a.dataType == 5) {
            if (a.dataSize != 1 || *data != (a.dataType == 0 ? 1 : 0)) return false;
            uint8_t bit = *data;
            return connected_ && check(Cli_WriteArea(client_, a.area, a.dbNumber,
                a.startByte * 8 + a.startBit, 1, S7WLBit, &bit));
        }
        int word = S7WLByte;
        if (a.dataType == 3 && a.dataSize == 4) word = S7WLDWord;
        else if (a.dataType == 4 && a.dataSize == 4) word = S7WLReal;
        else if (a.dataType != 6 || a.dataSize != 1 || *data != 0) return false;
        std::array<uint8_t, 4> buf{};
        std::copy_n(data, a.dataSize, buf.begin());
        return connected_ && check(Cli_WriteArea(client_, a.area, a.dbNumber, a.startByte,
                                                 1, word, buf.data()));
    }

private:
    void disconnect() {
        if (connected_) Cli_Disconnect(client_);
        connected_ = false;
    }

    bool check(int result) {
        if (result == 0) return true;
        char description[512]{};
        Cli_ErrorText(result, description, sizeof(description));
        error_ = std::to_string(result) + " " + description;
        disconnect();
        return false;
    }

    S7Object client_;
    bool connected_{false};
    std::string error_;
};
}  // namespace plc

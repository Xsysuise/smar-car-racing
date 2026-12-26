#pragma once
#include <cmath>
#include <cstdint>

namespace scorpio_race {
struct Sample {
    double distance, interval;
    bool valid;
};

// Called only by the JZD feedback thread. Same sign and reduction as NXROBO.
// The raw counter wraps at 65536. Never invent a zero measurement at startup.
class Encoder {
    bool initialized_ = false;
    std::uint16_t count_ = 0;
    double stamp_ = 0;
    static bool prefix(const unsigned char *p, unsigned char type) {
        return p[0] == 0x08 && p[1] == type && p[2] == 0x83 && p[3] == 0x43;
    }
    Sample reject() {
        initialized_ = false;
        return {0, 0, false};
    }
public:
    // CerealPort forwards arbitrary read() chunks. The checked OEM version
    // establishes a minimum length and byte positions only. Never assume a
    // fixed wire length, join chunks, or manufacture timestamps for a burst.
    Sample read_callback(const unsigned char *data, int length, double stamp) {
        if (!data || length <= 10 || !prefix(data, 0x01)) return reject();
        for (int i = 4; i <= length - 4; ++i) {
            // A second recognisable odometer/status prefix is ambiguous. It
            // can also occur in payload, so conservatively discard the chunk.
            if (prefix(data + i, 0x01) || prefix(data + i, 0x05)) return reject();
        }
        return read((data[8] << 8) | data[7], stamp);
    }

    Sample read(std::uint16_t count, double stamp) {
        const double dt = stamp - stamp_;
        const int steps = (static_cast<int>(count) - count_ + 98304) % 65536 - 32768;
        const double ds = -steps * (3.141592653589793 * 0.105 / (360 * 36.0234375));
        if (!std::isfinite(stamp) || stamp <= 0) return reject();
        // A long gap discards travel but the fresh counter can seed the next
        // interval. Do not use a jump or duplicate timestamp as a new seed.
        const bool valid = initialized_ && dt <= 0.250;
        if (valid && (dt < 0.005 || std::abs(ds) > dt * 1.0)) return reject();
        initialized_ = true;
        count_ = count;
        stamp_ = stamp;
        return valid ? Sample{ds, dt, true} : Sample{0, 0, false};
    }
};
}

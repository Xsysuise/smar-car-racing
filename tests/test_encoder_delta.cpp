#include "delta.hpp"
#include "ownership.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <sstream>
#include <vector>

using scorpio_race::Encoder;
using scorpio_race::Sample;

static void invalid(const Sample &s) {
    assert(!s.valid && s.distance == 0 && s.interval == 0);
}

static void check(const Sample &s, int steps, double dt) {
    const double metres_per_tick = std::acos(-1.0) * 0.105 / (360 * 36.0234375);
    assert(s.valid);
    assert(std::abs(s.distance - steps * metres_per_tick) < 1e-12);
    assert(std::abs(s.interval - dt) < 1e-12);
}

int main() {
    // Fake /proc/locks and stat entries. No serial descriptors are opened.
    struct stat stm{}, can{};
    stm.st_dev = makedev(0, 6);
    stm.st_ino = 314;
    can.st_dev = makedev(8, 0x1b);
    can.st_ino = 100;
    auto occupied = [&](const std::string &data) {
        std::istringstream locks(data);
        return scorpio_race::lock_present(locks, stm, can);
    };
    assert(!occupied(""));
    assert(!occupied("1: POSIX ADVISORY WRITE 42 00:09:314 0 EOF\n"));
    assert(occupied("2: POSIX ADVISORY WRITE 44 00:06:314 0 EOF\n"));
    assert(occupied("3: POSIX ADVISORY WRITE 50 08:1b:100 0 EOF\n"));
    std::istringstream failed;
    failed.setstate(std::ios::badbit);
    assert(scorpio_race::lock_present(failed, stm, can));
    std::vector<unsigned char> status = {8, 5, 0x83, 0x43, 0, 0, 0, 0, 0, 0x4c, 0x4d};
    assert(!scorpio_race::motor_fault(status.data(), status.size()));
    status[8] = 4;
    assert(scorpio_race::motor_fault(status.data(), status.size()));
    assert(!scorpio_race::motor_fault(status.data(), 10));
    status[7] = 1;
    status[8] = 0;
    status.insert(status.begin(), 11, 0);
    assert(scorpio_race::motor_fault(status.data(), status.size()));
    status[12] = 1;  // this is an odometer prefix, not a status
    assert(!scorpio_race::motor_fault(status.data(), status.size()));

    Encoder counter;
    invalid(counter.read(65534, 1));
    check(counter.read(2, 1.1), -4, 0.1);
    check(counter.read(65534, 1.2), 4, 0.1);
    check(counter.read(65534, 1.3), 0, 0.1);
    // A skipped callback can still leave a valid cumulative interval.
    check(counter.read(65434, 1.5), 100, 0.2);
    check(counter.read(65424, 1.75), 10, 0.25);
    invalid(counter.read(65423, 2.01));  // over 250 ms
    check(counter.read(65420, 2.11), 3, 0.1);
    invalid(counter.read(65419, 2.11));  // duplicate
    invalid(counter.read(65418, 2.2));   // baseline
    invalid(counter.read(65417, 2.18));  // backwards
    invalid(counter.read(7, std::numeric_limits<double>::quiet_NaN()));
    invalid(counter.read(7, 0));
    invalid(counter.read(7, 2.5));
    invalid(counter.read(8, 2.504));     // under 5 ms
    invalid(counter.read(8, 2.6));
    invalid(counter.read(30000, 2.7));   // implausible distance
    invalid(counter.read(30001, 2.8));   // no delta against a rejected count
    check(counter.read(30000, 2.9), 1, 0.1);

    // Synthetic callback buffers exercising only the fields the OEM reads.
    // This minimum-size example does not specify a complete wire format.
    std::vector<unsigned char> buf = {8, 1, 0x83, 0x43, 0, 0, 0, 0xff, 0, 0, 0};
    Encoder stream;
    auto push = [&](double t) {
        return stream.read_callback(buf.data(), static_cast<int>(buf.size()), t);
    };
    invalid(stream.read_callback(nullptr, 0, 0.5));
    for (int n = 1; n <= 10; ++n) invalid(stream.read_callback(buf.data(), n, 0.6));
    invalid(push(1.0));
    buf[7] = 0;
    buf[8] = 1;
    check(push(1.1), -1, 0.1);  // 0x00ff -> 0x0100, little endian
    const auto other = buf;
    buf.insert(buf.end(), other.begin(), other.end());
    invalid(push(1.2));
    buf[12] = 5;  // an additional known status prefix
    invalid(push(1.3));
    buf = other;
    invalid(push(1.4));
    check(push(1.5), 0, 0.1);
    buf[1] = 5;  // status alone is not wheel travel
    invalid(push(1.6));
    buf[1] = 1;
    buf[3] = 0;
    invalid(push(1.7));
}

#pragma once

#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/un.h>
#include <unistd.h>

namespace scorpio_race {
// Linux abstract socket prevents two copies from racing to register the
// same ROS name. It vanishes on exit and never opens a serial device.
class ChassisOwner {
    int fd_ = -1;
public:
    ChassisOwner() = default;
    ChassisOwner(const ChassisOwner &) = delete;
    ChassisOwner &operator=(const ChassisOwner &) = delete;
    ~ChassisOwner() { if (fd_ >= 0) ::close(fd_); }

    bool acquire() {
        static constexpr char name[] = "\0xsysuise.scorpio.ttyS0.CanBase";
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        static_assert(sizeof(name) <= sizeof(address.sun_path), "singleton name too long");
        std::memcpy(address.sun_path, name, sizeof(name) - 1);
        fd_ = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        return fd_ >= 0 && ::bind(fd_, reinterpret_cast<sockaddr *>(&address),
            offsetof(sockaddr_un, sun_path) + sizeof(name) - 1) == 0;
    }
};

// CerealPort uses F_SETLK. Catch an already-running OEM instance before
// ros::init can displace it. Its actual F_SETLK is still the final arbiter.
inline bool lock_present(std::istream &locks, const struct stat &a, const struct stat &b) {
    std::string line;
    while (std::getline(locks, line)) {
        unsigned int maj, min;
        unsigned long long ino;
        if (std::sscanf(line.c_str(), "%*s %*s %*s %*s %*s %x:%x:%llu", &maj, &min, &ino) != 3)
            continue;
        for (const struct stat *dev : {&a, &b}) {
            if (major(dev->st_dev) == maj && minor(dev->st_dev) == min && dev->st_ino == ino)
                return true;
        }
    }
    return !locks.eof() || locks.bad();
}

inline bool devices_available() {
    struct stat stm{}, can{};
    std::ifstream locks("/proc/locks");
    return ::stat("/dev/ttyS0", &stm) == 0 && ::stat("/dev/CanBase", &can) == 0 &&
        S_ISCHR(stm.st_mode) && S_ISCHR(can.st_mode) && stm.st_rdev != can.st_rdev &&
        ::access("/dev/ttyS0", R_OK | W_OK) == 0 && ::access("/dev/CanBase", R_OK | W_OK) == 0 &&
        locks && !lock_present(locks, stm, can);
}
}

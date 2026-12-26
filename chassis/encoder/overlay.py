"""Emit a JZD-only instrumentation overlay to a new build file, never edit OEM sources."""

import hashlib
import sys
from pathlib import Path

DIGEST = "2309beffd8f9a494779a577b8fd32e5e7e0481c2384e713041556d5bb8d804ad"


def instrument(raw):
    if hashlib.sha256(raw).hexdigest() != DIGEST:
        raise ValueError("底盘源码与离线核对的版本不符，停止生成")
    code = raw.decode()
    # Two OEM int callbacks fall off the end on success. Their dispatcher
    # ignores return values, but optimized C++ builds can still miscompile it.
    hooks = [
        ('ROS_INFO("this is a null function!");', "\n\t\treturn 0;"),
        ("pub_fback_cmd_vel.publish(odom.twist.twist);\n\t\t}", "\n\t\treturn 0;"),
        ("#include <sensor_msgs/Imu.h>", '\n#include "tap.hpp"'),
        ("ros::Publisher pub_imu;", "\n\tscorpio_race::EncoderTap encoder_tap;"),
        ("motor_type = checkMotorType();", "\n\t\tif (motor_type == MOTOR_TYPE_JZD) encoder_tap.init(n);"),
        ("Current_PWM = (buf[8] << 8) | buf[7];",
         "\n\t\t\t\t\tif (motor_type == MOTOR_TYPE_JZD) encoder_tap.submit(buf, len);"),
    ]
    for anchor, extra in hooks:
        if code.count(anchor) != 1:
            raise ValueError("底盘插入点不唯一")
        code = code.replace(anchor, anchor + extra)
    # The launch file has already loaded the configuration on the parameter
    # server. A recording build must not copy files into the platform package.
    start = code.index("std::string cmd;", code.index("void loadMotorConfig()"))
    end = code.index('if (n.getParam("/motor/angle_offset"', start)
    return code[:start] + code[end:]


if __name__ == "__main__":
    source, target = map(Path, sys.argv[1:])
    if source.resolve() == target.resolve() or target.is_symlink() or target.name != "instrumented.cpp":
        raise ValueError("仅允许输出到构建目录的 instrumented.cpp")
    target.write_text(instrument(source.read_bytes()))

"""Emit a JZD-only instrumentation overlay to a new build file, never edit OEM sources."""

import hashlib
import sys
from pathlib import Path

DIGEST = "2309beffd8f9a494779a577b8fd32e5e7e0481c2384e713041556d5bb8d804ad"


def instrument(raw):
    if hashlib.sha256(raw).hexdigest() != DIGEST:
        raise ValueError("底盘源码与离线核对的版本不符，停止生成")
    code = raw.decode()

    def replace(anchor, replacement):
        nonlocal code
        if code.count(anchor) != 1:
            raise ValueError("底盘插入点不唯一 " + anchor)
        code = code.replace(anchor, replacement)

    def between(first, stop, replacement=""):
        nonlocal code
        start = code.index(first)
        end = code.index(stop, start)
        code = code[:start] + replacement + code[end:]

    replace("#include <sensor_msgs/Imu.h>", '#include <sensor_msgs/Imu.h>\n#include "tap.hpp"')
    replace("ros::Publisher pub_imu;", """ros::Publisher pub_imu;
    scorpio_race::EncoderTap encoder_tap;
    std::atomic<bool> tripped{false};
    boost::mutex stm_mutex;
    bool static_test = true;""")
    replace('ros::init(argc, argv, "car_base");', '''scorpio_race::ChassisOwner owner;
    if (!owner.acquire() || !scorpio_race::devices_available()) {
        std::cerr << "Chassis busy, missing or inaccessible (ttyS0, CanBase)" << std::endl;
        return 2;
    }
    ros::init(argc, argv, "car_base");
    if (!scorpio_race::team_master()) {
        std::cerr << "Expected team ROS master on localhost (11321 or 11342)" << std::endl;
        return 2;
    }''')
    replace('ros::NodeHandle _n("~");', '''ros::NodeHandle _n("~");
    if (argc != 2 || std::string(argv[1]) != "/dev/ttyS0" ||
        !scorpio_race::valid_parameters(_n)) {
        ROS_FATAL("Expected /dev/ttyS0, real time, private hall_encoder=false and /motor/angle_offset");
        return 2;
    }''')
    replace("motor_type = checkMotorType();", '''motor_type = checkMotorType();
        if (motor_type != MOTOR_TYPE_JZD) {
            ROS_FATAL("Expected JZD in /opt/nxrobo/ScorpioMotorType.txt. No serial ports opened.");
            std::exit(2);
        }
        if (!scorpio_race::read_mode(n, static_test)) {
            ROS_FATAL("Expected boolean static_test. Test master 11342 requires static_test=true");
            std::exit(2);
        }
        encoder_tap.init(n);''')
    replace("sub_acker_vel = n.subscribe", '''if (static_test) {
                ROS_INFO("Static capture: movement subscription disabled");
                return;
            }
            sub_acker_vel = n.subscribe''')
    replace("if (newbit)", "if (newbit && !static_test && !tripped)")
    replace("void write_vel2motor(float speed)\n\t{", """void write_vel2motor(float speed)
    {
        if (static_test || tripped) speed = 0;""")
    between("if (stmcsn.motor_type == 1)", "ros::spin();",
            code[code.index("stmcsn.startSerial(boost::bind(&STM32ComSwitchNode::getComCanData"):].splitlines()[0] + "\n\t")
    replace("ros::spin();", """ros::spin();
    return stmcsn.tripped ? 3 : 0;""")

    # No /odom, feedback twist or TF publisher exists in this binary. Process
    # only complete STM32 IMU payloads, independently of motor callback timing.
    replace("tf::TransformBroadcaster tf_broadcaster;", "")
    between('//\tros::param::get("~hall_encoder"', 'if (n.getParam("limited_speed"', "hall_encoder = false;\n\t\t")
    replace("callFunction(recvbuf[4], recvbuf + 5, len - 6);",
            "callFunction(recvbuf[4], recvbuf + 5, framelen - 6);")
    between("static unsigned int timesec, lastsec;", "float acvx,",
            "if (!buf || len < 26) return -1;\n\t\t")
    between("int curr_idx = (idx + COUNT_TIMES", "acvx = (float")
    between("if (hall_encoder)", "int writeData(", "return 0;\n\t}\n\n\t")
    replace('ROS_INFO("this is a null function!");', 'ROS_INFO("this is a null function!");\n\t\treturn 0;')

    # Single attempt. Do not clear a stall or re-energize a faulted motor.
    replace("unsigned int countSerial, lastCountSerial;", "unsigned int countSerial = 0, lastCountSerial = 0;")
    for name in ("Current_Speed", "Flag_Get_Motor"):
        replace("int " + name + (";" if name == "Current_Speed" else " = 0;"),
                "std::atomic<int> " + name + "{0};")
    replace("(double)Current_Speed /", "(double)Current_Speed.load() /")
    replace("while((Flag_Get_Motor == 0)||(first_time == 1))", "if (first_time)")
    replace("write_Can_Odom_Switch(0x01);", '''Flag_Get_Motor = 0;
                    write_Can_Odom_Switch(0x01);
                    for (int i = 0; i < 20 && ros::ok() && !tripped && !Flag_Get_Motor; ++i)
                        usleep(50000);
                    if (!ros::ok() || tripped) return;
                    if (!Flag_Get_Motor) {
                        trip("No usable JZD encoder interval after setup");
                        return;
                    }''')
    replace("Flag_Get_Motor = 1;", "if (encoder_tap.submit(buf, len)) Flag_Get_Motor = 1;")
    replace("int Flag_Motor_Error = 0;", "")
    between("if (Flag_Motor_Error)", "write_Can_Get_Motor_Status();")
    replace("write_Can_Clear_Stall();", "if (tripped || !ros::ok()) return;")
    between("if (overCurrent)", "int read_write_Data(", "}\n\n\t")
    replace("static int ovcnt = 0;", "if (tripped) return;")
    replace("int overCurrent;", "")
    replace("overCurrent = 0;\n\t\tnew_vel_bit", "new_vel_bit")
    between('ROS_ERROR("the motor is overcurrent!");', "\n\t\t\t\t\t}\n\t\t\t\t\telse",
            'trip("Motor overcurrent");\n\t\t\t\t\t\t}')
    replace("void getComCanData(char *buf_r, int len)\n\t{", '''void trip(const char *reason) {
        if (tripped.exchange(true)) return;
        startCloseCmd(0x01, 0);
        ROS_FATAL("%s. Motor power-off requested; manual inspection required.", reason);
        ros::requestShutdown();
    }
    void getComCanData(char *buf_r, int len)
    {
        if (tripped || !buf_r || len <= 0) return;
        if (scorpio_race::motor_fault(reinterpret_cast<unsigned char *>(buf_r), len)) {
            trip("JZD motor fault");
            return;
        }''')
    replace("Flag_Motor_Error = 1;", 'trip("JZD motor fault");')
    replace("// Compose comand", """boost::mutex::scoped_lock lock(stm_mutex);
        if (tripped && (cmd != 0x06 || len != 2 || buf[1] != 0)) return -1;""")

    # Release the serial mutex even when a write throws. The zero-speed
    # path calls write_Can_Free_Wheel(), which takes this same mutex.
    code = code.replace("s3_mutex.lock();", "{ boost::mutex::scoped_lock lock(s3_mutex);")
    code = code.replace("s3_mutex.unlock();", "}")
    replace("startCloseCmd(0x00, 0);", '''try {
            write_vel2motor(0.0);
        } catch (const cereal::Exception &) {
            ROS_ERROR("JZD stop write failed");
        }
        startCloseCmd(0x01, 0);
        startCloseCmd(0x00, 0);''')
    replace("startCloseCmd(0x01, 0x01);", "if (!ros::ok() || tripped) return;\n\t\t\t\t\t\tstartCloseCmd(0x01, 0x01);")
    replace("closeSerialPort(&serial_port_0_stm32);\n\t\tcloseSerialPort(&serial_port_3_motor);",
            "closeSerialPort(&serial_port_3_motor);\n\t\tcloseSerialPort(&serial_port_0_stm32);")

    # Never copy or save platform calibration in the generated drive node.
    between("std::string cmd;", "scorpio_base::DeviceParamsConfig config;", '''if (!scorpio_race::read_offset(n, tmp_angle_offset)) {
            ROS_FATAL("Missing or invalid /motor/angle_offset");
            std::exit(2);
        }
        ''')
    between("void saveMotorConfig()", "int readAngularOffsetFromFile(")
    return code


if __name__ == "__main__":
    source, target = map(Path, sys.argv[1:])
    if source.resolve() == target.resolve() or target.is_symlink() or target.name != "instrumented.cpp":
        raise ValueError("仅允许输出到构建目录的 instrumented.cpp")
    target.write_text(instrument(source.read_bytes()))

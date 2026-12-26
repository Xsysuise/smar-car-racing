#pragma once
#include "delta.hpp"
#include "ownership.hpp"
#include <atomic>
#include <cstdlib>
#include <geometry_msgs/Vector3Stamped.h>
#include <ros/ros.h>

namespace scorpio_race {
inline bool on_master(int port) {
    const std::string uri = "http://127.0.0.1:" + std::to_string(port);
    return ros::master::getURI() == uri || ros::master::getURI() == uri + "/";
}

inline bool team_master() { return on_master(11321) || on_master(11342); }

inline bool read_mode(ros::NodeHandle &node, bool &static_test) {
    XmlRpc::XmlRpcValue value;
    if (!node.getParam("static_test", value) ||
        value.getType() != XmlRpc::XmlRpcValue::TypeBoolean) return false;
    static_test = static_cast<bool>(value);
    return static_test || on_master(11321);
}

inline bool read_offset(ros::NodeHandle &node, int &offset) {
    XmlRpc::XmlRpcValue value;
    if (!node.getParam("/motor/angle_offset", value) ||
        value.getType() != XmlRpc::XmlRpcValue::TypeInt) return false;
    offset = static_cast<int>(value);
    return offset >= -100 && offset <= 100; // scorpio_base/cfg/DeviceParams.cfg
}

inline bool valid_parameters(ros::NodeHandle &node) {
    XmlRpc::XmlRpcValue hall;
    int offset;
    return !ros::Time::isSimTime() && node.getParam("hall_encoder", hall) &&
        hall.getType() == XmlRpc::XmlRpcValue::TypeBoolean && !static_cast<bool>(hall) &&
        read_offset(node, offset);
}

class EncoderTap {
    Encoder counter_;
    ros::Publisher out_;
public:
    void init(ros::NodeHandle &node) {
        out_ = node.advertise<geometry_msgs::Vector3Stamped>("/fusion/raw/encoder", 32);
    }
    bool submit(const unsigned char *data, int length) {
        geometry_msgs::Vector3Stamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "rear_axle";
        const auto sample = counter_.read_callback(data, length, msg.header.stamp.toSec());
        msg.vector.x = sample.distance;
        msg.vector.y = sample.interval;
        msg.vector.z = sample.valid ? 1.0 : 0.0;
        out_.publish(msg);
        if (sample.valid) {
            ROS_INFO_ONCE("JZD encoder ready: delta=%.6f m dt=%.4f s",
                          sample.distance, sample.interval);
        }
        return sample.valid;
    }
};
}

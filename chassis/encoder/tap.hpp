#pragma once
#include "delta.hpp"
#include <geometry_msgs/Vector3Stamped.h>
#include <ros/ros.h>

namespace scorpio_race {
class EncoderTap {
    Encoder counter_;
    ros::Publisher out_;
public:
    void init(ros::NodeHandle &node) {
        out_ = node.advertise<geometry_msgs::Vector3Stamped>("/fusion/raw/encoder", 32);
    }
    void submit(const unsigned char *data, int length) {
        geometry_msgs::Vector3Stamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "rear_axle";
        const auto sample = counter_.read_callback(data, length, msg.header.stamp.toSec());
        msg.vector.x = sample.distance;
        msg.vector.y = sample.interval;
        msg.vector.z = sample.valid ? 1.0 : 0.0;
        out_.publish(msg);
    }
};
}

// use_grid_path is a construction-time setting in Noetic. Keep a second
// planner ready so that fallback does not rebuild or reconfigure move_base.
#include <global_planner/planner_core.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/String.h>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace scorpio_web_teleop {
class GlobalPlanner final : public nav_core::BaseGlobalPlanner {
    using Pose = geometry_msgs::PoseStamped;
    using Map = costmap_2d::Costmap2D;
    global_planner::GlobalPlanner gradient_, grid_;
    Map* map_ = nullptr;
    std::string frame_;
    ros::Publisher gradient_failure_, grid_failure_, result_;

    static void poseJson(std::ostream& out, const Pose& pose) {
        const auto& q = pose.pose.orientation;
        const double yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
        out << '[' << pose.pose.position.x << ',' << pose.pose.position.y << ',' << yaw << ']';
    }

public:
    void initialize(std::string name, costmap_2d::Costmap2DROS* cm) override {
        initialize(name, cm->getCostmap(), cm->getGlobalFrameID());
    }

    void initialize(std::string name, Map* cm, std::string frame) {
        if (map_) return;
        map_ = cm;
        frame_ = frame;
        ros::NodeHandle nh("~/" + name);
        nh.setParam("use_grid_path", false);
        nh.setParam("allow_unknown", false);
        const std::string fallback = name + "Grid";
        ros::NodeHandle alt("~/" + fallback);
        alt.setParam("use_grid_path", true);
        alt.setParam("allow_unknown", false);
        gradient_.initialize(name, cm, frame);
        grid_.initialize(fallback, cm, frame);
        gradient_failure_ = nh.advertise<nav_msgs::OccupancyGrid>("failures/gradient", 8);
        grid_failure_ = nh.advertise<nav_msgs::OccupancyGrid>("failures/grid", 8);
        result_ = nh.advertise<std_msgs::String>("failures/result", 8);
    }

    bool makePlan(const Pose& start, const Pose& goal, std::vector<Pose>& plan) override {
        // move_base already takes this recursive lock during normal planning.
        // Keep both attempts on the same map even for idle GetPlan probes.
        boost::unique_lock<Map::mutex_t> lock(*map_->getMutex());
        nav_msgs::OccupancyGrid raw;
        raw.header.frame_id = frame_;
        raw.info.map_load_time = raw.header.stamp = ros::Time::now();
        raw.info.width = map_->getSizeInCellsX();
        raw.info.height = map_->getSizeInCellsY();
        raw.info.resolution = map_->getResolution();
        raw.info.origin.position.x = map_->getOriginX();
        raw.info.origin.position.y = map_->getOriginY();
        raw.info.origin.orientation.w = 1;
        // Capture *before* GlobalPlanner clears the start cell and outlines
        // its borders. Private archive topics carry raw bytes, not % occupancy.
        raw.data.resize(raw.info.width * raw.info.height);
        std::memcpy(raw.data.data(), map_->getCharMap(), raw.data.size());
        plan.clear();
        if (gradient_.makePlan(start, goal, plan) && !plan.empty()) return true;
        plan.clear();
        const bool ok = grid_.makePlan(start, goal, plan) && !plan.empty();
        if (!ok) plan.clear();
        lock.unlock();

        gradient_failure_.publish(raw);
        if (!ok) grid_failure_.publish(raw);
        std::ostringstream out;
        out << std::setprecision(17) << "{\"stamp_ns\":" << raw.header.stamp.toNSec()
            << ",\"start\":";
        poseJson(out, start);
        out << ",\"goal\":";
        poseJson(out, goal);
        out << ",\"grid_success\":" << std::boolalpha << ok << '}';
        std_msgs::String message;
        message.data = out.str();
        result_.publish(message);
        ROS_WARN_STREAM("race-plan-fallback " << message.data);
        return ok;
    }
};
}  // namespace scorpio_web_teleop

PLUGINLIB_EXPORT_CLASS(scorpio_web_teleop::GlobalPlanner, nav_core::BaseGlobalPlanner)

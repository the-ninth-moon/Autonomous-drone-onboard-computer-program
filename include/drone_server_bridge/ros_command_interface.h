#ifndef DRONE_SERVER_BRIDGE_ROS_COMMAND_INTERFACE_H
#define DRONE_SERVER_BRIDGE_ROS_COMMAND_INTERFACE_H

#include <memory>
#include <string>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <vector>

#include "drone_server_bridge/flight_controller_base.h"

namespace drone_bridge {

class RosCommandInterface {
public:
    RosCommandInterface(ros::NodeHandle& private_nh,
                        std::shared_ptr<FlightControllerBase> controller);

private:
    void commandCallback(const std_msgs::String::ConstPtr& msg);

    std::string resolveStreamUrl(const std::vector<std::string>& tokens) const;

    ros::NodeHandle private_nh_;
    ros::NodeHandle global_nh_;
    ros::Subscriber command_sub_;

    std::shared_ptr<FlightControllerBase> controller_;

    std::string command_topic_;
    std::string default_stream_url_;
    int command_queue_size_;
};

}  // namespace drone_bridge

#endif  // DRONE_SERVER_BRIDGE_ROS_COMMAND_INTERFACE_H

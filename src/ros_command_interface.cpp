#include "drone_server_bridge/ros_command_interface.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <vector>

namespace {

std::string trim_copy(const std::string& input) {
    auto begin = input.begin();
    while (begin != input.end() && std::isspace(static_cast<unsigned char>(*begin))) {
        ++begin;
    }

    auto end = input.end();
    do {
        if (end == begin) {
            break;
        }
        --end;
    } while (std::isspace(static_cast<unsigned char>(*end)));

    if (begin == input.end()) {
        return std::string();
    }

    return std::string(begin, end + 1);
}

std::vector<std::string> split_tokens(const std::string& data) {
    std::istringstream iss(data);
    std::vector<std::string> tokens;
    std::string token;
    while (iss >> token) {
        tokens.push_back(token);
    }
    return tokens;
}

}  // namespace

namespace drone_bridge {

RosCommandInterface::RosCommandInterface(ros::NodeHandle& private_nh,
                                         std::shared_ptr<FlightControllerBase> controller)
    : private_nh_(private_nh),
      global_nh_(""),
      controller_(std::move(controller)) {
    if (!controller_) {
        ROS_WARN("RosCommandInterface constructed without a valid controller.");
        return;
    }

    command_topic_ = private_nh_.param<std::string>("command_topic", std::string("/drone/cmd"));
    default_stream_url_ = private_nh_.param<std::string>(
        "default_stream_url",
        private_nh_.param<std::string>("rtmp_url", std::string()));
    command_queue_size_ = private_nh_.param<int>("command_queue_size", 10);
    command_queue_size_ = std::max(command_queue_size_, 1);

    command_sub_ = global_nh_.subscribe(command_topic_, command_queue_size_,
                                        &RosCommandInterface::commandCallback, this);

    ROS_INFO("RosCommandInterface listening on %s", command_topic_.c_str());
}

void RosCommandInterface::commandCallback(const std_msgs::String::ConstPtr& msg) {
    if (!controller_) {
        ROS_WARN_THROTTLE(5.0, "RosCommandInterface received command but controller is null.");
        return;
    }

    const std::string raw_cmd = trim_copy(msg->data);
    if (raw_cmd.empty()) {
        ROS_DEBUG("RosCommandInterface received empty command; ignoring.");
        return;
    }

    const std::vector<std::string> tokens = split_tokens(raw_cmd);
    if (tokens.empty()) {
        return;
    }

    std::string action = tokens.front();
    std::transform(action.begin(), action.end(), action.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    bool handled = false;

    if (action == "start_stream") {
        const std::string url = resolveStreamUrl(tokens);
        if (url.empty()) {
            ROS_WARN("RosCommandInterface: start_stream requested but no RTMP URL provided or configured.");
        } else if (controller_->start_rtmp_live(url)) {
            ROS_INFO("RosCommandInterface: start_stream -> %s", url.c_str());
        } else {
            ROS_ERROR("RosCommandInterface: failed to start stream: %s", url.c_str());
        }
        handled = true;
    } else if (action == "stop_stream") {
        if (controller_->stop_rtmp_live()) {
            ROS_INFO("RosCommandInterface: stop_stream");
        } else {
            ROS_WARN("RosCommandInterface: stop_stream requested but controller rejected the command.");
        }
        handled = true;
    } else if (action == "takeoff") {
        controller_->takeoff();
        handled = true;
    } else if (action == "land") {
        controller_->land();
        handled = true;
    } else if (action == "confirm_land") {
        controller_->confirm_land();
        handled = true;
    } else if (action == "go_home") {
        controller_->go_home();
        handled = true;
    } else if (action == "cancel_go_home") {
        controller_->cancel_go_home();
        handled = true;
    } else if (action == "enable_ros_control") {
        controller_->set_ros_control_enabled(true);
        handled = true;
    } else if (action == "disable_ros_control") {
        controller_->set_ros_control_enabled(false);
        handled = true;
    }

    if (!handled) {
        ROS_WARN("RosCommandInterface: unknown command '%s'", raw_cmd.c_str());
    }
}

std::string RosCommandInterface::resolveStreamUrl(const std::vector<std::string>& tokens) const {
    if (tokens.size() > 1) {
        return tokens[1];
    }
    return default_stream_url_;
}

}  // namespace drone_bridge

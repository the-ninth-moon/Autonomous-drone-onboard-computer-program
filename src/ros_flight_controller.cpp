#include "drone_server_bridge/ros_flight_controller.h"

#include <cmath>
#include <cstdlib>

namespace drone_bridge {

RosFlightController::RosFlightController(const ros::NodeHandle& private_nh,
                                         const ros::NodeHandle& global_nh)
    : private_nh_(private_nh),
      global_nh_(global_nh) {
    ROS_INFO("[RosFlightController] Initialized (mock mode).");

    default_stream_url_ = private_nh_.param<std::string>(
        "default_stream_url",
        private_nh_.param<std::string>("rtmp_url", std::string()));

    origin_lat_ = private_nh_.param("mock_origin_lat", origin_lat_);
    origin_lon_ = private_nh_.param("mock_origin_lon", origin_lon_);

    current_state_.battery_percent = private_nh_.param("mock_battery_percent", 95);
    current_state_.battery_voltage = private_nh_.param("mock_battery_voltage", 24.5);
    current_state_.flight_state = private_nh_.param("mock_flight_state", 0);
    current_state_.ros_control_enabled = false;

    video_manager_ = std::make_shared<VideoStreamingManager>(private_nh_, global_nh_);
}

RosFlightController::~RosFlightController() {
    // 析构时会自动停止推流，因为 video_manager_ 是智能指针
}



bool RosFlightController::takeoff() {
    ROS_INFO("[CMD] Takeoff requested.");
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.flight_state = 1;
    current_state_.relative_height = 1.2;
    return true; 
}
bool RosFlightController::land() {
    ROS_INFO("[CMD] Land requested.");
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.flight_state = 3; 
    return true;
}
bool RosFlightController::confirm_land() {
    ROS_INFO("[CMD] Confirm Land requested.");
    return true;
}
bool RosFlightController::go_home() {
    ROS_INFO("[CMD] Go Home requested.");
    return true;
}
bool RosFlightController::cancel_go_home() {
    ROS_INFO("[CMD] Cancel Go Home requested.");
    return true;
}

void RosFlightController::set_velocity_control(float vx, float vy, float vz, float yaw_rate) {
    ROS_INFO_THROTTLE(0.1, "[CMD] Velocity: vx=%.2f, vy=%.2f, vz=%.2f, yaw=%.2f", vx, vy, vz, yaw_rate);
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.velocity_x = vx;
    current_state_.velocity_y = vy;
    current_state_.velocity_z = vz;
}

void RosFlightController::set_position_control(float x, float y, float z, float yaw) {
    ROS_INFO("[CMD] Position Control: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f", x, y, z, yaw);
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.target_pos_x = x;
    current_state_.target_pos_y = y;
    current_state_.target_pos_z = z;
}

void RosFlightController::set_origin_latlon(float lat, float lon) {
    ROS_INFO("[CMD] Set Origin: Lat=%.6f, Lon=%.6f", lat, lon);
    std::lock_guard<std::mutex> lock(state_mutex_);
    origin_lat_ = lat;
    origin_lon_ = lon;
}

void RosFlightController::set_target_enu(float x, float y, float z) {
    ROS_INFO("[CMD] Set ROS Target (ENU): x=%.2f, y=%.2f, z=%.2f", x, y, z);
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.target_pos_x = x;
    current_state_.target_pos_y = y;
    current_state_.target_pos_z = z;
}

void RosFlightController::set_target_latlon(float lat, float lon, float height) {
    ROS_INFO("[CMD] Set ROS Target (LatLon): Lat=%.6f, Lon=%.6f, H=%.2f", lat, lon, height);
}

bool RosFlightController::obtain_control() {
    ROS_INFO("[CMD] Obtain Joystick Control.");
    return true;
}

bool RosFlightController::release_control() {
    ROS_INFO("[CMD] Release Joystick Control.");
    return true;
}

void RosFlightController::set_ros_control_enabled(bool enabled) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.ros_control_enabled = enabled;
    ROS_INFO("[CMD] ROS Control: %s", enabled ? "ENABLED" : "DISABLED");
}

// ================= 直播功能 (代理调用) =================

bool RosFlightController::start_rtmp_live(const std::string& url) {
    // 所有的脏活累活都在 VideoStreamingManager 里
    if (video_manager_) {
        std::string resolved_url = url;
        if (resolved_url.empty()) {
            resolved_url = default_stream_url_;
        }
        if (resolved_url.empty()) {
            ROS_ERROR("[CMD] No RTMP URL available. Configure ~default_stream_url or pass argument.");
            return false;
        }
        return video_manager_->startStream(resolved_url);
    }
    return false;
}

bool RosFlightController::stop_rtmp_live() {
    if (video_manager_) {
        video_manager_->stopStream();
        return true;
    }
    return false;
}

// ======================================================

bool RosFlightController::gimbal_rotate(float pitch, float yaw, double time) {
    ROS_INFO("[CMD] Gimbal Rotate: Pitch=%.2f, Yaw=%.2f", pitch, yaw);
    return true;
}

bool RosFlightController::gimbal_reset() {
    ROS_INFO("[CMD] Gimbal Reset");
    return true;
}

bool RosFlightController::set_gimbal_mode(const std::string& mode) {
    ROS_INFO("[CMD] Set Gimbal Mode: %s", mode.c_str());
    return true;
}

void RosFlightController::set_swarm_type(int type) {
    ROS_INFO("[CMD] Set Swarm Type: %d", type);
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.swarm_type = type;
}

DroneState RosFlightController::get_state() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    double jitter = (rand() % 100 - 50) * 0.00000001;
    current_state_.latitude = origin_lat_ + jitter;
    current_state_.longitude = origin_lon_ + jitter;
    return current_state_;
}

void RosFlightController::update_simulated_state() {
}

} // namespace drone_bridge
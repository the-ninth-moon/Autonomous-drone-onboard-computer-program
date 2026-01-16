#ifndef DRONE_SERVER_BRIDGE_ROS_FLIGHT_CONTROLLER_H
#define DRONE_SERVER_BRIDGE_ROS_FLIGHT_CONTROLLER_H

#include "flight_controller_base.h"
#include "video_streaming_manager.h" // 引入新模块
#include <ros/ros.h>
#include <mutex>
#include <memory> // for std::shared_ptr

namespace drone_bridge {

class RosFlightController : public FlightControllerBase {
public:
    RosFlightController(const ros::NodeHandle& private_nh,
                        const ros::NodeHandle& global_nh);
    ~RosFlightController() override;

    // 覆盖基类方法
    bool takeoff() override;
    bool land() override;
    bool confirm_land() override;
    bool go_home() override;
    bool cancel_go_home() override;

    void set_velocity_control(float vx, float vy, float vz, float yaw_rate) override;
    void set_position_control(float x, float y, float z, float yaw) override;
    
    void set_origin_latlon(float lat, float lon) override;
    void set_target_enu(float x, float y, float z) override;
    void set_target_latlon(float lat, float lon, float height) override;

    bool obtain_control() override;
    bool release_control() override;
    void set_ros_control_enabled(bool enabled) override;

    // --- 直播相关 (现在通过代理调用 VideoManager) ---
    bool start_rtmp_live(const std::string& url) override;
    bool stop_rtmp_live() override;

    bool gimbal_rotate(float pitch, float yaw, double time = 0.5) override;
    bool gimbal_reset() override;
    bool set_gimbal_mode(const std::string& mode) override;

    void set_swarm_type(int type) override;

    DroneState get_state() override;

    void update_simulated_state();

private:
    ros::NodeHandle private_nh_;
    ros::NodeHandle global_nh_;
    DroneState current_state_;
    std::mutex state_mutex_;
    
    double origin_lat_ = 22.5431; 
    double origin_lon_ = 114.0579;

    // 使用智能指针管理视频流模块
    std::shared_ptr<VideoStreamingManager> video_manager_;

    std::string default_stream_url_;
};

} // namespace drone_bridge

#endif
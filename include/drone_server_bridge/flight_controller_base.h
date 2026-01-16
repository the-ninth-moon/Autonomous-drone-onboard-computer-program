#ifndef DRONE_SERVER_BRIDGE_FLIGHT_CONTROLLER_BASE_H
#define DRONE_SERVER_BRIDGE_FLIGHT_CONTROLLER_BASE_H

#include <string>

namespace drone_bridge {

// 定义无人机状态结构体，用于回传给 UDP 服务器
struct DroneState {
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;       // GPS 高度 (MSL)
    double relative_height = 0.0; // 相对起飞点高度
    float velocity_x = 0.0;
    float velocity_y = 0.0;
    float velocity_z = 0.0;
    
    // 姿态 (四元数)
    float q0 = 1.0, q1 = 0.0, q2 = 0.0, q3 = 0.0;
    
    int battery_percent = 0;
    float battery_voltage = 0.0;
    
    // 0: 地面, 1: 起飞中, 2: 空中, 3: 降落中 (简化版)
    int flight_state = 0; 

    // 新增状态字段 (适配 server.cpp 的扩展)
    bool ros_control_enabled = false;
    double target_pos_x = 0.0;
    double target_pos_y = 0.0;
    double target_pos_z = 0.0;
    int swarm_type = 0;
};

class FlightControllerBase {
public:
    virtual ~FlightControllerBase() {}

    // --- 基础控制命令 ---
    virtual bool takeoff() = 0;
    virtual bool land() = 0;
    virtual bool confirm_land() = 0;
    virtual bool go_home() = 0;
    virtual bool cancel_go_home() = 0;
    
    // --- 摇杆控制 (Velocity Control) ---
    // x, y, z 为速度 (m/s), yaw 为角速度
    virtual void set_velocity_control(float vx, float vy, float vz, float yaw_rate) = 0;

    // --- 位置控制 (Position Control) ---
    virtual void set_position_control(float x, float y, float z, float yaw) = 0;

    // --- 导航与原点 ---
    virtual void set_origin_latlon(float lat, float lon) = 0;
    // 设置 ROS 局部坐标系目标 (ENU)
    virtual void set_target_enu(float x, float y, float z) = 0;
    // 设置经纬度目标
    virtual void set_target_latlon(float lat, float lon, float height) = 0;

    // --- 控制权管理 ---
    virtual bool obtain_control() = 0;  // 获取控制权
    virtual bool release_control() = 0; // 释放控制权
    virtual void set_ros_control_enabled(bool enabled) = 0; // ROS 模式开关

    // --- 载荷 (RTMP & Gimbal) ---
    virtual bool start_rtmp_live(const std::string& url) = 0;
    virtual bool stop_rtmp_live() = 0;
    
    // pitch, yaw 单位为度, time 为运动时间
    virtual bool gimbal_rotate(float pitch, float yaw, double time = 0.5) = 0;
    virtual bool gimbal_reset() = 0;
    virtual bool set_gimbal_mode(const std::string& mode) = 0;

    // --- 其他 ---
    virtual void set_swarm_type(int type) = 0;

    // --- 数据获取 ---
    virtual DroneState get_state() = 0;
};

} // namespace drone_bridge

#endif // DRONE_SERVER_BRIDGE_FLIGHT_CONTROLLER_BASE_H
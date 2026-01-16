#include <algorithm>
#include <cctype>
#include <ros/ros.h>

#include "drone_server_bridge/px4_flight_controller.h"
#include "drone_server_bridge/ros_command_interface.h"
#include "drone_server_bridge/ros_flight_controller.h"
#include "drone_server_bridge/udp_manager.h"

// 配置默认参数
const std::string DEFAULT_SERVER_HOST = "101.132.172.117";
const int DEFAULT_SERVER_PORT = 8081;
const std::string DEFAULT_CLIENT_ID = "airsim_sim_px4";

int main(int argc, char** argv) {
    ros::init(argc, argv, "drone_bridge_node");
    ros::NodeHandle private_nh("~");
    ros::NodeHandle global_nh;

    // 1. 获取参数 (支持从 launch 文件或命令行传入)
    std::string server_ip;
    int server_port = DEFAULT_SERVER_PORT;
    std::string client_id;

    private_nh.param<std::string>("server_ip", server_ip, DEFAULT_SERVER_HOST);
    private_nh.param<int>("server_port", server_port, DEFAULT_SERVER_PORT);
    private_nh.param<std::string>("client_id", client_id, DEFAULT_CLIENT_ID);

    int udp_port = server_port;
    private_nh.param<int>("udp_port", udp_port, server_port);
    server_port = udp_port;

    std::string flight_mode = private_nh.param<std::string>("flight_mode", std::string("px4"));
    std::string flight_mode_lower = flight_mode;
    std::transform(flight_mode_lower.begin(), flight_mode_lower.end(), flight_mode_lower.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    // 2. 实例化飞控 (模拟版)
    // 使用 shared_ptr 方便在 UDP Manager 中持有
    std::shared_ptr<drone_bridge::FlightControllerBase> flight_controller;

    if (flight_mode_lower == "px4" || flight_mode_lower == "px4_sim" || flight_mode_lower == "px4-sim") {
        ROS_INFO("[Main] Using PX4 simulation flight controller mode.");
        flight_controller = std::make_shared<drone_bridge::Px4FlightController>(private_nh, global_nh);
    } else {
        if (flight_mode_lower != "mock" && flight_mode_lower != "print") {
            ROS_WARN("[Main] Unknown flight_mode '%s'. Falling back to mock controller.", flight_mode.c_str());
        }
        flight_controller = std::make_shared<drone_bridge::RosFlightController>(private_nh, global_nh);
    }

    // 2.1 ROS 指令接口订阅本地命令话题
    drone_bridge::RosCommandInterface command_interface(private_nh, flight_controller);

    // 3. 实例化 UDP 管理器
    drone_bridge::UdpManager udp_manager(server_ip, server_port, client_id, flight_controller);

    if (!udp_manager.start()) {
        ROS_ERROR("Failed to start UDP Manager. Exiting.");
        return -1;
    }

    // 4. 主循环 (负责定时发送状态)
    ros::Rate rate_telemetry(10); // 10Hz 发送遥测
    
    int loop_count = 0;

    while (ros::ok()) {
        // 发送高频遥测 (10Hz)
        udp_manager.send_telemetry();

        // 发送低频电池数据 (0.5Hz, 每20次循环发一次)
        if (loop_count % 20 == 0) {
            udp_manager.send_battery();
        }

        loop_count++;
        ros::spinOnce();
        rate_telemetry.sleep();
    }

    udp_manager.stop();
    return 0;
}
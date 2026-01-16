#include "drone_server_bridge/udp_manager.h"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <iostream>
#include <cstring>
#include <algorithm> // for std::remove_if
#include <cmath>
#include <ros/ros.h>

using json = nlohmann::json;

namespace drone_bridge {

UdpManager::UdpManager(const std::string& server_ip, int server_port, 
                       const std::string& client_id,
                       std::shared_ptr<FlightControllerBase> controller)
    : server_ip_(server_ip), server_port_(server_port), 
      client_id_(client_id), controller_(controller), running_(false) {
}

UdpManager::~UdpManager() {
    stop();
}

bool UdpManager::start() {
    if (running_) return true;

    // 1. 创建 Socket
    socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd_ < 0) {
        ROS_ERROR("Failed to create UDP socket: %s", strerror(errno));
        return false;
    }

    // 2. 配置服务器地址
    memset(&server_addr_, 0, sizeof(server_addr_));
    server_addr_.sin_family = AF_INET;
    server_addr_.sin_port = htons(server_port_);
    if (inet_pton(AF_INET, server_ip_.c_str(), &server_addr_.sin_addr) <= 0) {
        ROS_ERROR("Invalid Server IP: %s", server_ip_.c_str());
        close(socket_fd_);
        return false;
    }

    // 3. 设置接收超时 (避免线程卡死)
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    running_ = true;
    recv_thread_ = std::thread(&UdpManager::receive_loop, this);
    
    ROS_INFO("UDP Client started. Connecting to %s:%d", server_ip_.c_str(), server_port_);
    return true;
}

void UdpManager::stop() {
    running_ = false;
    if (recv_thread_.joinable()) {
        recv_thread_.join();
    }
    if (socket_fd_ >= 0) {
        close(socket_fd_);
        socket_fd_ = -1;
    }
}

void UdpManager::receive_loop() {
    char buffer[4096];
    while (running_ && ros::ok()) {
        ssize_t len = recvfrom(socket_fd_, buffer, sizeof(buffer)-1, 0, nullptr, nullptr);
        if (len > 0) {
            buffer[len] = '\0';
            std::string msg(buffer);
            handle_message(msg);
        }
    }
}

void UdpManager::handle_message(const std::string& msg) {
    try {
        // 尝试解析为 JSON
        json j = json::parse(msg);

        // 1. 处理 ACK 回复 (告知服务器已收到)
        if (j.contains("command_id")) {
            int cmd_id = j["command_id"];
            json ack = {
                {"type", "ack"},
                {"command_id", cmd_id},
                {"client_id", client_id_}
            };
            send_bytes(ack.dump());
        }

        // 2. 忽略心跳
        if (j.contains("type") && j["type"] == "heartbeat") {
            return;
        }

        // 3. 处理指令
        process_json_command(j);

    } catch (json::parse_error& e) {
        // 解析失败，尝试当作纯文本处理
        process_text_command(msg);
    }
}

void UdpManager::process_json_command(const json& j) {
    std::string cmd;
    if (j.contains("command")) {
        cmd = j["command"];
    } else if (j.contains("type")) {
        cmd = j["type"];
    }

    // 处理 "text" 类型包装的指令
    if (cmd == "text" && j.contains("data")) {
        process_text_command(j["data"]);
        return;
    }

    // --- 摇杆控制 (Stick) ---
    if (cmd == "vstick" || cmd == "vstick_advance_v") {
        if (j.contains("data")) {
            auto d = j["data"];
            float lx = d.value("left_stick_x", 0.0f);
            float ly = d.value("left_stick_y", 0.0f);
            float rx = d.value("right_stick_x", 0.0f);
            float ry = d.value("right_stick_y", 0.0f);
            // 服务器协议: 左摇杆用于平移, 右摇杆用于高度/偏航
            controller_->set_velocity_control(
                ly,                // forward/back
                lx,                // left/right
                -ry,               // up/down (positive up)
                rx);               // yaw rate
        }
    }
    // --- 位置摇杆 (Position Stick) ---
    else if (cmd == "vstick_advance_p") {
         if (j.contains("data")) {
            auto d = j["data"];
            float x = d.value("left_stick_x", 0.0f);
            float y = d.value("left_stick_y", 0.0f);
            float yaw = d.value("right_stick_x", 0.0f);
            float z = d.value("right_stick_y", 0.0f);
            controller_->set_position_control(x, y, z, yaw);
         }
    }
    // --- 位置控制 (Direct) ---
    else if (cmd == "position_control" || cmd == "position_control") { // Handle potential duplicate or type match
        float x = j.value("x", 0.0f);
        float y = j.value("y", 0.0f);
        float z = j.value("z", 0.0f);
        float yaw = j.value("yaw", 0.0f);
        controller_->set_position_control(x, y, z, yaw);
    }
    // --- 设置原点 ---
    else if (cmd == "set_ros_origin") {
        float lat = j.value("lat", 0.0f);
        float lon = j.value("lon", 0.0f);
        controller_->set_origin_latlon(lat, lon);
    }
    // --- 设置 ROS 目标点 (LatLon) ---
    else if (cmd == "set_ros_target_latlon") {
        float lat = j.value("lat", 0.0f);
        float lon = j.value("lon", 0.0f);
        float h = j.value("height", 0.0f);
        controller_->set_target_latlon(lat, lon, h);
    }
    // --- 设置 ROS 目标点 (ENU) ---
    else if (cmd == "set_ros_target") {
        float x = j.value("x", 0.0f);
        float y = j.value("y", 0.0f);
        float z = j.value("z", 0.0f);
        controller_->set_target_enu(x, y, z);
    }
    // --- 设置 Swarm ID ---
    else if (cmd == "set_swarm_type") {
        int val = j.value("value", 0);
        controller_->set_swarm_type(val);
    }
}

void UdpManager::process_text_command(const std::string& cmd_in) {
    std::string cmd = cmd_in;
    
    // 1. 基础命令
    if (cmd == "takeoff") controller_->takeoff();
    else if (cmd == "land") controller_->land();
    else if (cmd == "confirm_land") controller_->confirm_land();
    else if (cmd == "go_home") controller_->go_home();
    else if (cmd == "cancel_go_home") controller_->cancel_go_home();
    else if (cmd == "enable_vstick") controller_->obtain_control();
    else if (cmd == "disable_vstick") controller_->release_control();
    
    // 2. ROS 控制开关
    else if (cmd == "enable_ros_control") controller_->set_ros_control_enabled(true);
    else if (cmd == "disable_ros_control") controller_->set_ros_control_enabled(false);
    
    // 3. 高级模式 (仅记录日志，消除警告)
    else if (cmd == "enable_vstick_advanced_mode") {
        ROS_INFO("Advanced VStick Mode Enabled (Handled)");
    }
    else if (cmd == "disable_vstick_advanced_mode") {
        ROS_INFO("Advanced VStick Mode Disabled (Handled)");
    }

    // 4. 直播命令 (Parsing string prefix)
    else if (cmd.find("start_rtmp_live ") == 0) {
        std::string url = cmd.substr(16); // len("start_rtmp_live ") = 16
        controller_->start_rtmp_live(url);
    }
    else if (cmd == "stop_rtmp_live") {
        controller_->stop_rtmp_live();
    }

    // 5. 云台命令 (Gimbal)
    else if (cmd == "psdk_gimbal_reset") {
        controller_->gimbal_reset();
    }
    else if (cmd.find("psdk_gimbal_mode:") == 0) {
        std::string mode = cmd.substr(19); // len("psdk_gimbal_mode:") = 19
        controller_->set_gimbal_mode(mode);
    }
    else if (cmd.find("psdk_gimbal_rotate:") == 0) {
        // 格式: "psdk_gimbal_rotate:pitch_val,yaw_val"
        std::string val_str = cmd.substr(21); // len("psdk_gimbal_rotate:") = 21
        try {
            // 移除空格和不可见字符
            val_str.erase(std::remove_if(val_str.begin(), val_str.end(), 
                [](unsigned char c) { return std::isspace(c); }), val_str.end());
            
            size_t comma_pos = val_str.find(",");
            if (comma_pos != std::string::npos) {
                float pitch = std::stof(val_str.substr(0, comma_pos));
                float yaw = std::stof(val_str.substr(comma_pos + 1));
                controller_->gimbal_rotate(pitch, yaw);
            }
        } catch (...) {
            ROS_ERROR("Failed to parse gimbal rotation: %s", val_str.c_str());
        }
    }
    else {
        ROS_WARN("Unknown Text Command: %s", cmd.c_str());
    }
}

void UdpManager::send_telemetry() {
    DroneState s = controller_->get_state();

    json payload = {
        {"client_id", client_id_},
        {"data_type", "telemetry"},
        {"data", {
            {"latitude", s.latitude},
            {"longtitude", s.longitude}, // 保持原始协议的拼写错误
            {"altitude", s.altitude},
            {"height", s.relative_height},
            {"velocity", {{"x", s.velocity_x}, {"y", s.velocity_y}, {"z", s.velocity_z}}},
            {"flystate", s.flight_state},
            {"quaternion", {{"w", s.q0}, {"x", s.q1}, {"y", s.q2}, {"z", s.q3}}},
            {"speed", std::sqrt(s.velocity_x*s.velocity_x + s.velocity_y*s.velocity_y)},
            
            // 补充字段
            {"ros_enabled", s.ros_control_enabled},
            {"ros_xyz", {{"x", s.target_pos_x}, {"y", s.target_pos_y}, {"z", s.target_pos_z}}},
            {"swarm_type", s.swarm_type}
        }}
    };

    send_bytes(payload.dump());
}

void UdpManager::send_battery() {
    DroneState s = controller_->get_state();
    
    json payload = {
        {"client_id", client_id_},
        {"data_type", "battery"},
        {"data", {
            {"batteries", json::array({
                {
                    {"percent", s.battery_percent},
                    {"voltage", s.battery_voltage},
                    {"connected", true}
                }
            })}
        }}
    };
    send_bytes(payload.dump());
}

bool UdpManager::send_bytes(const std::string& data) {
    if (socket_fd_ < 0) return false;
    ssize_t sent = sendto(socket_fd_, data.c_str(), data.length(), 0,
                          (struct sockaddr*)&server_addr_, sizeof(server_addr_));
    return sent == (ssize_t)data.length();
}

} // namespace drone_bridge
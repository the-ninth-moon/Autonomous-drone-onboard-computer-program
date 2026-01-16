#ifndef DRONE_SERVER_BRIDGE_UDP_MANAGER_H
#define DRONE_SERVER_BRIDGE_UDP_MANAGER_H

#include <string>
#include <thread>
#include <atomic>
#include <netinet/in.h>
#include <memory>
#include "flight_controller_base.h"
#include "json.hpp" // 确保 include 目录下有此文件

namespace drone_bridge {

class UdpManager {
public:
    UdpManager(const std::string& server_ip, int server_port, 
               const std::string& client_id,
               std::shared_ptr<FlightControllerBase> controller);
    ~UdpManager();

    // 启动接收线程
    bool start();
    // 停止线程
    void stop();
    
    // 发送遥测数据 (在主循环中调用)
    void send_telemetry();
    // 发送电池数据 (低频调用)
    void send_battery();

private:
    // UDP 接收循环
    void receive_loop();
    // 处理接收到的单条消息
    void handle_message(const std::string& msg);
    // 处理 JSON 命令
    void process_json_command(const nlohmann::json& j);
    // 处理文本命令
    void process_text_command(const std::string& cmd);
    // 发送 UDP 数据
    bool send_bytes(const std::string& data);

    std::string server_ip_;
    int server_port_;
    std::string client_id_;
    
    int socket_fd_ = -1;
    struct sockaddr_in server_addr_;
    
    std::atomic<bool> running_;
    std::thread recv_thread_;

    // 持有飞控接口的指针
    std::shared_ptr<FlightControllerBase> controller_;
};

} // namespace drone_bridge

#endif
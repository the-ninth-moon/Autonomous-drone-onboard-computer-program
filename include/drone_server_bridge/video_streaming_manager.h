#ifndef DRONE_SERVER_BRIDGE_VIDEO_STREAMING_MANAGER_H
#define DRONE_SERVER_BRIDGE_VIDEO_STREAMING_MANAGER_H

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <mutex>
#include <atomic>

namespace drone_bridge {

class VideoStreamingManager {
public:
    // 构造函数需要 NodeHandle 来初始化 image_transport
    VideoStreamingManager(const ros::NodeHandle& private_nh,
                          const ros::NodeHandle& global_nh);
    ~VideoStreamingManager();

    /**
     * @brief 开始 RTMP 推流
     * @param rtmp_url 推流地址 (例如 rtmp://192.168.1.100:1935/live/stream)
     * @return 成功返回 true
     */
    bool startStream(const std::string& rtmp_url);

    /**
     * @brief 停止推流并释放资源 (CPU降回低功耗)
     */
    void stopStream();

    /**
     * @brief 检查当前是否正在推流
     */
    bool isStreaming() const;

private:
    void loadParameters();
    std::string buildPipeline(const std::string& rtmp_url) const;

    // ROS 图像回调
    void imageCallback(const sensor_msgs::ImageConstPtr& msg);

    ros::NodeHandle private_nh_;
    ros::NodeHandle global_nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    
    cv::VideoWriter video_writer_;
    std::string current_rtmp_url_;
    
    std::atomic<bool> is_streaming_;
    std::mutex writer_mutex_; // 保护 video_writer_ 的线程安全

    std::string camera_topic_;
    int video_bitrate_ = 2000000;
    int gop_size_ = 30;
    bool use_hw_encoder_ = false;
    std::string pipeline_template_;
    int stream_fps_ = 30;
};

} // namespace drone_bridge

#endif
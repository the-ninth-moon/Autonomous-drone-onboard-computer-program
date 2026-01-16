#include "drone_server_bridge/video_streaming_manager.h"

#include <algorithm>
#include <sstream>

namespace drone_bridge {

VideoStreamingManager::VideoStreamingManager(const ros::NodeHandle& private_nh,
                                             const ros::NodeHandle& global_nh)
    : private_nh_(private_nh),
      global_nh_(global_nh),
      it_(global_nh_),
      is_streaming_(false) {
    loadParameters();
}

VideoStreamingManager::~VideoStreamingManager() {
    stopStream();
}

bool VideoStreamingManager::startStream(const std::string& rtmp_url) {
    loadParameters();

    std::string resolved_url = rtmp_url;
    if (resolved_url.empty()) {
        resolved_url = private_nh_.param<std::string>("rtmp_url", std::string());
    }
    if (resolved_url.empty()) {
        ROS_ERROR("[Video] No RTMP URL provided. Set ~rtmp_url or pass an explicit url.");
        return false;
    }

    if (is_streaming_) {
        ROS_WARN("[Video] Stream already running. Stopping first to restart.");
        stopStream();
    }

    std::lock_guard<std::mutex> lock(writer_mutex_);

    ROS_INFO("[Video] Initializing RTMP stream to: %s", resolved_url.c_str());
    current_rtmp_url_ = resolved_url;

    if (camera_topic_.empty()) {
        ROS_ERROR("[Video] camera_topic parameter is empty; aborting stream start.");
        return false;
    }

    // 订阅图像话题。Queue size设为1以保证最低延迟，丢弃旧帧。
    image_sub_ = it_.subscribe(camera_topic_, 1, &VideoStreamingManager::imageCallback, this);

    is_streaming_ = true;
    return true;
}

void VideoStreamingManager::stopStream() {
    // 1. 先停止订阅，切断数据源，这会立即停止 imageCallback 的触发
    // 这是降低 CPU 占用的关键步骤
    image_sub_.shutdown();
    
    std::lock_guard<std::mutex> lock(writer_mutex_);
    is_streaming_ = false;

    // 2. 释放 OpenCV 写入器
    if (video_writer_.isOpened()) {
        video_writer_.release();
        ROS_INFO("[Video] VideoWriter released. CPU resources freed.");
    }
}

bool VideoStreamingManager::isStreaming() const {
    return is_streaming_;
}

void VideoStreamingManager::imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    if (!is_streaming_) return;

    // 使用 try-catch 防止 cv_bridge 异常导致节点崩溃
    try {
        // 1. 零拷贝转换为 OpenCV 格式 (BGR8)
        cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;

        std::lock_guard<std::mutex> lock(writer_mutex_);
        
        // 2. 延迟初始化：等到收到第一帧才知道图像尺寸，再打开 Writer
        if (!video_writer_.isOpened()) {
            int width = frame.cols;
            int height = frame.rows;
            const std::string pipeline = buildPipeline(current_rtmp_url_);

            ROS_INFO("[Video] Opening GStreamer pipeline: %s", pipeline.c_str());
            
            video_writer_.open(pipeline, cv::CAP_GSTREAMER, 0, stream_fps_, cv::Size(width, height), true);

            if (!video_writer_.isOpened()) {
                ROS_ERROR("[Video] Failed to open VideoWriter! Check if GStreamer plugins are installed.");
                // 既然推流失败，就自动停止订阅，防止浪费CPU
                image_sub_.shutdown();
                is_streaming_ = false;
                return;
            }
        }

        // 3. 写入帧 (推流)
        if (video_writer_.isOpened()) {
            video_writer_.write(frame);
        }

    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("[Video] cv_bridge exception: %s", e.what());
    }
}

void VideoStreamingManager::loadParameters() {
    camera_topic_ = private_nh_.param<std::string>("camera_topic", std::string("/camera_node/image_raw"));
    video_bitrate_ = private_nh_.param("video_bitrate", 2000000);
    gop_size_ = std::max(1, private_nh_.param("gop_size", 30));
    use_hw_encoder_ = private_nh_.param("use_hw_encoder", false);
    pipeline_template_ = private_nh_.param<std::string>("gstreamer_pipeline", std::string());
    stream_fps_ = std::max(1, private_nh_.param("stream_fps", 30));
}

std::string VideoStreamingManager::buildPipeline(const std::string& rtmp_url) const {
    if (!pipeline_template_.empty()) {
        std::string pipeline = pipeline_template_;
        const std::string token = "{RTMP_URL}";
        size_t pos = pipeline.find(token);
        if (pos != std::string::npos) {
            pipeline.replace(pos, token.size(), rtmp_url);
        }
        return pipeline;
    }

    std::ostringstream pipeline;
    pipeline << "appsrc ! videoconvert ! ";

    if (use_hw_encoder_) {
        pipeline << "video/x-raw,format=I420 ! v4l2h264enc extra-controls=\"controls,video_bitrate="
                 << video_bitrate_
                 << ",video_gop_size=" << gop_size_
                 << "\" ! video/x-h264,profile=high ! h264parse ! ";
    } else {
        const int bitrate_kbps = std::max(100, video_bitrate_ / 1000);
        pipeline << "x264enc tune=zerolatency bitrate=" << bitrate_kbps
                 << " key-int-max=" << gop_size_
                 << " ! video/x-h264,profile=high ! h264parse ! ";
    }

    pipeline << "flvmux streamable=true ! rtmpsink location=\"" << rtmp_url << " live=1\"";
    return pipeline.str();
}

} // namespace drone_bridge
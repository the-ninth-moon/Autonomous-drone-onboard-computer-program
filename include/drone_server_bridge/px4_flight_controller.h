#ifndef DRONE_SERVER_BRIDGE_PX4_FLIGHT_CONTROLLER_H
#define DRONE_SERVER_BRIDGE_PX4_FLIGHT_CONTROLLER_H

#include "flight_controller_base.h"

#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/offboard/offboard.h>
#include <mavsdk/plugins/param/param.h>
#include <mavsdk/plugins/telemetry/telemetry.h>
#include <ros/ros.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace drone_bridge {

class Px4FlightController : public FlightControllerBase {
public:
    Px4FlightController(const ros::NodeHandle& private_nh,
                        const ros::NodeHandle& global_nh);
    ~Px4FlightController() override;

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

    bool start_rtmp_live(const std::string& url) override;
    bool stop_rtmp_live() override;

    bool gimbal_rotate(float pitch, float yaw, double time = 0.5) override;
    bool gimbal_reset() override;
    bool set_gimbal_mode(const std::string& mode) override;

    void set_swarm_type(int type) override;

    DroneState get_state() override;

private:
    enum class ControlMode { NONE, VELOCITY, POSITION };

    struct VelocityCommand {
        float vx = 0.0f;
        float vy = 0.0f;
        float vz = 0.0f;
        float yaw_rate = 0.0f;
    };

    struct PositionCommand {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float yaw = 0.0f;
    };

    void connectionWorker();
    void setpointWorker();
    void configureFailsafeParameters();
    void setupTelemetrySubscriptions();
    void ensureOffboardStarted();
    void stopOffboard();
    bool ensureConnected(const std::string& action_desc = std::string()) const;
    void updateFlightState(mavsdk::Telemetry::LandedState state);
    void warmupOffboardStream();

    ros::NodeHandle private_nh_;
    ros::NodeHandle global_nh_;

    mavsdk::Mavsdk mavsdk_;
    std::shared_ptr<mavsdk::System> system_;
    std::unique_ptr<mavsdk::Action> action_;
    std::unique_ptr<mavsdk::Offboard> offboard_;
    std::unique_ptr<mavsdk::Telemetry> telemetry_;
    std::unique_ptr<mavsdk::Param> param_;
    mavsdk::Telemetry::PositionHandle position_handle_{};
    mavsdk::Telemetry::PositionVelocityNedHandle position_velocity_handle_{};
    mavsdk::Telemetry::VelocityNedHandle velocity_ned_handle_{};
    mavsdk::Telemetry::AttitudeQuaternionHandle attitude_handle_{};
    mavsdk::Telemetry::BatteryHandle battery_handle_{};
    mavsdk::Telemetry::LandedStateHandle landed_handle_{};

    std::string connection_url_;
    mutable std::mutex state_mutex_;
    DroneState current_state_;

    ControlMode control_mode_ = ControlMode::NONE;
    VelocityCommand last_velocity_cmd_;
    PositionCommand last_position_cmd_;

    mutable std::mutex command_mutex_;

    std::atomic<bool> running_{true};
    std::atomic<bool> connection_ready_{false};
    std::atomic<bool> offboard_running_{false};

    std::thread connection_thread_;
    std::thread setpoint_thread_;

    double takeoff_altitude_ = 2.5;
    double setpoint_rate_hz_ = 20.0;
    double offboard_warmup_duration_ = 0.5;
    double auto_enable_retry_interval_ = 0.5;
    ros::Time last_offboard_attempt_;
};

}  // namespace drone_bridge

#endif  // DRONE_SERVER_BRIDGE_PX4_FLIGHT_CONTROLLER_H

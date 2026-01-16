#include "drone_server_bridge/px4_flight_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <sstream>
#include <thread>
#include <utility>

namespace drone_bridge {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinTakeoffAltitude = 0.5;
constexpr double kMaxTakeoffAltitude = 100.0;
constexpr double kRadToDeg = 180.0 / kPi;

template <typename T>
std::string toString(const T& value) {
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

double clampAltitude(double value) {
    if (value < kMinTakeoffAltitude) {
        return kMinTakeoffAltitude;
    }
    if (value > kMaxTakeoffAltitude) {
        return kMaxTakeoffAltitude;
    }
    return value;
}

double radiansToDegrees(double value) {
    return value * kRadToDeg;
}

}  // namespace

Px4FlightController::Px4FlightController(const ros::NodeHandle& private_nh,
                                         const ros::NodeHandle& global_nh)
    : private_nh_(private_nh),
    global_nh_(global_nh),
    mavsdk_(mavsdk::Mavsdk::Configuration(mavsdk::ComponentType::CompanionComputer)) {
    takeoff_altitude_ = clampAltitude(private_nh_.param("takeoff_altitude", 2.5));
    setpoint_rate_hz_ = std::max(2.0, private_nh_.param("setpoint_rate", 20.0));
    offboard_warmup_duration_ = std::max(0.0, private_nh_.param("offboard_warmup_duration", 0.5));
    connection_url_ = private_nh_.param<std::string>("connection_url", std::string("udp://:14540"));

    ROS_INFO("[Px4FlightController] Connecting via MAVSDK at %s", connection_url_.c_str());

    connection_thread_ = std::thread(&Px4FlightController::connectionWorker, this);
    setpoint_thread_ = std::thread(&Px4FlightController::setpointWorker, this);
}

Px4FlightController::~Px4FlightController() {
    running_.store(false);
    try {
        if (setpoint_thread_.joinable()) {
            setpoint_thread_.join();
        }
        if (connection_thread_.joinable()) {
            connection_thread_.join();
        }
    } catch (...) {
    }

    stopOffboard();
}

bool Px4FlightController::takeoff() {
    if (!ensureConnected("takeoff")) {
        return false;
    }

    ROS_INFO("[PX4 CMD] Takeoff requested to %.2f m", takeoff_altitude_);
    const auto arm_result = action_->arm();
    if (arm_result != mavsdk::Action::Result::Success &&
        arm_result != mavsdk::Action::Result::CommandDenied)
    {
        ROS_ERROR("[PX4 CMD] Arm failed: %s", toString(arm_result).c_str());
        return false;
    }

    const auto takeoff_result = action_->takeoff();
    if (takeoff_result != mavsdk::Action::Result::Success) {
        ROS_ERROR("[PX4 CMD] Takeoff failed: %s", toString(takeoff_result).c_str());
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.flight_state = 1;
        current_state_.target_pos_z = takeoff_altitude_;
    }
    return true;
}

bool Px4FlightController::land() {
    if (!ensureConnected("land")) {
        return false;
    }
    ROS_INFO("[PX4 CMD] Land requested");
    const auto result = action_->land();
    if (result != mavsdk::Action::Result::Success) {
        ROS_ERROR("[PX4 CMD] Land failed: %s", toString(result).c_str());
        return false;
    }
    return true;
}

bool Px4FlightController::confirm_land() {
    ROS_INFO("[PX4 CMD] Confirm land (no-op)");
    return true;
}

bool Px4FlightController::go_home() {
    if (!ensureConnected("return to launch")) {
        return false;
    }
    ROS_INFO("[PX4 CMD] Return to Launch requested");
    const auto result = action_->return_to_launch();
    if (result != mavsdk::Action::Result::Success) {
        ROS_ERROR("[PX4 CMD] RTL failed: %s", toString(result).c_str());
        return false;
    }
    return true;
}

bool Px4FlightController::cancel_go_home() {
    if (!ensureConnected("cancel RTL")) {
        return false;
    }
    ROS_INFO("[PX4 CMD] Cancel RTL requested (switch to offboard)");
    ensureOffboardStarted();
    return true;
}

void Px4FlightController::set_velocity_control(float vx, float vy, float vz, float yaw_rate) {
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_velocity_cmd_.vx = vx;
        last_velocity_cmd_.vy = vy;
        last_velocity_cmd_.vz = vz;
        last_velocity_cmd_.yaw_rate = yaw_rate;
        control_mode_ = ControlMode::VELOCITY;
    }

    ensureOffboardStarted();
    ROS_INFO_THROTTLE(0.2, "[PX4 CMD] Velocity SP: vx=%.2f, vy=%.2f, vz=%.2f, yaw=%.2f",
                      vx, vy, vz, yaw_rate);
}

void Px4FlightController::set_position_control(float x, float y, float z, float yaw) {
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_position_cmd_.x = x;
        last_position_cmd_.y = y;
        last_position_cmd_.z = z;
        last_position_cmd_.yaw = yaw;
        control_mode_ = ControlMode::POSITION;
    }

    ensureOffboardStarted();
    ROS_INFO_THROTTLE(0.2, "[PX4 CMD] Position SP: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f",
                      x, y, z, yaw);
}

void Px4FlightController::set_origin_latlon(float lat, float lon) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.latitude = lat;
    current_state_.longitude = lon;
}

void Px4FlightController::set_target_enu(float x, float y, float z) {
    set_position_control(x, y, z, 0.0f);
}

void Px4FlightController::set_target_latlon(float lat, float lon, float height) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.target_pos_x = lat;
    current_state_.target_pos_y = lon;
    current_state_.target_pos_z = height;
}

bool Px4FlightController::obtain_control() {
    if (!ensureConnected("obtain control")) {
        return false;
    }

    ROS_INFO("[PX4 CMD] Obtain control (arm + offboard)");
    const auto arm_result = action_->arm();
    if (arm_result != mavsdk::Action::Result::Success &&
        arm_result != mavsdk::Action::Result::CommandDenied)
    {
        ROS_ERROR("[PX4 CMD] Arm failed: %s", toString(arm_result).c_str());
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        control_mode_ = ControlMode::VELOCITY;
        last_velocity_cmd_ = VelocityCommand();
    }

    warmupOffboardStream();
    ensureOffboardStarted();
    return true;
}

bool Px4FlightController::release_control() {
    ROS_INFO("[PX4 CMD] Release control (stop offboard)");
    stopOffboard();
    return true;
}

void Px4FlightController::set_ros_control_enabled(bool enabled) {
    if (enabled) {
        ensureOffboardStarted();
    } else {
        stopOffboard();
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.ros_control_enabled = enabled;
    ROS_INFO("[PX4 CMD] ROS control %s", enabled ? "ENABLED" : "DISABLED");
}

bool Px4FlightController::start_rtmp_live(const std::string& url) {
    ROS_WARN("[PX4 CMD] RTMP start not supported in MAVSDK controller (%s)", url.c_str());
    return false;
}

bool Px4FlightController::stop_rtmp_live() {
    ROS_WARN("[PX4 CMD] RTMP stop not supported in MAVSDK controller");
    return false;
}

bool Px4FlightController::gimbal_rotate(float pitch, float yaw, double time) {
    ROS_INFO("[PX4 CMD] Gimbal rotate (stub): pitch=%.2f, yaw=%.2f, time=%.2f", pitch, yaw, time);
    return true;
}

bool Px4FlightController::gimbal_reset() {
    ROS_INFO("[PX4 CMD] Gimbal reset (stub)");
    return true;
}

bool Px4FlightController::set_gimbal_mode(const std::string& mode) {
    ROS_INFO("[PX4 CMD] Set gimbal mode (stub): %s", mode.c_str());
    return true;
}

void Px4FlightController::set_swarm_type(int type) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.swarm_type = type;
}

DroneState Px4FlightController::get_state() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_state_;
}

void Px4FlightController::connectionWorker() {
    const auto connection_result = mavsdk_.add_any_connection(connection_url_);
    if (connection_result != mavsdk::ConnectionResult::Success) {
        ROS_ERROR("[PX4 INIT] Failed to add MAVSDK connection: %s",
              toString(connection_result).c_str());
        return;
    }

    ROS_INFO("[PX4 INIT] Waiting for MAVSDK system...");
    while (running_.load()) {
        auto systems = mavsdk_.systems();
        if (!systems.empty()) {
            system_ = systems.front();
            if (system_ && system_->is_connected()) {
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (!system_ || !system_->is_connected()) {
        ROS_ERROR("[PX4 INIT] MAVSDK system not found.");
        return;
    }

    action_ = std::make_unique<mavsdk::Action>(system_);
    offboard_ = std::make_unique<mavsdk::Offboard>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);
    param_ = std::make_unique<mavsdk::Param>(system_);

    const auto set_alt_result = action_->set_takeoff_altitude(static_cast<float>(takeoff_altitude_));
    if (set_alt_result != mavsdk::Action::Result::Success) {
        ROS_WARN("[PX4 INIT] Failed to set takeoff altitude: %s",
             toString(set_alt_result).c_str());
    }

    configureFailsafeParameters();
    setupTelemetrySubscriptions();

    connection_ready_.store(true);
    ROS_INFO("[PX4 INIT] MAVSDK connection established.");
}

void Px4FlightController::setpointWorker() {
    const double period_s = 1.0 / setpoint_rate_hz_;
    const auto sleep_duration = std::chrono::duration<double>(period_s);

    while (running_.load()) {
        if (!connection_ready_.load() || !offboard_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        ControlMode mode;
        VelocityCommand vel_cmd;
        PositionCommand pos_cmd;
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            mode = control_mode_;
            vel_cmd = last_velocity_cmd_;
            pos_cmd = last_position_cmd_;
        }

        if (mode == ControlMode::VELOCITY) {
            mavsdk::Offboard::VelocityBodyYawspeed velocity{};
            velocity.forward_m_s = vel_cmd.vx;
            velocity.right_m_s = vel_cmd.vy;
            velocity.down_m_s = vel_cmd.vz;
            velocity.yawspeed_deg_s = radiansToDegrees(vel_cmd.yaw_rate);
            (void)offboard_->set_velocity_body(velocity);
        } else if (mode == ControlMode::POSITION) {
            mavsdk::Offboard::PositionNedYaw position{};
            position.north_m = pos_cmd.x;
            position.east_m = pos_cmd.y;
            position.down_m = -pos_cmd.z;
            position.yaw_deg = radiansToDegrees(pos_cmd.yaw);
            (void)offboard_->set_position_ned(position);
        } else {
            mavsdk::Offboard::VelocityBodyYawspeed hold{};
            hold.forward_m_s = 0.0f;
            hold.right_m_s = 0.0f;
            hold.down_m_s = 0.0f;
            hold.yawspeed_deg_s = 0.0f;
            (void)offboard_->set_velocity_body(hold);
        }

        std::this_thread::sleep_for(sleep_duration);
    }
}

void Px4FlightController::configureFailsafeParameters() {
    if (!param_) {
        return;
    }

    const std::pair<std::string, int> params[] = {
        {"COM_RC_IN_MODE", 1},
        {"NAV_RCL_ACT", 0},
        {"NAV_DLL_ACT", 0},
        {"COM_RCL_EXCEPT", 4},
    };

    for (const auto& param : params) {
        const auto result = param_->set_param_int(param.first, param.second);
        if (result == mavsdk::Param::Result::Success) {
            ROS_INFO("[PX4 INIT] %s <- %d", param.first.c_str(), param.second);
        } else {
            ROS_WARN("[PX4 INIT] Failed to set %s (%s)",
                     param.first.c_str(), toString(result).c_str());
        }
    }
}

void Px4FlightController::setupTelemetrySubscriptions() {
    if (!telemetry_) {
        return;
    }

    position_handle_ = telemetry_->subscribe_position([this](mavsdk::Telemetry::Position position) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.latitude = position.latitude_deg;
        current_state_.longitude = position.longitude_deg;
        current_state_.altitude = position.absolute_altitude_m;
        current_state_.relative_height = position.relative_altitude_m;
    });

    position_velocity_handle_ = telemetry_->subscribe_position_velocity_ned(
        [this](mavsdk::Telemetry::PositionVelocityNed pv) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            current_state_.target_pos_x = pv.position.north_m;
            current_state_.target_pos_y = pv.position.east_m;
            current_state_.target_pos_z = -pv.position.down_m;
        });

    velocity_ned_handle_ = telemetry_->subscribe_velocity_ned([this](mavsdk::Telemetry::VelocityNed velocity) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.velocity_x = velocity.north_m_s;
        current_state_.velocity_y = velocity.east_m_s;
        current_state_.velocity_z = -velocity.down_m_s;
    });

    attitude_handle_ = telemetry_->subscribe_attitude_quaternion([this](mavsdk::Telemetry::Quaternion q) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.q0 = q.w;
        current_state_.q1 = q.x;
        current_state_.q2 = q.y;
        current_state_.q3 = q.z;
    });

    battery_handle_ = telemetry_->subscribe_battery([this](mavsdk::Telemetry::Battery battery) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.battery_voltage = battery.voltage_v;
        current_state_.battery_percent = static_cast<int>(battery.remaining_percent * 100.0f);
    });

    landed_handle_ = telemetry_->subscribe_landed_state(
        [this](mavsdk::Telemetry::LandedState state) { updateFlightState(state); });
}

void Px4FlightController::updateFlightState(mavsdk::Telemetry::LandedState state) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    switch (state) {
        case mavsdk::Telemetry::LandedState::OnGround:
            current_state_.flight_state = 0;
            offboard_running_.store(false);
            break;
        case mavsdk::Telemetry::LandedState::TakingOff:
            current_state_.flight_state = 1;
            break;
        case mavsdk::Telemetry::LandedState::Landing:
            current_state_.flight_state = 3;
            break;
        case mavsdk::Telemetry::LandedState::InAir:
            current_state_.flight_state = 2;
            break;
        default:
            break;
    }
}

void Px4FlightController::ensureOffboardStarted() {
    if (!ensureConnected("offboard")) {
        return;
    }

    if (offboard_running_.load() && offboard_ && !offboard_->is_active()) {
        offboard_running_.store(false);
    }

    if (offboard_running_.load()) {
        return;
    }

    const ros::Time now = ros::Time::now();
    if (!last_offboard_attempt_.isZero() &&
        (now - last_offboard_attempt_) < ros::Duration(auto_enable_retry_interval_)) {
        return;
    }
    last_offboard_attempt_ = now;

    warmupOffboardStream();

    const auto result = offboard_->start();
    if (result == mavsdk::Offboard::Result::Success || offboard_->is_active()) {
        offboard_running_.store(true);
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_.ros_control_enabled = true;
        ROS_INFO("[PX4 CMD] Offboard started successfully");
    } else {
        ROS_WARN("[PX4 CMD] Offboard start failed: %s",
             toString(result).c_str());
    }
}

void Px4FlightController::warmupOffboardStream() {
    if (!offboard_) {
        return;
    }

    mavsdk::Offboard::VelocityBodyYawspeed zero{};
    zero.forward_m_s = 0.0f;
    zero.right_m_s = 0.0f;
    zero.down_m_s = 0.0f;
    zero.yawspeed_deg_s = 0.0f;

    const int iterations = std::max(1, static_cast<int>(offboard_warmup_duration_ * setpoint_rate_hz_));
    for (int i = 0; i < iterations; ++i) {
        (void)offboard_->set_velocity_body(zero);
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0 / setpoint_rate_hz_)));
    }
}

void Px4FlightController::stopOffboard() {
    if (!offboard_ || !offboard_running_.load()) {
        return;
    }
    const auto result = offboard_->stop();
    if (result != mavsdk::Offboard::Result::Success &&
        result != mavsdk::Offboard::Result::NoSetpointSet)
    {
        ROS_WARN("[PX4 CMD] Offboard stop: %s", toString(result).c_str());
    }
    offboard_running_.store(false);
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.ros_control_enabled = false;
}

bool Px4FlightController::ensureConnected(const std::string& action_desc) const {
    if (connection_ready_.load()) {
        return true;
    }
    if (!action_desc.empty()) {
        ROS_WARN("[PX4 CMD] Unable to %s: PX4 not connected yet.", action_desc.c_str());
    }
    return false;
}

}  // namespace drone_bridge

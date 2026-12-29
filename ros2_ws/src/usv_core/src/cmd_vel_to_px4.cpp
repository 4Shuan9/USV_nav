#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_timer.hpp>
#include <cmath>
#include <csignal>
#include <thread>
#include <chrono>
#include <algorithm> // for std::clamp

using namespace std::chrono_literals;

class CmdVelToPx4 : public rclcpp::Node
{
public:
    CmdVelToPx4() : Node("cmd_vel_to_px4"), 
                    current_vx_(0.0), current_vy_(0.0), 
                    target_vx_(0.0), target_vy_(0.0),
                    filtered_raw_vx_(0.0), filtered_raw_vy_(0.0)
    {
        // --- 1. 参数声明与初始化 ---
        declareParameters();

        // --- 2. QOS 配置 ---
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 10), qos_profile);

        // --- 3. 订阅者与发布者初始化 ---
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 1, std::bind(&CmdVelToPx4::cmdVelCallback, this, std::placeholders::_1));
            
        vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status", qos, std::bind(&CmdVelToPx4::vehicleStatusCallback, this, std::placeholders::_1));

        vehicle_command_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
        offboard_control_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        if (differential_) {
            motors_pub_ = create_publisher<Motors>("/fmu/in/actuator_motors", 1);
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "drive_odom", rclcpp::SensorDataQoS().keep_last(1),
                [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                    surge_ = msg->twist.twist.linear.x;
                    yaw_rate_ = msg->twist.twist.angular.z;
                    last_odom_ = now().nanoseconds();
                });
        } else {
            trajectory_setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
                "/fmu/in/trajectory_setpoint", 1);
        }

        // ROS time follows Gazebo in SITL and system time on hardware.
        control_timer_ = rclcpp::create_timer(this, get_clock(), differential_ ? 40ms : 100ms,
            std::bind(&CmdVelToPx4::controlLoop, this));
        state_timer_ = rclcpp::create_timer(this, get_clock(), 1000ms,
            std::bind(&CmdVelToPx4::stateGuardLoop, this));

        // --- 5. 动态调参回调绑定 ---
        param_sub_ = this->add_on_set_parameters_callback(
            std::bind(&CmdVelToPx4::parametersCallback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "Offboard bridge: %s, command timeout %.2f s",
                    differential_ ? "direct reversible motors" : "legacy velocity", timeout_);
    }

    // --- 紧急制动接口 ---
    void emergencyShutdown()
    {
        resetMotion();
        controlLoop();
        if (!sitl_auto_) return;
        RCLCPP_WARN(this->get_logger(), "\033[1;31mShutdown requested. Switching to MANUAL and DISARMING...\033[0m");
        publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 1);
        std::this_thread::sleep_for(50ms);
        publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);
        std::this_thread::sleep_for(50ms);
    }

private:
    using Motors = px4_msgs::msg::ActuatorMotors;
    bool differential_{false}, sitl_auto_{false};
    int64_t last_cmd_{-1}, last_odom_{-1}, last_tick_{-1}, last_status_{-1};
    double timeout_, turn_bias_, surge_{0}, yaw_rate_{0};
    double limit_, dead_, reverse_, span_, mass_, inertia_, xu_, xuu_, nr_, nrr_;
    rclcpp::Publisher<Motors>::SharedPtr motors_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    // --- 状态标志位 ---
    uint8_t nav_state_{0};
    uint8_t arming_state_{0};
    bool has_entered_offboard_{false};
    
    // --- 速度与滤波缓存变量 ---
    double current_vx_, current_vy_;
    double target_vx_, target_vy_;
    double filtered_raw_vx_, filtered_raw_vy_;

    // --- 动态调参变量 (替代原核心宏) ---
    double alpha_;             // 一阶低通滤波系数
    double coeff_x_;           // X轴系数 (线速度)
    double coeff_y_;           // Y轴系数 (角速度缩放)
    double max_vel_x_;         // X轴最大绝对值限幅
    double max_vel_y_;         // Y轴最大绝对值限幅
    double min_vel_x_;         // X轴最低启动速度
    double min_vel_y_;         // Y轴最低启动速度
    double accel_limit_x_;     // X轴线加速度限制
    double accel_limit_y_;     // Y轴角加速度限制
    double left_feedforward_;  // 向左前馈补偿

    // --- ROS 2 节点句柄 ---
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr state_timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_sub_;

    // --- 内部方法：声明并初始化参数 ---
    void declareParameters()
    {
        rcl_interfaces::msg::ParameterDescriptor fixed;
        fixed.read_only = true;
        differential_ = declare_parameter("differential_drive", false, fixed);
        sitl_auto_ = declare_parameter("sitl_auto_start", false, fixed);
        if (sitl_auto_ && (!differential_ || !get_parameter("use_sim_time").as_bool()))
            throw std::invalid_argument("Automatic startup requires differential SITL and simulation time");
        timeout_ = declare_parameter("cmd_timeout", 0.5, fixed);
        turn_bias_ = declare_parameter("turn_surge_bias", 0.15, fixed);
        if (!std::isfinite(timeout_) || timeout_ <= 0 ||
            !std::isfinite(turn_bias_) || turn_bias_ < 0) {
            throw std::invalid_argument("Invalid command timeout or turn bias");
        }
        if (differential_) {
            auto positive = [&](const char *name) {
                double value = declare_parameter(name, 0.0, fixed);
                if (!std::isfinite(value) || value <= 0)
                    throw std::invalid_argument(std::string("Invalid drive parameter: ") + name);
                return value;
            };
            limit_ = positive("thrust_limit");
            dead_ = declare_parameter("thrust_deadband", 0.0, fixed);
            reverse_ = positive("reverse_ratio");
            span_ = positive("motor_span");
            mass_ = positive("effective_mass");
            inertia_ = positive("effective_inertia");
            xu_ = positive("drag_x");
            xuu_ = positive("drag_xx");
            nr_ = positive("drag_r");
            nrr_ = positive("drag_rr");
            if (!(dead_ >= 0 && dead_ < limit_ && reverse_ <= 1))
                throw std::invalid_argument("Invalid thrust curve");
        }
        this->declare_parameter("alpha", 0.85);
        this->declare_parameter("coeff_x", 3.5);
        this->declare_parameter("coeff_y", 0.3);
        this->declare_parameter("max_vel_x", 2.0);
        this->declare_parameter("max_vel_y", 0.8);
        this->declare_parameter("min_vel_x", 0.3);
        this->declare_parameter("min_vel_y", 0.08);
        this->declare_parameter("accel_limit_x", 1.5);
        this->declare_parameter("accel_limit_y", 0.3);
        this->declare_parameter("left_feedforward", 0.0);

        alpha_ = this->get_parameter("alpha").as_double();
        coeff_x_ = this->get_parameter("coeff_x").as_double();
        coeff_y_ = this->get_parameter("coeff_y").as_double();
        max_vel_x_ = this->get_parameter("max_vel_x").as_double();
        max_vel_y_ = this->get_parameter("max_vel_y").as_double();
        min_vel_x_ = this->get_parameter("min_vel_x").as_double();
        min_vel_y_ = this->get_parameter("min_vel_y").as_double();
        accel_limit_x_ = this->get_parameter("accel_limit_x").as_double();
        accel_limit_y_ = this->get_parameter("accel_limit_y").as_double();
        left_feedforward_ = this->get_parameter("left_feedforward").as_double();
    }

    // --- 内部方法：动态参数回调 ---
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "Parameters successfully updated";

        for (const auto &param : parameters) {
            if (param.get_name() == "alpha") alpha_ = param.as_double();
            else if (param.get_name() == "coeff_x") coeff_x_ = param.as_double();
            else if (param.get_name() == "coeff_y") coeff_y_ = param.as_double();
            else if (param.get_name() == "max_vel_x") max_vel_x_ = param.as_double();
            else if (param.get_name() == "max_vel_y") max_vel_y_ = param.as_double();
            else if (param.get_name() == "min_vel_x") min_vel_x_ = param.as_double();
            else if (param.get_name() == "min_vel_y") min_vel_y_ = param.as_double();
            else if (param.get_name() == "accel_limit_x") accel_limit_x_ = param.as_double();
            else if (param.get_name() == "accel_limit_y") accel_limit_y_ = param.as_double();
            else if (param.get_name() == "left_feedforward") left_feedforward_ = param.as_double();
            
            RCLCPP_INFO(get_logger(), "Parameter updated: %s", param.get_name().c_str());
        }
        return result;
    }

    // --- 回调：状态更新 ---
    void vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
    {
        if (nav_state_ != msg->nav_state || arming_state_ != msg->arming_state)
            resetMotion();  // never replay a pre-arm command
        last_status_ = now().nanoseconds();
        nav_state_ = msg->nav_state;
        arming_state_ = msg->arming_state;
        if (nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
            has_entered_offboard_ = true;
        }
    }

    // --- 回调：速度指令处理 ---
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        const auto stamp = now().nanoseconds();
        if (!fresh(stamp, last_cmd_)) resetMotion();
        last_cmd_ = stamp;
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z) ||
            (msg->linear.x == 0.0 && msg->angular.z == 0.0)) {
            resetMotion();
            return;
        }
        if (differential_) {
            // Body FLU setpoints, in m/s and rad/s. Never mix yaw into surge.
            target_vx_ = std::clamp(msg->linear.x, -max_vel_x_, max_vel_x_);
            target_vy_ = std::clamp(msg->angular.z, -max_vel_y_, max_vel_y_);
            return;
        }

        // 1. 滤波处理
        filtered_raw_vx_ = alpha_ * msg->linear.x + (1.0 - alpha_) * filtered_raw_vx_;
        filtered_raw_vy_ = alpha_ * (-msg->angular.z) + (1.0 - alpha_) * filtered_raw_vy_;

        // 2. 系数缩放
        double raw_vx = filtered_raw_vx_ * coeff_x_;
        double raw_vy = filtered_raw_vy_ * coeff_y_;

        // 3. 绝对值限幅
        raw_vx = std::clamp(raw_vx, -max_vel_x_, max_vel_x_);
        raw_vy = std::clamp(raw_vy, -max_vel_y_, max_vel_y_);

        // Pivot compensation has its own calibration, independent of cruise deadband.
        const bool pivot = msg->linear.x == 0.0 && std::abs(raw_vy) > 0.01;
        target_vx_ = pivot ? std::min(turn_bias_, max_vel_x_) :
            applyMinStartingVelocity(raw_vx, min_vel_x_);
        target_vy_ = applyMinStartingVelocity(raw_vy, min_vel_y_);

        // 6. 硬件物理前馈纠偏
        if (std::abs(target_vx_) > 0.001 || std::abs(target_vy_) > 0.001) {
            target_vy_ += left_feedforward_;
        }
    }

    // --- 算法：最低启动速度计算 ---
    double applyMinStartingVelocity(double val, double min_vel)
    {
        if (std::abs(val) < 0.01) {
            return 0.0;
        }
        if (std::abs(val) < min_vel) {
            return (val > 0) ? min_vel : -min_vel;
        }
        return val;
    }

    // --- 算法：速度平滑 (加速度限制) ---
    double smoothVelocity(double current, double target, double max_step)
    {
        if (current < target) {
            return std::min(current + max_step, target);
        } else if (current > target) {
            return std::max(current - max_step, target);
        }
        return current;
    }

    bool fresh(int64_t stamp, int64_t previous) const
    {
        return previous >= 0 && stamp >= previous && (stamp - previous) * 1e-9 < timeout_;
    }

    void resetMotion()
    {
        current_vx_ = current_vy_ = target_vx_ = target_vy_ = 0;
        filtered_raw_vx_ = filtered_raw_vy_ = 0;
    }

    float motorCommand(double force) const
    {
        // Invert the propeller curve before PX4. Unused channels remain disarmed.
        if (std::abs(force) < 0.005) return 0.f;
        double active = force < 0 ? -force / reverse_ : force;
        return std::copysign(std::min(1., (dead_ + (1 - dead_/limit_) * active) / limit_), force);
    }

    void publishDrive(int64_t stamp)
    {
        Motors msg{};
        msg.timestamp = msg.timestamp_sample = stamp / 1000;
        msg.reversible_flags = 3;
        msg.control.fill(NAN);
        double common = 0, diff = 0;
        if (current_vx_ != 0 || current_vy_ != 0) {
            // Drag feedforward and PX4 body-rate feedback. Reserve symmetric
            // yaw authority so saturation cannot introduce forward thrust.
            double u = current_vx_, r = current_vy_;
            // Fade out surge feedback near rest: noisy GNSS velocity must not
            // command translation during a pivot. Retain braking at speed.
            constexpr double approach = 0.08;  // m/s
            double weight = std::min(1., std::abs(u)/approach);
            double error = u - surge_;
            double correction = error - (1 - weight*weight)*std::clamp(error, -0.04, 0.04);
            double force = (xu_ + xuu_*std::abs(u))*u + 1.6*mass_*correction;
            double moment = (nr_ + nrr_*std::abs(r))*r + 2.0*inertia_*(r - yaw_rate_);
            double back = limit_*reverse_;
            diff = std::clamp(moment/span_, -back, back);
            common = std::clamp(force/2, -back + std::abs(diff), limit_ - std::abs(diff));
        }
        msg.control[0] = motorCommand(common - diff);
        msg.control[1] = motorCommand(common + diff);
        motors_pub_->publish(msg);
    }

    // --- 控制主循环 ---
    void controlLoop()
    {
        // 维持心跳
        px4_msgs::msg::OffboardControlMode mode_msg;
        mode_msg.position = false;
        mode_msg.velocity = !differential_;
        mode_msg.direct_actuator = differential_;
        mode_msg.acceleration = false;
        mode_msg.attitude = false;
        mode_msg.body_rate = false;
        const auto stamp = now().nanoseconds();
        mode_msg.timestamp = stamp / 1000;
        offboard_control_mode_pub_->publish(mode_msg);

        // 加速度限制处理
        const double dt = last_tick_ < 0 ? 0.0 :
            std::clamp((stamp - last_tick_) * 1e-9, 0., 0.2);
        if (stamp < last_tick_ || !fresh(stamp, last_cmd_) ||
            (differential_ && !fresh(stamp, last_odom_)) || last_status_ < 0 ||
             stamp < last_status_ || stamp - last_status_ > 1500000000 ||
             (differential_ && (!std::isfinite(surge_) ||
             !std::isfinite(yaw_rate_))) || nav_state_ != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD ||
             arming_state_ != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
            resetMotion();
        }
        last_tick_ = stamp;
        double max_dv_x = accel_limit_x_ * dt;
        double max_dv_y = accel_limit_y_ * dt;

        current_vx_ = smoothVelocity(current_vx_, target_vx_, max_dv_x);
        current_vy_ = smoothVelocity(current_vy_, target_vy_, max_dv_y);

        if (differential_) {
            publishDrive(stamp);
            return;
        }
        // 发布设定点
        px4_msgs::msg::TrajectorySetpoint setpoint;
        setpoint.timestamp = stamp / 1000;
        setpoint.velocity[0] = current_vx_;
        setpoint.velocity[1] = current_vy_;
        setpoint.velocity[2] = 0.0;
        
        setpoint.position = {NAN, NAN, NAN};
        setpoint.acceleration = {NAN, NAN, NAN};
        setpoint.yaw = NAN;
        setpoint.yawspeed = NAN; 
        trajectory_setpoint_pub_->publish(setpoint);
    }

    // --- 任务：1Hz 状态守护守护循环 ---
    void stateGuardLoop()
    {
        if (!sitl_auto_ || last_status_ < 0 || now().nanoseconds() - last_status_ > 1500000000) return;
        if (!has_entered_offboard_ && nav_state_ != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
            RCLCPP_WARN(this->get_logger(), "Attempting initial switch to Offboard mode...");
            publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
        }
        
        // Only the SITL adapter may request arming after localization is valid.
    }

    // --- 工具：发布底层命令 ---
    void publishVehicleCommand(uint16_t command, float param1 = 0.0, float param2 = 0.0)
    {
        px4_msgs::msg::VehicleCommand msg;
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        vehicle_command_pub_->publish(msg);
    }
};

namespace
{
volatile std::sig_atomic_t shutdown_requested = 0;

void signalHandler(int)
{
    shutdown_requested = 1;
}
}  // namespace

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    auto node = std::make_shared<CmdVelToPx4>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !shutdown_requested) {
        executor.spin_once(50ms);
    }

    if (rclcpp::ok()) {
        // The executor is stopped and DDS is still live for the shutdown commands.
        node->emergencyShutdown();
    }
    executor.remove_node(node);
    rclcpp::shutdown();
    return 0;
}

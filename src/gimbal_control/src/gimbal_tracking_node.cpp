#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <uav_interfaces/EgoState.h>
#include <uav_interfaces/TargetState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/String.h>
#include <cctype>
#include <cstdint>
#include <limits>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cerrno>
#include <iomanip>
#include <sstream>
#include "gimbal_control/gimbal_protocol.h"
#include "gimbal_control/pid_controller.h"

/**
 * 云台PID速度控制跟踪节点
 * 功能：接收脱靶量(x,y像素) -> PID控制 -> 转换为yaw/pitch速度 -> 串口发送云台搜索命令(0x4f)
 * 协议：二进制协议 (同步码:0xEB 0x90, 控制码:0x4f, 帧长:16字节)
 * 速度单位：0.1°/s
 * 
 * PID控制优势：
 *   - P项：快速响应误差
 *   - I项：消除稳态误差
 *   - D项：减少超调，改善稳定性
 *   - 微分滤波：抑制噪声
 *   - 积分抗饱和：防止积分风起
 */
class GimbalTrackingNode {
public:
    enum class ControlMode {
        TARGET,
        KEYBOARD,
        HEADING
    };

    GimbalTrackingNode(ros::NodeHandle& nh) : nh_(nh), serial_fd_(-1), 
                                               pid_yaw_(new PIDController()),
                                               pid_pitch_(new PIDController()),
                                               is_enabled_(true),
                                               control_mode_(ControlMode::TARGET),
                                               manual_yaw_velocity_(0.0),
                                               manual_pitch_velocity_(0.0),
                                               aircraft_valid_(false),
                                               aircraft_lla_valid_(false),
                                               target_geo_valid_(false),
                                               geo_guidance_active_(false),
                                               legacy_target_state_auto_switch_interface_enabled_(false),
                                               last_target_state_(std::numeric_limits<int>::min()),
                                               point_tracking_active_(false),
                                               target_rearm_pending_(false),
                                               target_mode_entered_time_(ros::Time()),
                                               last_valid_target_error_time_(ros::Time()),
                                               last_target_error_time_(ros::Time()) {
        // 获取基础参数
        nh_.param("serial_port", serial_port_, std::string("/dev/ttyUSB0"));
        nh_.param("baudrate", baudrate_, 115200);
        nh_.param("deadband", deadband_, 3.0);  // 死区(像素)
        nh_.param("invert_x", invert_x_, false);
        nh_.param("invert_y", invert_y_, false);
        nh_.param("initial_enable", is_enabled_, true);
        nh_.param("initialize_gimbal", initialize_gimbal_, true);
        nh_.param("send_point_tracking_on_start", send_point_tracking_on_start_, true);
        nh_.param("point_tracking_max_x", point_tracking_max_x_, 960);
        nh_.param("point_tracking_max_y", point_tracking_max_y_, 540);
        nh_.param("point_tracking_restart_interval", point_tracking_restart_interval_, 0.05);
        nh_.param("point_tracking_auto_rearm_delay", point_tracking_auto_rearm_delay_, 0.05);
        nh_.param("point_tracking_start_repeat", point_tracking_start_repeat_, 3);
        nh_.param("point_tracking_start_interval", point_tracking_start_interval_, 0.03);
        nh_.param("point_tracking_rearm_gap", point_tracking_rearm_gap_, 0.20);
        nh_.param("send_ir_shutter_hold_closed_on_start",
                  send_ir_shutter_hold_closed_on_start_, false);
        nh_.param("enable_ir_manual_shutter_topic",
                  enable_ir_manual_shutter_topic_, false);
        
        // --- [核心修改] 获取脱靶量话题名称 ---
        std::string target_error_topic;
        nh_.param("target_error_topic", target_error_topic, std::string("/gimbal/target_error"));
        nh_.param("enable_topic", enable_topic_, std::string("/control/servo_enable"));
        nh_.param("stop_topic", stop_topic_, std::string("/control/servo_stop"));
        nh_.param("state_topic", state_topic_, std::string("/control/servo_enabled_state"));
        nh_.param("cmd_vel_topic", cmd_vel_topic_, std::string("/gimbal/cmd_vel"));
        nh_.param("home_topic", home_topic_, std::string("/gimbal/home"));
        nh_.param("control_mode_topic", control_mode_topic_, std::string("/control/gimbal_control_mode"));
        nh_.param("control_mode_state_topic", control_mode_state_topic_, std::string("/control/gimbal_control_mode_state"));
        nh_.param("tracking_loop_params_topic", tracking_loop_params_topic_, std::string("/control/gimbal_tracking_loop_params"));
        nh_.param("tracking_loop_params_state_topic", tracking_loop_params_state_topic_, std::string("/control/gimbal_tracking_loop_params_state"));
        nh_.param("gimbal_auto_switch_topic", auto_switch_topic_, std::string("/control/gimbal_auto_switch"));
        nh_.param("gimbal_auto_switch_state_topic", auto_switch_state_topic_, std::string("/control/gimbal_auto_switch_state"));
        nh_.param("aircraft_state_topic", aircraft_state_topic_, std::string("/ego/state"));
        nh_.param("aircraft_lla_topic", aircraft_lla_topic_, std::string("/flight/aircraft_lla_deg_m"));
        nh_.param("geo_target_topic", geo_target_topic_, std::string("/target/state"));
        nh_.param("geo_guidance_timeout", geo_guidance_timeout_, 1.0);
        nh_.param("enable_target_state_auto_switch", target_state_auto_switch_enabled_, false);
        nh_.param("manage_target_state_auto_switch_topic",
                  legacy_target_state_auto_switch_interface_enabled_,
                  target_state_auto_switch_enabled_);
        nh_.param("target_state_topic", target_state_topic_, std::string("/control/target_state"));
        nh_.param("target_state_lost_value", target_state_lost_value_, 0);
        nh_.param("target_state_target_min_value", target_state_target_min_value_, 2);
        std::string initial_control_mode;
        nh_.param("initial_control_mode", initial_control_mode, std::string("target"));
        control_mode_ = parseControlMode(initial_control_mode);
        // ----------------------------------

        // 获取吊舱跟踪闭环参数(0xB3，脱靶量控制PID)
        nh_.param("tracking_loop_set_params", tracking_loop_set_params_, true);
        nh_.param("tracking_loop_short_lens_id", tracking_loop_short_lens_id_, 0);
        nh_.param("tracking_loop_short_p", tracking_loop_short_p_, 500);
        nh_.param("tracking_loop_short_i", tracking_loop_short_i_, 0);
        nh_.param("tracking_loop_short_d", tracking_loop_short_d_, 0);
        nh_.param("tracking_loop_short_integral_limit", tracking_loop_short_integral_limit_, 50);
        nh_.param("tracking_loop_short_output_limit", tracking_loop_short_output_limit_, 50);
        nh_.param("tracking_loop_long_lens_id", tracking_loop_long_lens_id_, 1);
        nh_.param("tracking_loop_long_p", tracking_loop_long_p_, 500);
        nh_.param("tracking_loop_long_i", tracking_loop_long_i_, 0);
        nh_.param("tracking_loop_long_d", tracking_loop_long_d_, 0);
        nh_.param("tracking_loop_long_integral_limit", tracking_loop_long_integral_limit_, 50);
        nh_.param("tracking_loop_long_output_limit", tracking_loop_long_output_limit_, 50);
        
        // 获取PID参数 - YAW轴 (默认模式 z<=0)
        nh_.param("kp_yaw", kp_yaw_, 0.04);
        nh_.param("ki_yaw", ki_yaw_, 0.005);
        nh_.param("kd_yaw", kd_yaw_, 0.005);
        nh_.param("max_yaw_speed", max_yaw_speed_, 100.0);
        
        // 获取PID参数 - YAW轴 (跟踪模式 z>0)
        nh_.param("kp_yaw_tracking", kp_yaw_tracking_, 0.04);
        nh_.param("ki_yaw_tracking", ki_yaw_tracking_, 0.005);
        nh_.param("kd_yaw_tracking", kd_yaw_tracking_, 0.005);
        nh_.param("max_yaw_speed_tracking", max_yaw_speed_tracking_, 100.0);
        
        // 获取PID参数 - PITCH轴 (默认模式 z<=0)
        nh_.param("kp_pitch", kp_pitch_, 0.04);
        nh_.param("ki_pitch", ki_pitch_, 0.005);
        nh_.param("kd_pitch", kd_pitch_, 0.005);
        nh_.param("max_pitch_speed", max_pitch_speed_, 100.0);

        // 获取PID参数 - PITCH轴 (跟踪模式 z>0)
        nh_.param("kp_pitch_tracking", kp_pitch_tracking_, 0.04);
        nh_.param("ki_pitch_tracking", ki_pitch_tracking_, 0.005);
        nh_.param("kd_pitch_tracking", kd_pitch_tracking_, 0.005);
        nh_.param("max_pitch_speed_tracking", max_pitch_speed_tracking_, 100.0);
        
        // 获取微分滤波参数
        bool use_d_filter;
        double d_filter_coeff;
        nh_.param("use_derivative_filter", use_d_filter, true);
        nh_.param("derivative_filter_coeff", d_filter_coeff, 0.1);
        
        // 配置PID控制器 (初始使用默认参数)
        pid_yaw_->setGains(kp_yaw_, ki_yaw_, kd_yaw_);
        pid_yaw_->setOutputLimits(-max_yaw_speed_, max_yaw_speed_);
        pid_yaw_->setDerivativeFilter(use_d_filter, d_filter_coeff);
        
        pid_pitch_->setGains(kp_pitch_, ki_pitch_, kd_pitch_);
        pid_pitch_->setOutputLimits(-max_pitch_speed_, max_pitch_speed_);
        pid_pitch_->setDerivativeFilter(use_d_filter, d_filter_coeff);
        
        // 订阅脱靶量话题
        //std::string target_error_topic;
        //nh_.getParam("target_error_topic", target_error_topic);
        ROS_DEBUG("Error Topic: %s", target_error_topic.c_str());
        error_sub_ = nh_.subscribe(target_error_topic, 10, 
                                   &GimbalTrackingNode::errorCallback, this);
        enable_sub_ = nh_.subscribe(enable_topic_, 1, &GimbalTrackingNode::enableCallback, this);
        stop_sub_ = nh_.subscribe(stop_topic_, 1, &GimbalTrackingNode::stopCallback, this);
        cmd_vel_sub_ = nh_.subscribe(cmd_vel_topic_, 10, &GimbalTrackingNode::cmdVelCallback, this);
        home_sub_ = nh_.subscribe(home_topic_, 1, &GimbalTrackingNode::homeCallback, this);
        control_mode_sub_ = nh_.subscribe(control_mode_topic_, 1, &GimbalTrackingNode::controlModeCallback, this);
        tracking_loop_params_sub_ = nh_.subscribe(tracking_loop_params_topic_, 10, &GimbalTrackingNode::trackingLoopParamsCallback, this);
        aircraft_state_sub_ = nh_.subscribe(aircraft_state_topic_, 10, &GimbalTrackingNode::aircraftStateCallback, this);
        aircraft_lla_sub_ = nh_.subscribe(aircraft_lla_topic_, 10, &GimbalTrackingNode::aircraftLlaCallback, this);
        geo_target_sub_ = nh_.subscribe(geo_target_topic_, 10, &GimbalTrackingNode::geoTargetCallback, this);
        if (enable_ir_manual_shutter_topic_) {
            nh_.param("ir_manual_shutter_topic", ir_manual_shutter_topic_,
                      std::string("/control/ir_manual_shutter"));
            ir_manual_shutter_sub_ = nh_.subscribe(
                ir_manual_shutter_topic_, 10,
                &GimbalTrackingNode::irManualShutterCallback, this);
        }
        if (legacy_target_state_auto_switch_interface_enabled_) {
            auto_switch_sub_ = nh_.subscribe(auto_switch_topic_, 1, &GimbalTrackingNode::autoSwitchCallback, this);
            target_state_sub_ = nh_.subscribe(target_state_topic_, 10, &GimbalTrackingNode::targetStateCallback, this);
        }
        state_pub_ = nh_.advertise<std_msgs::Bool>(state_topic_, 1, true);
        control_mode_state_pub_ = nh_.advertise<std_msgs::String>(control_mode_state_topic_, 1, true);
        tracking_loop_params_state_pub_ = nh_.advertise<std_msgs::Int32MultiArray>(tracking_loop_params_state_topic_, 1, true);
        if (legacy_target_state_auto_switch_interface_enabled_) {
            auto_switch_state_pub_ = nh_.advertise<std_msgs::Bool>(auto_switch_state_topic_, 1, true);
        }
        manual_timer_ = nh_.createTimer(ros::Duration(0.02), &GimbalTrackingNode::manualTimerCallback, this);
        target_rearm_timer_ = nh_.createTimer(ros::Duration(std::max(
                                                  std::max(point_tracking_restart_interval_,
                                                           point_tracking_auto_rearm_delay_),
                                                  0.001)),
                                              &GimbalTrackingNode::targetRearmTimerCallback,
                                              this, true, false);
        aircraft_info_timer_ = nh_.createTimer(ros::Duration(0.2),
                                               &GimbalTrackingNode::aircraftInfoTimerCallback, this);
        publishEnabledState();
        publishControlModeState();
        publishTrackingLoopParamsState();
        publishAutoSwitchState();
        
        // 初始化串口
        if (initSerial()) {
            if (initialize_gimbal_) {
                initializeGimbal();
            }
            if (send_ir_shutter_hold_closed_on_start_) {
                sendSimpleCommand(GimbalProtocol::ControlCmd::SHUTTER_HOLD_CLOSED);
                ROS_INFO("Sent IR shutter hold-closed command (0x75) on startup.");
            }
            ROS_DEBUG("========== Gimbal PID Tracking Node Initialized ==========");
            ROS_DEBUG("Serial: %s @ %d baud", serial_port_.c_str(), baudrate_);
            ROS_DEBUG("Control Mode: PID Speed Control (0x4f)");
            ROS_DEBUG("YAW  PID: Kp=%.3f, Ki=%.3f, Kd=%.3f, Max=%.1f", 
                     kp_yaw_, ki_yaw_, kd_yaw_, max_yaw_speed_);
            ROS_DEBUG("PITCH PID: Kp=%.3f, Ki=%.3f, Kd=%.3f, Max=%.1f", 
                     kp_pitch_, ki_pitch_, kd_pitch_, max_pitch_speed_);
            ROS_DEBUG("Derivative Filter: %s (coeff=%.2f)", 
                     use_d_filter ? "enabled" : "disabled", d_filter_coeff);
            ROS_DEBUG("Deadband: %.1f pixels", deadband_);
            sendTrackingLoopParams("short", tracking_loop_short_lens_id_,
                                   tracking_loop_short_p_, tracking_loop_short_i_, tracking_loop_short_d_,
                                   tracking_loop_short_integral_limit_, tracking_loop_short_output_limit_);
            sendTrackingLoopParams("long", tracking_loop_long_lens_id_,
                                   tracking_loop_long_p_, tracking_loop_long_i_, tracking_loop_long_d_,
                                   tracking_loop_long_integral_limit_, tracking_loop_long_output_limit_);
            ROS_DEBUG("Servo Control: %s (enable topic: %s, stop topic: %s)",
                     is_enabled_ ? "ENABLED" : "DISABLED",
                     enable_topic_.c_str(), stop_topic_.c_str());
            ROS_DEBUG("Gimbal Control Mode: %s (mode topic: %s, keyboard topic: %s, home topic: %s)",
                     controlModeName(control_mode_),
                     control_mode_topic_.c_str(),
                     cmd_vel_topic_.c_str(),
                     home_topic_.c_str());
            ROS_DEBUG("Heading geo guidance: ego=%s, aircraft_lla=%s, target=%s",
                     aircraft_state_topic_.c_str(), aircraft_lla_topic_.c_str(), geo_target_topic_.c_str());
            ROS_DEBUG("Target State Auto Switch: %s (%s, cmd topic: %s, state topic: %s, target state topic: %s, lost=%d -> heading, state>=%d -> target)",
                     target_state_auto_switch_enabled_ ? "ENABLED" : "DISABLED",
                     legacy_target_state_auto_switch_interface_enabled_ ? "local legacy manager" : "managed externally",
                     auto_switch_topic_.c_str(),
                     auto_switch_state_topic_.c_str(),
                     target_state_topic_.c_str(),
                     target_state_lost_value_,
                     target_state_target_min_value_);
            ROS_DEBUG("Tracking Loop Params: cmd topic: %s, state topic: %s",
                     tracking_loop_params_topic_.c_str(),
                     tracking_loop_params_state_topic_.c_str());
            ROS_DEBUG("========================================================");
            if (!is_enabled_) {
                stopMotionAndReset();
            } else if (control_mode_ == ControlMode::TARGET) {
                target_mode_entered_time_ = ros::Time::now();
                restartPointTracking();
            } else if (control_mode_ == ControlMode::HEADING) {
                tryStartGeoGuidance();
            }
        } else {
            ROS_ERROR("Failed to open serial port: %s", serial_port_.c_str());
        }
    }
    
    ~GimbalTrackingNode() {
        if (serial_fd_ >= 0) {
            exitGeoGuidance();
            sendVelocityStopBurst(3);
            sendStopTracking();
            close(serial_fd_);
        }
    }
    
private:
    ros::NodeHandle nh_;
    ros::Subscriber error_sub_;
    ros::Subscriber enable_sub_;
    ros::Subscriber stop_sub_;
    ros::Subscriber cmd_vel_sub_;
    ros::Subscriber home_sub_;
    ros::Subscriber control_mode_sub_;
    ros::Subscriber tracking_loop_params_sub_;
    ros::Subscriber auto_switch_sub_;
    ros::Subscriber aircraft_state_sub_;
    ros::Subscriber aircraft_lla_sub_;
    ros::Subscriber geo_target_sub_;
    ros::Subscriber target_state_sub_;
    ros::Subscriber ir_manual_shutter_sub_;
    ros::Publisher state_pub_;
    ros::Publisher control_mode_state_pub_;
    ros::Publisher tracking_loop_params_state_pub_;
    ros::Publisher auto_switch_state_pub_;
    ros::Timer manual_timer_;
    ros::Timer target_rearm_timer_;
    ros::Timer aircraft_info_timer_;
    
    std::string serial_port_;
    std::string enable_topic_;
    std::string stop_topic_;
    std::string state_topic_;
    std::string cmd_vel_topic_;
    std::string home_topic_;
    std::string control_mode_topic_;
    std::string control_mode_state_topic_;
    std::string tracking_loop_params_topic_;
    std::string tracking_loop_params_state_topic_;
    std::string auto_switch_topic_;
    std::string auto_switch_state_topic_;
    std::string aircraft_state_topic_;
    std::string aircraft_lla_topic_;
    std::string geo_target_topic_;
    std::string target_state_topic_;
    std::string ir_manual_shutter_topic_;
    int baudrate_;
    int serial_fd_;
    
    double deadband_;
    bool invert_x_;
    bool invert_y_;
    bool is_enabled_;
    bool initialize_gimbal_;
    bool send_point_tracking_on_start_;
    bool send_ir_shutter_hold_closed_on_start_;
    bool enable_ir_manual_shutter_topic_;
    ControlMode control_mode_;
    double manual_yaw_velocity_;
    double manual_pitch_velocity_;
    bool aircraft_valid_;
    bool aircraft_lla_valid_;
    bool target_geo_valid_;
    bool geo_guidance_active_;
    double aircraft_roll_rad_;
    double aircraft_pitch_rad_;
    double aircraft_yaw_rad_;
    double aircraft_latitude_deg_;
    double aircraft_longitude_deg_;
    double aircraft_altitude_m_;
    double target_latitude_deg_;
    double target_longitude_deg_;
    double target_altitude_m_;
    double geo_guidance_timeout_;
    ros::Time aircraft_state_stamp_;
    ros::Time aircraft_lla_stamp_;
    bool target_state_auto_switch_enabled_;
    bool legacy_target_state_auto_switch_interface_enabled_;
    int target_state_lost_value_;
    int target_state_target_min_value_;
    int last_target_state_;
    bool point_tracking_active_;
    bool target_rearm_pending_;
    int point_tracking_max_x_;
    int point_tracking_max_y_;
    double point_tracking_restart_interval_;
    double point_tracking_auto_rearm_delay_;
    int point_tracking_start_repeat_;
    double point_tracking_start_interval_;
    double point_tracking_rearm_gap_;
    ros::Time target_mode_entered_time_;
    ros::Time last_valid_target_error_time_;
    ros::Time last_target_error_time_;
    
    // PID Parameters
    double kp_yaw_, ki_yaw_, kd_yaw_, max_yaw_speed_;
    double kp_yaw_tracking_, ki_yaw_tracking_, kd_yaw_tracking_, max_yaw_speed_tracking_;
    
    double kp_pitch_, ki_pitch_, kd_pitch_, max_pitch_speed_;
    double kp_pitch_tracking_, ki_pitch_tracking_, kd_pitch_tracking_, max_pitch_speed_tracking_;

    // Gimbal tracking loop parameters (0xB3)
    bool tracking_loop_set_params_;
    int tracking_loop_short_lens_id_;
    int tracking_loop_short_p_;
    int tracking_loop_short_i_;
    int tracking_loop_short_d_;
    int tracking_loop_short_integral_limit_;
    int tracking_loop_short_output_limit_;
    int tracking_loop_long_lens_id_;
    int tracking_loop_long_p_;
    int tracking_loop_long_i_;
    int tracking_loop_long_d_;
    int tracking_loop_long_integral_limit_;
    int tracking_loop_long_output_limit_;

    // PID控制器
    std::unique_ptr<PIDController> pid_yaw_;
    std::unique_ptr<PIDController> pid_pitch_;

    void publishEnabledState() {
        std_msgs::Bool msg;
        msg.data = is_enabled_;
        state_pub_.publish(msg);
    }

    ControlMode parseControlMode(std::string mode) const {
        std::transform(mode.begin(), mode.end(), mode.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (mode == "keyboard" || mode == "key" || mode == "keys" || mode == "manual") {
            return ControlMode::KEYBOARD;
        }
        if (mode == "heading" || mode == "head" || mode == "course" ||
            mode == "yaw_heading" || mode == "seeker" ||
            mode == "pointing" || mode == "seeker_pointing") {
            return ControlMode::HEADING;
        }
        return ControlMode::TARGET;
    }

    const char* controlModeName(ControlMode mode) const {
        if (mode == ControlMode::KEYBOARD) return "keyboard";
        if (mode == ControlMode::HEADING) return "heading";
        return "target";
    }

    void publishControlModeState() {
        std_msgs::String msg;
        msg.data = controlModeName(control_mode_);
        control_mode_state_pub_.publish(msg);
    }

    void publishAutoSwitchState() {
        if (!legacy_target_state_auto_switch_interface_enabled_) {
            return;
        }
        std_msgs::Bool msg;
        msg.data = target_state_auto_switch_enabled_;
        auto_switch_state_pub_.publish(msg);
    }

    void appendTrackingLoopParams(std_msgs::Int32MultiArray& msg, int group,
                                  int lens_id, int p, int i, int d,
                                  int integral_limit, int output_limit) const {
        msg.data.push_back(group);
        msg.data.push_back(lens_id);
        msg.data.push_back(p);
        msg.data.push_back(i);
        msg.data.push_back(d);
        msg.data.push_back(integral_limit);
        msg.data.push_back(output_limit);
    }

    void publishTrackingLoopParamsState() {
        std_msgs::Int32MultiArray msg;
        msg.data.reserve(14);
        appendTrackingLoopParams(msg, 0,
                                 tracking_loop_short_lens_id_,
                                 tracking_loop_short_p_,
                                 tracking_loop_short_i_,
                                 tracking_loop_short_d_,
                                 tracking_loop_short_integral_limit_,
                                 tracking_loop_short_output_limit_);
        appendTrackingLoopParams(msg, 1,
                                 tracking_loop_long_lens_id_,
                                 tracking_loop_long_p_,
                                 tracking_loop_long_i_,
                                 tracking_loop_long_d_,
                                 tracking_loop_long_integral_limit_,
                                 tracking_loop_long_output_limit_);
        tracking_loop_params_state_pub_.publish(msg);
    }

    std::string formatFrameHex(const std::vector<uint8_t>& cmd) const {
        std::ostringstream oss;
        oss << std::uppercase << std::hex << std::setfill('0');
        for (size_t i = 0; i < cmd.size(); ++i) {
            if (i > 0) {
                oss << ' ';
            }
            oss << "0x" << std::setw(2) << static_cast<int>(cmd[i]);
        }
        return oss.str();
    }

    bool writeFullFrame(const std::vector<uint8_t>& cmd, const char* error_text) {
        if (serial_fd_ < 0) {
            ROS_ERROR_THROTTLE(1.0, "%s: serial port is not open", error_text);
            return false;
        }

        size_t total_written = 0;
        while (total_written < cmd.size()) {
            ssize_t n = write(serial_fd_, cmd.data() + total_written, cmd.size() - total_written);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                ROS_ERROR("%s: wrote %zu/%zu bytes, errno=%d (%s), frame=[%s]",
                          error_text,
                          total_written,
                          cmd.size(),
                          errno,
                          std::strerror(errno),
                          formatFrameHex(cmd).c_str());
                return false;
            }
            if (n == 0) {
                ROS_ERROR("%s: wrote %zu/%zu bytes, frame=[%s]",
                          error_text,
                          total_written,
                          cmd.size(),
                          formatFrameHex(cmd).c_str());
                return false;
            }
            total_written += static_cast<size_t>(n);
        }

        return true;
    }

    bool sendFrame(const std::vector<uint8_t>& cmd, const char* error_text) {
        return writeFullFrame(cmd, error_text);
    }

    void sendSimpleCommand(GimbalProtocol::ControlCmd cmd) {
        GimbalProtocol proto;
        sendFrame(proto.buildSimpleCommand(cmd), "Failed to write simple gimbal command");
    }

    void initializeGimbal() {
        ROS_DEBUG("Initializing gimbal: motor on, follow off, tracking stop");
        sendSimpleCommand(GimbalProtocol::ControlCmd::MOTOR_ON);
        ros::Duration(0.1).sleep();
        sendSimpleCommand(GimbalProtocol::ControlCmd::STOP_FOLLOW);
        ros::Duration(0.1).sleep();
        sendSimpleCommand(GimbalProtocol::ControlCmd::STOP_TRACKING);
        ros::Duration(0.1).sleep();
    }

    void sendStopTracking(bool force = false) {
        if (force || point_tracking_active_){
            GimbalProtocol proto;
            sendFrame(proto.buildStopTracking(), "Failed to send gimbal stop command");
            ROS_DEBUG("Stop point tracking");
        }
        
        point_tracking_active_ = false;
    }

    void resetPointTrackingState() {
        point_tracking_active_ = false;
    }

    int16_t pointCoordToCommand(double value, int limit) const {
        const int clamped_limit = std::max(limit, 0);
        const double clamped = clamp(value,
                                     -static_cast<double>(clamped_limit),
                                     static_cast<double>(clamped_limit));
        return static_cast<int16_t>(std::round(clamped));
    }

    bool sendPointTrackingStart(double target_x, double target_y, bool force = false) {
        if (!send_point_tracking_on_start_) {
            return false;
        }
        if (point_tracking_active_ && !force) {
            return true;
        }

        const int16_t x_cmd = pointCoordToCommand(target_x, point_tracking_max_x_);
        const int16_t y_cmd = pointCoordToCommand(target_y, point_tracking_max_y_);

        GimbalProtocol proto;
        const auto cmd = proto.buildPointTracking(x_cmd, y_cmd);
        bool sent = false;
        const int repeat = std::max(point_tracking_start_repeat_, 1);
        for (int i = 0; i < repeat; ++i) {
            sent = sendFrame(cmd, "Failed to send point tracking start command") || sent;
            if (i + 1 < repeat) {
                ros::Duration(std::max(point_tracking_start_interval_, 0.0)).sleep();
            }
        }
        point_tracking_active_ = sent;
        if (sent) {
            ROS_DEBUG("Sent point tracking start (0x0D): X=%d, Y=%d repeat=%d",
                     x_cmd, y_cmd, repeat);
        }
        return sent;
    }

    bool startTargetTrackingIfReady(bool force = false) {
        if (!is_enabled_ || control_mode_ != ControlMode::TARGET) {
            return false;
        }
        return sendPointTrackingStart(0.0, 0.0, force);
    }

    void restartPointTracking() {
        target_rearm_timer_.stop();
        target_rearm_pending_ = false;
        last_valid_target_error_time_ = ros::Time();
        sendStopTracking(true);

        // The gimbal accepts the point-tracking command only after the stop
        // command has settled. Keep the original startup sequence: wait for
        // the configured gap and arm once on every real mode transition.
        if (!send_point_tracking_on_start_) {
            return;
        }
        ros::Duration(std::max(point_tracking_restart_interval_, 0.0)).sleep();
        startTargetTrackingIfReady(true);
    }

    void scheduleTargetTrackingRearm() {
        if (target_rearm_pending_) {
            return;
        }

        const double delay = std::max(
            point_tracking_restart_interval_,
            point_tracking_auto_rearm_delay_);
        if (delay <= 0.0) {
            startTargetTrackingIfReady(true);
            return;
        }

        target_rearm_timer_.stop();
        target_rearm_timer_.setPeriod(ros::Duration(delay), true);
        target_rearm_pending_ = true;
        target_rearm_timer_.start();
    }

    void cancelTargetTrackingRearm() {
        target_rearm_timer_.stop();
        target_rearm_pending_ = false;
    }

    void sendVelocityStop() {
        GimbalProtocol proto;
        sendFrame(proto.buildGimbalVelocitySearch(0, 0), "Failed to send gimbal velocity stop command");
    }

    void sendVelocityStopBurst(int repeat) {
        for (int i = 0; i < std::max(repeat, 1); ++i) {
            sendVelocityStop();
            if (i + 1 < repeat) {
                ros::Duration(0.01).sleep();
            }
        }
    }

    void setControlMode(ControlMode mode) {
        // Ground station commands are sent in bursts for UDP reliability. A
        // repeated mode command is an acknowledgement, not a new transition.
        if (control_mode_ == mode) {
            publishControlModeState();
            if (mode == ControlMode::TARGET
                && is_enabled_
                && !point_tracking_active_
                && !target_rearm_pending_
                && !last_valid_target_error_time_.isZero()) {
                scheduleTargetTrackingRearm();
            }
            return;
        }

        manual_yaw_velocity_ = 0.0;
        manual_pitch_velocity_ = 0.0;
        pid_yaw_->reset();
        pid_pitch_->reset();

        //resetPointTrackingState();

        if (control_mode_ == ControlMode::HEADING) {
            exitGeoGuidance();
        }

        if (mode == ControlMode::KEYBOARD) {
            cancelTargetTrackingRearm();
            sendStopTracking(true);
        } else if (mode == ControlMode::HEADING) {
            cancelTargetTrackingRearm();
            sendStopTracking(true);
            sendVelocityStopBurst(3);
        } else {
            sendVelocityStopBurst(3);
        }

        control_mode_ = mode;
        publishControlModeState();
        ROS_DEBUG("Gimbal control mode switched to %s", controlModeName(control_mode_));

        if (control_mode_ == ControlMode::HEADING) {
            tryStartGeoGuidance();
        }  else if (control_mode_ == ControlMode::TARGET) {
            target_mode_entered_time_ = ros::Time::now();
            restartPointTracking();
        }
    }

    void stopMotionAndReset() {
        exitGeoGuidance();
        pid_yaw_->reset();
        pid_pitch_->reset();
        manual_yaw_velocity_ = 0.0;
        manual_pitch_velocity_ = 0.0;
        //resetPointTrackingState();
        cancelTargetTrackingRearm();
        sendStopTracking(true);
        sendVelocityStopBurst(3);
    }

    void enableCallback(const std_msgs::Bool::ConstPtr& msg) {
        if (is_enabled_ == msg->data) {
            publishEnabledState();
            return;
        }

        is_enabled_ = msg->data;
        if (!is_enabled_) {
            ROS_DEBUG("Servo tracking disabled. Sending stop command.");
            stopMotionAndReset();
        } else {
            ROS_DEBUG("Servo tracking enabled.");
            pid_yaw_->reset();
            pid_pitch_->reset();
            if (control_mode_ == ControlMode::TARGET) {
                target_mode_entered_time_ = ros::Time::now();
                restartPointTracking();
            } else if (control_mode_ == ControlMode::HEADING) {
                tryStartGeoGuidance();
            }
        }
        publishEnabledState();
    }

    void stopCallback(const std_msgs::Empty::ConstPtr&) {
        ROS_DEBUG_THROTTLE(1.0, "Servo stop requested.");
        stopMotionAndReset();
    }

    void controlModeCallback(const std_msgs::String::ConstPtr& msg) {
        setControlMode(parseControlMode(msg->data));
    }

    void autoSwitchCallback(const std_msgs::Bool::ConstPtr& msg) {
        if (target_state_auto_switch_enabled_ == msg->data) {
            publishAutoSwitchState();
            return;
        }

        target_state_auto_switch_enabled_ = msg->data;
        last_target_state_ = std::numeric_limits<int>::min();
        publishAutoSwitchState();
        ROS_DEBUG("Gimbal target/heading auto switch %s",
                 target_state_auto_switch_enabled_ ? "enabled" : "disabled");
    }

    void targetStateCallback(const std_msgs::Int32::ConstPtr& msg) {
        if (!target_state_auto_switch_enabled_) {
            return;
        }

        const int state = msg->data;
        const bool state_changed = (state != last_target_state_);
        last_target_state_ = state;

        if (!state_changed) {
            return;
        }

        if (!is_enabled_) {
            return;
        }
        if (control_mode_ == ControlMode::KEYBOARD) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring target state auto switch while gimbal control mode is keyboard.");
            return;
        }

        if (state == target_state_lost_value_) {
            if (control_mode_ != ControlMode::HEADING) {
                ROS_DEBUG("Target state LOST (%d). Switching gimbal control mode to heading.", state);
                setControlMode(ControlMode::HEADING);
            } else {
                ROS_DEBUG("Target state LOST (%d). Gimbal already in heading mode.", state);
            }
            return;
        }

        if (state >= target_state_target_min_value_ && control_mode_ == ControlMode::HEADING) {
            ROS_DEBUG("Target state %d reached target threshold %d. Switching gimbal control mode to target.",
                     state, target_state_target_min_value_);
            setControlMode(ControlMode::TARGET);
        }
    }

    void targetRearmTimerCallback(const ros::TimerEvent&) {
        target_rearm_pending_ = false;
        if (!is_enabled_ || control_mode_ != ControlMode::TARGET) {
            return;
        }
        if (legacy_target_state_auto_switch_interface_enabled_
            && last_target_state_ < target_state_target_min_value_) {
            return;
        }
        if (last_valid_target_error_time_.isZero()
            || last_valid_target_error_time_ < target_mode_entered_time_) {
            ROS_DEBUG("Point tracking rearm deferred until a valid target measurement arrives.");
            return;
        }

        ROS_DEBUG("Starting point tracking after target/error stabilization delay.");
        startTargetTrackingIfReady(true);
    }

    void irManualShutterCallback(const std_msgs::Bool::ConstPtr& msg) {
        if (!msg->data) {
            return;
        }

        sendSimpleCommand(GimbalProtocol::ControlCmd::SHUTTER_MANUAL);
        ROS_INFO("Sent IR manual shutter command (0x74) from topic %s.",
                 ir_manual_shutter_topic_.c_str());
    }

    void trackingLoopParamsCallback(const std_msgs::Int32MultiArray::ConstPtr& msg) {
        if (msg->data.size() < 7) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring tracking loop params command with %zu fields; expected 7.",
                              msg->data.size());
            return;
        }

        const int group = msg->data[0];
        const int lens_id = clampInt(msg->data[1], 0, 3);
        const int p = clampInt(msg->data[2], 0, 10000);
        const int i = clampInt(msg->data[3], 0, 10000);
        const int d = clampInt(msg->data[4], 0, 10000);
        const int integral_limit = clampInt(msg->data[5], 0, 100);
        const int output_limit = clampInt(msg->data[6], 0, 100);

        if (group == 0) {
            tracking_loop_short_lens_id_ = lens_id;
            tracking_loop_short_p_ = p;
            tracking_loop_short_i_ = i;
            tracking_loop_short_d_ = d;
            tracking_loop_short_integral_limit_ = integral_limit;
            tracking_loop_short_output_limit_ = output_limit;
            sendTrackingLoopParams("short", tracking_loop_short_lens_id_,
                                   tracking_loop_short_p_, tracking_loop_short_i_, tracking_loop_short_d_,
                                   tracking_loop_short_integral_limit_, tracking_loop_short_output_limit_);
        } else if (group == 1) {
            tracking_loop_long_lens_id_ = lens_id;
            tracking_loop_long_p_ = p;
            tracking_loop_long_i_ = i;
            tracking_loop_long_d_ = d;
            tracking_loop_long_integral_limit_ = integral_limit;
            tracking_loop_long_output_limit_ = output_limit;
            sendTrackingLoopParams("long", tracking_loop_long_lens_id_,
                                   tracking_loop_long_p_, tracking_loop_long_i_, tracking_loop_long_d_,
                                   tracking_loop_long_integral_limit_, tracking_loop_long_output_limit_);
        } else {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring tracking loop params command for unknown group %d.", group);
            return;
        }

        publishTrackingLoopParamsState();
    }

    void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        if (control_mode_ != ControlMode::KEYBOARD) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring keyboard velocity while gimbal control mode is %s.",
                              controlModeName(control_mode_));
            return;
        }
        if (!is_enabled_) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring keyboard velocity while servo control is disabled.");
            return;
        }

        const bool was_moving = (manual_yaw_velocity_ != 0.0 || manual_pitch_velocity_ != 0.0);
        manual_yaw_velocity_ = clamp(msg->angular.z, -3000.0, 3000.0);
        manual_pitch_velocity_ = clamp(msg->angular.y, -3000.0, 3000.0);
        const bool is_moving = (manual_yaw_velocity_ != 0.0 || manual_pitch_velocity_ != 0.0);

        if (was_moving && !is_moving) {
            sendVelocityStopBurst(3);
        } else if (is_moving) {
            sendManualVelocity();
        }
    }

    void homeCallback(const std_msgs::Empty::ConstPtr&) {
        if (control_mode_ != ControlMode::KEYBOARD) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring home command while gimbal control mode is %s.",
                              controlModeName(control_mode_));
            return;
        }
        if (!is_enabled_) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring home command while servo control is disabled.");
            return;
        }

        manual_yaw_velocity_ = 0.0;
        manual_pitch_velocity_ = 0.0;
        pid_yaw_->reset();
        pid_pitch_->reset();
        sendVelocityStopBurst(3);

        GimbalProtocol proto;
        auto cmd = proto.buildSpecifyAngle(0, 0);
        for (int i = 0; i < 5; ++i) {
            sendFrame(cmd, "Failed to send gimbal home command");
            ros::Duration(0.02).sleep();
        }
        ROS_DEBUG("Gimbal home command sent.");
    }

    void manualTimerCallback(const ros::TimerEvent&) {
        if (!is_enabled_ || control_mode_ != ControlMode::KEYBOARD) {
            return;
        }
        if (manual_yaw_velocity_ == 0.0 && manual_pitch_velocity_ == 0.0) {
            return;
        }
        sendManualVelocity();
    }

    void sendManualVelocity() {
        if (serial_fd_ < 0) return;
        const int16_t yaw_cmd =
            static_cast<int16_t>(std::round(clamp(manual_yaw_velocity_, -3000.0, 3000.0)));
        const int16_t pitch_cmd =
            static_cast<int16_t>(std::round(clamp(manual_pitch_velocity_, -3000.0, 3000.0)));

        GimbalProtocol proto;
        auto cmd = proto.buildGimbalVelocitySearch(yaw_cmd, pitch_cmd);
        ssize_t n = write(serial_fd_, cmd.data(), cmd.size());
        if (n == static_cast<ssize_t>(cmd.size())) {
            ROS_DEBUG_THROTTLE(1.0, "Sent keyboard velocity (0x24): Yaw=%d, Pitch=%d (0.1deg/s)",
                              yaw_cmd, pitch_cmd);
        } else {
            ROS_ERROR("Failed to write keyboard velocity to serial port");
        }
    }

    bool validLatitudeLongitude(double latitude, double longitude) const {
        return std::isfinite(latitude) && std::isfinite(longitude) &&
               latitude >= -90.0 && latitude <= 90.0 &&
               longitude >= -180.0 && longitude <= 180.0;
    }

    bool recent(const ros::Time& stamp) const {
        return !stamp.isZero() &&
               (ros::Time::now() - stamp).toSec() <= std::max(geo_guidance_timeout_, 0.1);
    }

    bool geoGuidanceReady() const {
        return aircraft_valid_ && aircraft_lla_valid_ && target_geo_valid_ &&
               recent(aircraft_state_stamp_) && recent(aircraft_lla_stamp_);
    }

    void sendAircraftInfo() {
        GimbalProtocol proto;
        const auto frame = proto.buildAircraftInfo(
            aircraft_roll_rad_, aircraft_pitch_rad_, aircraft_yaw_rad_,
            aircraft_latitude_deg_, aircraft_longitude_deg_, aircraft_altitude_m_,
            ros::Time::now());
        sendFrame(frame, "Failed to send aircraft information (EB 91)");
    }

    void tryStartGeoGuidance() {
        if (!is_enabled_ || control_mode_ != ControlMode::HEADING) return;
        if (geo_guidance_active_) return;
        if (!geoGuidanceReady()) {
            ROS_WARN_THROTTLE(2.0,
                "Heading geo guidance waiting for valid/recent ego, aircraft LLA and target data.");
            return;
        }

        sendAircraftInfo();
        GimbalProtocol proto;
        const auto frame = proto.buildGeoGuidance(0x02, target_latitude_deg_,
                                                   target_longitude_deg_, target_altitude_m_);
        const bool sent = sendFrame(frame, "Failed to start heading geo guidance (0x3A)");
        geo_guidance_active_ = sent;
        if (sent) {
            ROS_INFO("Heading geo guidance started: lat=%.7f lon=%.7f alt=%.1fm",
                     target_latitude_deg_, target_longitude_deg_, target_altitude_m_);
        }
    }

    void updateGeoGuidanceTarget() {
        if (!is_enabled_ || control_mode_ != ControlMode::HEADING ||
            !geo_guidance_active_ || serial_fd_ < 0) {
            return;
        }

        GimbalProtocol proto;
        const auto frame = proto.buildGeoGuidance(0x02, target_latitude_deg_,
                                                   target_longitude_deg_, target_altitude_m_);
        if (sendFrame(frame, "Failed to update heading geo guidance target (0x3A)")) {
            ROS_INFO("Heading geo guidance target updated: lat=%.7f lon=%.7f alt=%.1fm",
                     target_latitude_deg_, target_longitude_deg_, target_altitude_m_);
        }
    }

    void exitGeoGuidance() {
        if (control_mode_ != ControlMode::HEADING || serial_fd_ < 0) return;
        GimbalProtocol proto;
        sendFrame(proto.buildGeoGuidance(0x00, 0.0, 0.0, 0.0),
                  "Failed to exit heading geo guidance (0x3A)");
        geo_guidance_active_ = false;
        ROS_DEBUG("Exited heading geo guidance");
    }

    void aircraftInfoTimerCallback(const ros::TimerEvent&) {
        if (!is_enabled_ || control_mode_ != ControlMode::HEADING) return;
        if (!geoGuidanceReady()) {
            ROS_WARN_THROTTLE(2.0,
                "Heading geo guidance aircraft input is unavailable; EB 91 transmission paused.");
            return;
        }
        sendAircraftInfo();
        if (!geo_guidance_active_) tryStartGeoGuidance();
    }

    void aircraftStateCallback(const uav_interfaces::EgoState::ConstPtr& msg) {
        aircraft_valid_ = msg->valid && std::isfinite(msg->roll_rad) &&
                          std::isfinite(msg->pitch_rad) && std::isfinite(msg->yaw_rad);
        if (!aircraft_valid_) return;
        aircraft_roll_rad_ = msg->roll_rad;
        aircraft_pitch_rad_ = msg->pitch_rad;
        aircraft_yaw_rad_ = std::atan2(std::sin(msg->yaw_rad), std::cos(msg->yaw_rad));
        aircraft_state_stamp_ = ros::Time::now();
    }

    void aircraftLlaCallback(const geometry_msgs::Vector3Stamped::ConstPtr& msg) {
        // Existing flight_bridge contract: x=longitude, y=latitude, z=MSL altitude.
        aircraft_lla_valid_ = validLatitudeLongitude(msg->vector.y, msg->vector.x) &&
                              std::isfinite(msg->vector.z) && msg->vector.z >= 0.0;
        if (!aircraft_lla_valid_) return;
        aircraft_latitude_deg_ = msg->vector.y;
        aircraft_longitude_deg_ = msg->vector.x;
        aircraft_altitude_m_ = msg->vector.z;
        aircraft_lla_stamp_ = ros::Time::now();
    }

    void geoTargetCallback(const uav_interfaces::TargetState::ConstPtr& msg) {
        const bool valid = msg->valid && (msg->source == 2 || msg->source == 3) &&
                           validLatitudeLongitude(msg->lat_deg, msg->lon_deg) &&
                           std::isfinite(msg->alt_m) && msg->alt_m >= 0.0;
        if (!valid) return;
        target_geo_valid_ = true;
        target_latitude_deg_ = msg->lat_deg;
        target_longitude_deg_ = msg->lon_deg;
        target_altitude_m_ = msg->alt_m;
        if (is_enabled_ && control_mode_ == ControlMode::HEADING && geo_guidance_active_) {
            updateGeoGuidanceTarget();
        } else if (is_enabled_ && control_mode_ == ControlMode::HEADING) {
            tryStartGeoGuidance();
        }
    }

    
    bool initSerial() {
        serial_fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY);
        
        if (serial_fd_ < 0) {
            return false;
        }
        
        struct termios options;
        tcgetattr(serial_fd_, &options);
        
        // 设置波特率
        speed_t baud = getBaudRate(baudrate_);
        cfsetispeed(&options, baud);
        cfsetospeed(&options, baud);
        
        // 8N1, 无流控
        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        options.c_iflag &= ~(IXON | IXOFF | IXANY);
        options.c_oflag &= ~OPOST;
        
        tcsetattr(serial_fd_, TCSANOW, &options);
        tcflush(serial_fd_, TCIOFLUSH);
        
        return true;
    }
    
    speed_t getBaudRate(int baudrate) {
        switch (baudrate) {
            case 9600: return B9600;
            case 19200: return B19200;
            case 38400: return B38400;
            case 57600: return B57600;
            case 115200: return B115200;
            case 230400: return B230400;
            default: return B115200;
        }
    }
    
    void errorCallback(const geometry_msgs::Quaternion::ConstPtr& msg) {
        static int last_state = -1;
        // 0 tracking, 1 lost, 2 initializing (still usable for follow/rearm)
        if (control_mode_ != ControlMode::TARGET) {
            ROS_DEBUG_THROTTLE(2.0, "Ignoring target error while gimbal control mode is %s.",
                              controlModeName(control_mode_));
            return;
        }
        if (!is_enabled_) {
            return;
        }
        const ros::Time now = ros::Time::now();
        const bool target_error_resumed =
            !last_target_error_time_.isZero()
            && point_tracking_rearm_gap_ > 0.0
            && (now - last_target_error_time_).toSec() >= point_tracking_rearm_gap_;
        last_target_error_time_ = now;

        // 脱靶量: x=水平偏差(像素), y=垂直偏差(像素)
        double error_x = msg->x;
        double error_y = msg->y;

        /*if(msg->w > 0){
            // 跟踪模式 (Tracking Mode)
            pid_yaw_->setGains(kp_yaw_tracking_, ki_yaw_tracking_, kd_yaw_tracking_);
            pid_yaw_->setOutputLimits(-max_yaw_speed_tracking_, max_yaw_speed_tracking_);

            pid_pitch_->setGains(kp_pitch_tracking_, ki_pitch_tracking_, kd_pitch_tracking_);
            pid_pitch_->setOutputLimits(-max_pitch_speed_tracking_, max_pitch_speed_tracking_);
            ROS_INFO("Recieve(%.1f, %.1f, %.1f)", msg->x, msg->y, msg->z);

        }else{
            // 默认/搜索模式 (Default/Search Mode)
            pid_yaw_->setGains(kp_yaw_, ki_yaw_, kd_yaw_);
            pid_yaw_->setOutputLimits(-max_yaw_speed_, max_yaw_speed_);

            pid_pitch_->setGains(kp_pitch_, ki_pitch_, kd_pitch_);
            pid_pitch_->setOutputLimits(-max_pitch_speed_, max_pitch_speed_);
        }*/

        

        // 应用死区
        if (std::abs(error_x) < deadband_) error_x = 0;
        if (std::abs(error_y) < deadband_) error_y = 0;
        
        // 方向反转
        if (invert_x_) error_x = -error_x;
        if (invert_y_) error_y = -error_y;
        const int current_state = static_cast<uint8_t>(msg->z);

        if (current_state == 1) {
            const bool stop_required = point_tracking_active_ || target_rearm_pending_;
            cancelTargetTrackingRearm();
            last_valid_target_error_time_ = ros::Time();
            if (stop_required) {
                sendStopTracking(true);
            } else {
                resetPointTrackingState();
            }
            ROS_DEBUG_THROTTLE(1.0,
                               "Target lost (state=%d). Stop tracking and hold current gimbal position.",
                               current_state);
            last_state = current_state;
            return;
        }

        last_valid_target_error_time_ = now;

        const bool point_tracking_was_inactive = !point_tracking_active_;
        const bool recovered_from_lost = (last_state == 1);
        const bool tracker_reinitializing = (current_state == 2 && last_state != 2);
        if (recovered_from_lost || point_tracking_was_inactive || tracker_reinitializing || target_error_resumed) {
            startTargetTrackingIfReady(true);
            scheduleTargetTrackingRearm();
        } else {
            startTargetTrackingIfReady();
        }
        if (!point_tracking_active_) {
            last_state = current_state;
            return;
        }
        
        last_state = current_state;
        // 使用PID控制器计算速度命令
        double yaw_speed = error_x;      // X误差 -> Yaw速度
        double pitch_speed = -error_y; // Y误差 -> Pitch速度(负向)
        //ROS_INFO("PID Output - Yaw Speed: %.2f, Pitch Speed: %.2f", yaw_speed, pitch_speed);
        
        // 转换为int16 (乘以10提高分辨率: 分辨率0.1)
        int16_t yaw_cmd = static_cast<int16_t>(std::round(yaw_speed));
        int16_t pitch_cmd = static_cast<int16_t>(std::round(pitch_speed));
        
        // 发送云台搜索命令(速度控制)
        //sendGimbalSearch(yaw_cmd, pitch_cmd);
        
        //yaw_cmd = 50;
        //pitch_cmd = 50;
        if (current_state == 2){
            sendGimbalSearch(yaw_cmd, pitch_cmd, 0, msg->w);
        }else{
            sendGimbalSearch(yaw_cmd, pitch_cmd, msg->z, msg->w);
        }

        // ROS_INFO("Error(%.1f,%.1f) -> PID Speed(%d,%d) (0.1deg/s)",
        //          error_x, error_y, yaw_cmd, pitch_cmd);
    }
    
    void sendGimbalSearch(int16_t yaw_speed, int16_t pitch_speed, uint8_t lost, uint8_t camera) {
        if (serial_fd_ < 0) return;
        
        GimbalProtocol proto;
        //if (camera==1)
        //   camera=5;
        //else
        //   camera=1;
        camera = camera + 1;
        //camera = 2;
        auto cmd = proto.buildGimbalSearch(yaw_speed, pitch_speed, lost, camera);
        
        const bool sent = writeFullFrame(cmd, "Failed to write gimbal tracking error command to serial port");

        if (sent) {
            ROS_INFO("Sent external tracking input (0x4F): target_x=%d, target_y=%d, lost=%u, camera=%u, bytes=%zu, frame=[%s]",
                     yaw_speed,
                     pitch_speed,
                     static_cast<unsigned>(lost),
                     static_cast<unsigned>(camera),
                     cmd.size(),
                     formatFrameHex(cmd).c_str());
        } else {
            ROS_ERROR("Failed to write complete external tracking input (0x4F): target_x=%d, target_y=%d, lost=%u, camera=%u, bytes=%zu, frame=[%s]",
                      yaw_speed,
                      pitch_speed,
                      static_cast<unsigned>(lost),
                      static_cast<unsigned>(camera),
                      cmd.size(),
                      formatFrameHex(cmd).c_str());
        }
    }

    void sendTrackingLoopParams(const char* label, int lens_id_param, int p_param, int i_param,
                                int d_param, int integral_limit_param, int output_limit_param) {
        if (serial_fd_ < 0) return;

        const uint8_t lens_id = static_cast<uint8_t>(clampInt(lens_id_param, 0, 3));
        const uint16_t p = static_cast<uint16_t>(clampInt(p_param, 0, 10000));
        const uint16_t i = static_cast<uint16_t>(clampInt(i_param, 0, 10000));
        const uint16_t d = static_cast<uint16_t>(clampInt(d_param, 0, 10000));
        const uint8_t integral_limit =
            static_cast<uint8_t>(clampInt(integral_limit_param, 0, 100));
        const uint8_t output_limit =
            static_cast<uint8_t>(clampInt(output_limit_param, 0, 100));

        GimbalProtocol proto;
        auto cmd = proto.buildTrackingLoopParams(tracking_loop_set_params_, lens_id, p, i, d,
                                                 integral_limit, output_limit);
        ssize_t n = write(serial_fd_, cmd.data(), cmd.size());
       

        //debug
        //printf("Tracking loop params cmd (%zu bytes):", cmd.size());
        // for (uint8_t byte : cmd) {
        //     printf(" %02X", byte);
        // }
        // printf("\n");


        if (n == static_cast<ssize_t>(cmd.size())) {
            ROS_DEBUG("Sent %s tracking loop params (0xB3): mode=%s, lens=%u, P=%u, I=%u, D=%u, integral_limit=%u, output_limit=%u",
                     label,
                     tracking_loop_set_params_ ? "set" : "read",
                     lens_id, p, i, d, integral_limit, output_limit);
        } else {
            ROS_ERROR("Failed to write tracking loop params to serial port");
        }
    }

    int clampInt(int value, int min_val, int max_val) {
        return std::max(min_val, std::min(value, max_val));
    }
    
    double clamp(double value, double min_val, double max_val) const {
        if (value < min_val) return min_val;
        if (value > max_val) return max_val;
        return value;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "gimbal_tracking_node");
    ros::NodeHandle nh("~");
    
    GimbalTrackingNode tracker(nh);
    
    // 50Hz控制周期
    ros::Rate rate(50);
    
    while (ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }
    
    return 0;
}

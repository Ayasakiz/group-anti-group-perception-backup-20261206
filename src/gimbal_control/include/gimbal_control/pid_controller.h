#ifndef GIMBAL_CONTROL_PID_CONTROLLER_H
#define GIMBAL_CONTROL_PID_CONTROLLER_H

#include <cmath>
#include <ros/ros.h>
#include <algorithm>

/**
 * PID控制器类
 * 功能：实现标准PID控制器，支持积分抗饱和、微分滤波等高级特性
 * 输入：目标误差(error)
 * 输出：控制量(control output)
 */
class PIDController {
public:
    PIDController() 
        : kp_(1.0), ki_(0.0), kd_(0.0), 
          max_output_(100.0), min_output_(-100.0),
          prev_error_(0.0), integral_(0.0),
          filtered_derivative_(0.0),
          integral_max_(50.0), integral_min_(-50.0),
          last_time_(ros::Time::now()),
          use_derivative_filter_(true),
          derivative_filter_coeff_(0.1) {
    }
    
    /**
     * 设置PID参数
     */
    void setGains(double kp, double ki, double kd) {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }
    
    /**
     * 设置输出限制
     */
    void setOutputLimits(double min_val, double max_val) {
        min_output_ = min_val;
        max_output_ = max_val;
        // 积分限制通常是输出限制的50%，防止积分饱和
        integral_max_ = max_val * 0.5;
        integral_min_ = min_val * 0.5;
    }
    
    /**
     * 设置积分限制（抗饱和）
     */
    void setIntegralLimits(double min_val, double max_val) {
        integral_min_ = min_val;
        integral_max_ = max_val;
    }
    
    /**
     * 启用/禁用微分滤波
     * 微分滤波可以减少噪声对微分项的影响
     */
    void setDerivativeFilter(bool enable, double filter_coeff = 0.1) {
        use_derivative_filter_ = enable;
        derivative_filter_coeff_ = clamp(filter_coeff, 0.0, 1.0);
    }
    
    /**
     * 重置控制器状态
     */
    void reset() {
        prev_error_ = 0.0;
        integral_ = 0.0;
        filtered_derivative_ = 0.0;
        last_time_ = ros::Time::now();
    }
    
    /**
     * 计算PID输出
     * @param error 当前误差
     * @return 控制输出
     */
    double update(double error) {
        ros::Time now = ros::Time::now();
        double dt = (now - last_time_).toSec();
        last_time_ = now;
        
        // 防止时间异常
        if (dt <= 0.0 || dt > 1.0) {
            dt = 0.02;  // 默认50Hz更新
        }
        
        // P项：比例控制
        double p_term = kp_ * error;
        
        // I项：积分控制（抗饱和）
        integral_ += ki_ * error * dt;
        integral_ = clamp(integral_, integral_min_, integral_max_);
        double i_term = integral_;
        
        // D项：微分控制（带滤波）
        double derivative = (error - prev_error_) / dt;
        
        if (use_derivative_filter_) {
            // 一阶低通滤波器
            filtered_derivative_ = derivative_filter_coeff_ * derivative + 
                                   (1.0 - derivative_filter_coeff_) * filtered_derivative_;
            derivative = filtered_derivative_;
        }
        
        double d_term = kd_ * derivative;
        
        // 合成控制输出
        double output = p_term + i_term + d_term;

        ROS_DEBUG("P Term: %.3f, I Term: %.3f, D Term: %.3f, Output: %.3f", p_term, i_term, d_term, output);
        
        // 限制输出范围
        output = clamp(output, min_output_, max_output_);
        
        // 保存当前误差用于下次计算
        prev_error_ = error;
        
        return output;
    }
    
    /**
     * 获取当前的P/I/D各项值（用于调试）
     */
    struct DebugInfo {
        double p_term;
        double i_term;
        double d_term;
        double total_output;
        double integral;
        double error;
    };
    
    /**
     * 获取调试信息
     */
    DebugInfo getDebugInfo(double error) {
        ros::Time now = ros::Time::now();
        double dt = (now - last_time_).toSec();
        if (dt <= 0.0 || dt > 1.0) dt = 0.1;
        
        DebugInfo info;
        info.error = error;
        info.p_term = kp_ * error;
        info.i_term = integral_;
        
        double derivative = (error - prev_error_) / dt;
        if (use_derivative_filter_) {
            double filtered = derivative_filter_coeff_ * derivative + 
                            (1.0 - derivative_filter_coeff_) * filtered_derivative_;
            info.d_term = kd_ * filtered;
        } else {
            info.d_term = kd_ * derivative;
        }
        
        info.total_output = info.p_term + info.i_term + info.d_term;
        info.integral = integral_;
        
        return info;
    }
    
private:
    // PID系数
    double kp_;
    double ki_;
    double kd_;
    
    // 输出限制
    double max_output_;
    double min_output_;
    
    // 状态变量
    double prev_error_;
    double integral_;
    double filtered_derivative_;
    
    // 积分抗饱和限制
    double integral_max_;
    double integral_min_;
    
    // 时间
    ros::Time last_time_;
    
    // 微分滤波
    bool use_derivative_filter_;
    double derivative_filter_coeff_;  // 低通滤波系数 (0-1)
    
    /**
     * 限制数值在指定范围内
     */
    double clamp(double value, double min_val, double max_val) {
        if (value < min_val) return min_val;
        if (value > max_val) return max_val;
        return value;
    }
};

#endif  // GIMBAL_CONTROL_PID_CONTROLLER_H

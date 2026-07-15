#ifndef GIMBAL_CONTROL_GIMBAL_DRIVER_H
#define GIMBAL_CONTROL_GIMBAL_DRIVER_H

#include <vector>
#include <cstdint>
#include <memory>
#include <string>
#include <termios.h>

// Forward declaration of protocol interface
class GimbalProtocol;

/**
 * 云台驱动类
 * 功能：管理串口通信和云台控制协议
 */
class GimbalDriver {
public:
    enum class ProtocolType {
        SIMPLE_ASCII,
        ASCII,
        PELCO_D,
        CUSTOM_BINARY
    };
    
    /**
     * 构造函数
     * @param port 串口设备路径 (如 /dev/ttyUSB0)
     * @param baudrate 波特率
     * @param protocol_type 协议类型
     */
    GimbalDriver(const std::string& port, int baudrate, 
                 ProtocolType protocol_type = ProtocolType::CUSTOM_BINARY);
    ~GimbalDriver();
    
    /**
     * 初始化驱动
     * @return 成功返回true
     */
    bool initialize();
    
    /**
     * 关闭驱动
     */
    void shutdown();
    
    /**
     * 设置云台位置 (绝对位置控制)
     * @param pan 水平位置 (-90 ~ 90 度)
     * @param tilt 垂直位置 (-90 ~ 90 度)
     * @return 成功返回true
     */
    bool setPanTilt(double pan, double tilt);
    
    /**
     * 设置云台速度 (速度控制)
     * @param yaw_speed_dps Yaw轴速度 (度/秒)
     * @param pitch_speed_dps Pitch轴速度 (度/秒)
     * @return 成功返回true
     */
    bool setPanTiltSpeed(double yaw_speed_dps, double pitch_speed_dps);
    
    /**
     * 停止云台
     * @return 成功返回true
     */
    bool stopGimbal();
    
    /**
     * 设置协议类型
     */
    void setProtocol(ProtocolType protocol_type);
    
    /**
     * 获取协议名称
     */
    std::string getProtocolName() const;
    
    /**
     * 获取当前连接状态
     */
    bool isConnected() const { return connected_; }
    
    /**
     * 获取当前云台位置
     */
    void getCurrentPanTilt(double& pan, double& tilt) const {
        pan = current_pan_;
        tilt = current_tilt_;
    }

private:
    std::string port_;
    int baudrate_;
    int serial_fd_;
    bool connected_;
    
    double current_pan_;
    double current_tilt_;
    
    std::unique_ptr<GimbalProtocol> protocol_;
    
    /**
     * 打开串口
     */
    bool openSerialPort();
    
    /**
     * 关闭串口
     */
    void closeSerialPort();
    
    /**
     * 发送命令到云台
     */
    bool sendCommand(const std::vector<uint8_t>& cmd);
    
    /**
     * 从云台读取响应
     */
    std::vector<uint8_t> readResponse();
    
    /**
     * 波特率转换
     */
    speed_t baudrateToFlag(int baudrate) const;
    
    /**
     * 创建协议对象
     */
    void createProtocol(ProtocolType protocol_type);
};

#endif  // GIMBAL_CONTROL_GIMBAL_DRIVER_H

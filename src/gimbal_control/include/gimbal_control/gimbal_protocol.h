#ifndef GIMBAL_PROTOCOL_H
#define GIMBAL_PROTOCOL_H

#include <ros/ros.h>
#include <cstdint>
#include <vector>
#include <cstring>
#include <ctime>
#include <cmath>
#include <algorithm>

/**
 * 云台控制协议 - 二进制格式
 * 帧格式: [同步码1][同步码2][控制信息][参数X_H][参数X_L][参数Y_H][参数Y_L][参数3][变焦速率][保留6字节][校验和]
 * 总长: 16字节
 */
class GimbalProtocol {
public:
    // 协议常量
    static constexpr uint8_t SYNC_BYTE1 = 0xEB;
    static constexpr uint8_t SYNC_BYTE2 = 0x90;
    static constexpr uint8_t FRAME_LENGTH = 16;
    
    
    // 控制信息(命令代码)
    enum class ControlCmd : uint8_t {
        EMPTY = 0x00,                  // 空指令
        VISIBLE_LIGHT_1 = 0x01,        // 可见光1
        VISIBLE_LIGHT_2 = 0x02,        // 可见光2
        INFRARED_1 = 0x03,             // 红外1
        INFRARED_2 = 0x04,             // 红外2
        IMAGE_ENHANCE_ON = 0x05,       // 图像增强开
        IMAGE_ENHANCE_OFF = 0x06,      // 图像增强关
        TARGET_DETECT_ON = 0x07,       // 目标识别开
        TARGET_DETECT_OFF = 0x08,      // 目标识别关
        STORAGE_ON = 0x09,             // 存储开
        STORAGE_OFF = 0x0A,            // 存储关
        POINT_TRACKING = 0x0D,         // 指点跟踪(X,Y坐标)
        STOP_TRACKING = 0x0E,          // 停止跟踪
        AUTO_LOCK = 0x0F,              // 发现目标自动锁定
        SEMI_AUTO_LOCK = 0x10,         // 发现目标半自动锁定
        INFRARED_WHITE_HOT = 0x11,     // 红外白热
        INFRARED_BLACK_HOT = 0x12,     // 红外黑热
        TRACK_ALGO_ADAPTIVE = 0x13,    // 跟踪算法-自适应
        TRACK_ALGO_PERSON = 0x14,      // 跟踪算法-人员
        TRACK_ALGO_VEHICLE = 0x15,     // 跟踪算法-车辆
        TRACK_ALGO_BUILDING = 0x16,    // 跟踪算法-建筑
        GIMBAL_SEARCH = 0x24,          // 云台搜索
        ZOOM_COMMAND = 0x25,           // 变焦指令
        SPECIFY_FRAME_ANGLE = 0x26,    // 指定框架角度
        MOTOR_ON = 0x27,               // 开电机
        MOTOR_OFF = 0x28,              // 关电机
        STOP_FOLLOW = 0x29,            // 关跟随
        START_FOLLOW = 0x2A,           // 跟随
        CENTER = 0x2B,                 // 归中
        GYRO_DRIFT_SUPPRESS = 0x2C,    // 抑制陀螺仪漂移
        LASER_ON = 0x2D,               // 开激光测距
        LASER_OFF = 0x2E,              // 关激光测距
        LOCK_MODE = 0x30,              // 电锁模式
        UNLOCK_MODE = 0x31,            // 解除电锁
        PSEUDO_COLOR = 0x50,           // 伪彩
        OSD_ON = 0x51,                 // OSD显示开
        OSD_OFF = 0x52,                // OSD显示关
        LOW_LIGHT_OFF = 0x55,          // 低照度模式关
        LOW_LIGHT_ON = 0x56,           // 低照度模式开
        DIGITAL_ZOOM_ON = 0x58,        // 数字变倍开
        DIGITAL_ZOOM_OFF = 0x59,       // 数字变倍关
        SPECIFY_ZOOM = 0x5A,           // 指定变焦倍数
        PHOTO = 0x5B,                  // 拍照
        FOCUS_MODE = 0x5C,             // 对焦模式
        FOCUS_POS = 0x5D,              // 对焦位置
        SHUTTER_MANUAL = 0x74,         // 红外手动挡快门
        SHUTTER_HOLD_CLOSED = 0x75,    // 红外保持快门关（防灼伤）
        SAVE_FLASH = 0xA0,             // 保存FLASH参数
        FRAME_ZERO_OFFSET = 0xB2,      // 设置/读取框架角零位偏差
        TRACKING_LOOP_PARAMS = 0xB3,   // 设置/读取跟踪闭环参数
        EXTERNAL_TRACKING_INPUT = 0x4F // 外部跟踪模块输入
    };
    
    // 画中画参数
    enum class PictureInPicture : uint8_t {
        CANCEL = 0,
        VISIBLE_1 = 1,
        VISIBLE_2 = 2,
        INFRARED_1 = 3,
        INFRARED_2 = 4
    };
    
public:
    GimbalProtocol() {
        std::memset(frame_, 0, FRAME_LENGTH);
        frame_[0] = SYNC_BYTE1;
        frame_[1] = SYNC_BYTE2;
    }
    
    /**
     * 构建指点跟踪命令 (用于脱靶量跟踪)
     * @param target_x 锁定点横向像素坐标 (相对于图像中心)
     * @param target_y 锁定点纵向像素坐标 (相对于图像中心)
     */
    std::vector<uint8_t> buildPointTracking(int16_t target_x, int16_t target_y) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::POINT_TRACKING);
        setParam16(3, target_x);  // 参数X
        setParam16(5, target_y);  // 参数Y
        updateChecksum();
        return getFrame();
    }

    /**
     * 构建外部跟踪模块输入命令
     * @param target_x 横向脱靶量像素值，图像中心点为0，左负右正
     * @param target_y 纵向脱靶量像素值，图像中心点为0，上正下负
     * @param tracking_status 0为正在跟踪，1为跟踪丢失
     * @param video_source 0为吊舱选择，1为可见1，2为可见2，3为红外1，4为红外2
     */
    std::vector<uint8_t> buildExternalTrackingInput(int16_t target_x, int16_t target_y,
                                                    uint8_t tracking_status,
                                                    uint8_t video_source) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::EXTERNAL_TRACKING_INPUT);
        setParam16(3, target_x);
        setParam16(5, target_y);
        frame_[7] = tracking_status;
        frame_[8] = video_source;
        updateChecksum();
        return getFrame();
    }

    /**
     * 构建设置/读取跟踪闭环参数命令
     * @param set_params false读取，true设置
     * @param lens_id 0：可见1，1：可见2，2：红外1，3：红外2
     * @param p P参数，范围0~10000
     * @param i I参数，范围0~10000
     * @param d D参数，范围0~10000
     * @param integral_limit 积分限制，范围0~100
     * @param output_limit 输出限制，范围0~100
     */
    std::vector<uint8_t> buildTrackingLoopParams(bool set_params, uint8_t lens_id,
                                                 uint16_t p, uint16_t i, uint16_t d,
                                                 uint8_t integral_limit,
                                                 uint8_t output_limit) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::TRACKING_LOOP_PARAMS);
        frame_[3] = set_params ? 1 : 0;
        frame_[4] = lens_id;
        setParamU16(5, p);
        setParamU16(7, i);
        setParamU16(9, d);
        frame_[11] = integral_limit;
        frame_[12] = output_limit;
        updateChecksum();
        return getFrame();
    }

    std::vector<uint8_t> buildFrameZeroOffset(int16_t roll_offset,
                                              int16_t pitch_offset,
                                              int16_t yaw_offset,
                                              uint8_t set_flags) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::FRAME_ZERO_OFFSET);
        setParam16(3, roll_offset);
        setParam16(5, pitch_offset);
        setParam16(7, yaw_offset);
        frame_[9] = set_flags;
        updateChecksum();
        return getFrame();
    }
    
    /**
     * 构建云台搜索命令 (速度控制)
     * @param yaw_speed 方位转速 (单位0.1°/s)，范围-3000~3000
     * @param pitch_speed 俯仰转速 (单位0.1°/s)，范围-3000~3000
     */
    std::vector<uint8_t> buildGimbalVelocitySearch(int16_t yaw_speed, int16_t pitch_speed) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::GIMBAL_SEARCH);
        setParam16(3, yaw_speed);
        setParam16(5, pitch_speed);
        updateChecksum();
        return getFrame();
    }

    /**
     * 构建云台搜索命令 (脱靶量控制)
     * @param target_x 横向脱靶量像素值，图像中心点为0，左负右正
     * @param target_y 纵向脱靶量像素值，图像中心点为0，上正下负
     * @param lost 0为正在跟踪，1为跟踪丢失
     * @param camera 0为吊舱选择，1为可见1，2为可见2，3为红外1，4为红外2
     */
    std::vector<uint8_t> buildGimbalSearch(int16_t target_x, int16_t target_y, uint8_t lost, uint8_t camera) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::EXTERNAL_TRACKING_INPUT);
        setParam16(3, target_x);
        setParam16(5, target_y);
        //unsigned char temp;
        //temp = frame_[3];
        //frame_[3] = frame_[4];
        //frame_[4] = temp;
        //temp = frame_[5];
        //frame_[5] = frame_[6];
        //frame_[6] = temp;
        frame_[7] = lost;
        frame_[8] = camera;
        updateChecksum();
        return getFrame();
    }
    
    /**
     * 构建指定框架角度命令
     * @param yaw_angle 方位角 (单位0.01度)
     * @param pitch_angle 俯仰角 (单位0.01度)
     */
    std::vector<uint8_t> buildSpecifyAngle(int16_t yaw_angle, int16_t pitch_angle) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::SPECIFY_FRAME_ANGLE);
        setParam16(3, yaw_angle);
        setParam16(5, pitch_angle);
        updateChecksum();
        return getFrame();
    }
    
    /**
     * 构建停止跟踪命令
     */
    std::vector<uint8_t> buildStopTracking() {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::STOP_TRACKING);
        updateChecksum();
        return getFrame();
    }
    
    /**
     * 构建变焦指令
     * @param zoom_speed 变焦速率 (-100~+100)
     */
    std::vector<uint8_t> buildZoom(int8_t zoom_speed) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(ControlCmd::ZOOM_COMMAND);
        frame_[8] = static_cast<uint8_t>(zoom_speed);
        updateChecksum();
        return getFrame();
    }
    
    /**
     * 构建简单命令 (无参数)
     */
    std::vector<uint8_t> buildSimpleCommand(ControlCmd cmd) {
        clearParams();
        frame_[2] = static_cast<uint8_t>(cmd);
        updateChecksum();
        return getFrame();
    }

    // 数引命令(0x3A): latitude/longitude in 1e-7 degree, altitude in 0.2 m.
    std::vector<uint8_t> buildGeoGuidance(uint8_t status, double latitude_deg,
                                          double longitude_deg, double altitude_m) const {
        std::vector<uint8_t> frame(FRAME_LENGTH, 0);
        frame[0] = SYNC_BYTE1;
        frame[1] = SYNC_BYTE2;
        frame[2] = 0x3A;
        frame[3] = status;
        setInt32(frame, 4, scaledSigned(latitude_deg, 1e7));
        setInt32(frame, 8, scaledSigned(longitude_deg, 1e7));
        setUint16(frame, 12, scaledUnsigned(altitude_m, 5.0));
        updateChecksum(frame);
        return frame;
    }

    // 载机信息协议1(EB 91), required by the pendant for geo guidance.
    std::vector<uint8_t> buildAircraftInfo(double roll_rad, double pitch_rad,
                                            double yaw_rad, double latitude_deg,
                                            double longitude_deg, double altitude_m,
                                            const ros::Time& stamp) const {
        std::vector<uint8_t> frame(32, 0);
        frame[0] = SYNC_BYTE1;
        frame[1] = 0x91;
        static constexpr double RAD_TO_DEG = 57.2957795130823208768;
        setInt16(frame, 2, scaledSigned(roll_rad * RAD_TO_DEG, 100.0));
        setInt16(frame, 4, scaledSigned(pitch_rad * RAD_TO_DEG, 100.0));
        setInt16(frame, 6, scaledSigned(yaw_rad * RAD_TO_DEG, 100.0));
        setInt32(frame, 8, scaledSigned(latitude_deg, 1e7));
        setInt32(frame, 12, scaledSigned(longitude_deg, 1e7));
        setUint16(frame, 16, scaledUnsigned(altitude_m, 5.0));
        setUint16(frame, 18, 0);

        const ros::Time t = stamp.isZero() ? ros::Time::now() : stamp;
        const std::time_t seconds = static_cast<std::time_t>(t.sec);
        std::tm utc{};
        gmtime_r(&seconds, &utc);
        frame[20] = static_cast<uint8_t>((utc.tm_year + 1900) - 2000);
        frame[21] = static_cast<uint8_t>(utc.tm_mon + 1);
        frame[22] = static_cast<uint8_t>(utc.tm_mday);
        frame[23] = static_cast<uint8_t>(utc.tm_hour);
        frame[24] = static_cast<uint8_t>(utc.tm_min);
        frame[25] = static_cast<uint8_t>(utc.tm_sec);
        frame[26] = static_cast<uint8_t>(t.nsec / 10000000U);
        updateChecksum(frame);
        return frame;
    }
    
    /**
     * 获取当前帧数据
     */
    std::vector<uint8_t> getFrame() const {
        return std::vector<uint8_t>(frame_, frame_ + FRAME_LENGTH);
    }
    
    /**
     * 打印帧数据 (调试用)
     */
    void printFrame() const {
    }
    
private:
    uint8_t frame_[FRAME_LENGTH];
    
    void setParam16(int offset, int16_t value) {
        //frame_[offset] = (value >> 8) & 0xFF;      // 高字节
        //frame_[offset + 1] = value & 0xFF;          // 低字节
        
        frame_[offset+1] = (value >> 8) & 0xFF;      // 高字节
        frame_[offset] = value & 0xFF;          // 低字节
    }
    
    int16_t getParam16(int offset) const {
        int16_t value = (frame_[offset] << 8) | frame_[offset + 1];
        return value;
    }

    void setParamU16(int offset, uint16_t value) {
        frame_[offset + 1] = (value >> 8) & 0xFF;
        frame_[offset] = value & 0xFF;
    }

    void clearParams() {
        std::memset(&frame_[3], 0, FRAME_LENGTH - 4);
    }
    
    void updateChecksum() {
        uint8_t sum = 0;
        // 从第0字节开始相加，取低8位
        for (int i = 0; i < FRAME_LENGTH - 1; i++) {
            sum += frame_[i];
        }
        frame_[FRAME_LENGTH - 1] = sum & 0xFF;
    }

    static int64_t scaledSigned(double value, double scale) {
        if (!std::isfinite(value)) return 0;
        const double scaled = std::round(value * scale);
        return static_cast<int64_t>(std::max<double>(-2147483648.0,
            std::min<double>(2147483647.0, scaled)));
    }

    static uint16_t scaledUnsigned(double value, double scale) {
        if (!std::isfinite(value) || value <= 0.0) return 0;
        return static_cast<uint16_t>(std::max<double>(0.0,
            std::min<double>(65535.0, std::round(value * scale))));
    }

    static void setInt16(std::vector<uint8_t>& frame, int offset, int64_t value) {
        const int16_t v = static_cast<int16_t>(std::max<int64_t>(-32768, std::min<int64_t>(32767, value)));
        frame[offset] = static_cast<uint8_t>(v & 0xff);
        frame[offset + 1] = static_cast<uint8_t>((v >> 8) & 0xff);
    }

    static void setInt32(std::vector<uint8_t>& frame, int offset, int64_t value) {
        const int32_t v = static_cast<int32_t>(value);
        for (int i = 0; i < 4; ++i) frame[offset + i] = static_cast<uint8_t>((v >> (8 * i)) & 0xff);
    }

    static void setUint16(std::vector<uint8_t>& frame, int offset, uint16_t value) {
        frame[offset] = static_cast<uint8_t>(value & 0xff);
        frame[offset + 1] = static_cast<uint8_t>((value >> 8) & 0xff);
    }

    static void updateChecksum(std::vector<uint8_t>& frame) {
        uint8_t sum = 0;
        for (size_t i = 0; i + 1 < frame.size(); ++i) sum += frame[i];
        frame.back() = sum;
    }
};

#endif // GIMBAL_PROTOCOL_H

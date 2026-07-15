#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Vector3.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core/utils/logger.hpp>
#include <string>
#include <sstream>
#include <thread>
#include <mutex>
#include <atomic>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>

std::string v4l2_pipeline(const std::string& device,
                          const std::string& source_backend,
                          const std::string& v4l2_io_mode,
                          int cap_buffers,
                          const std::string& pixel_format,
                          int capture_width,
                          int capture_height,
                          int output_width,
                          int output_height,
                          int framerate) {
    std::stringstream ss;
    if (source_backend == "nvv4l2" || source_backend == "nvv4l2camerasrc") {
        ss << "nvv4l2camerasrc device=" << device
           << " cap-buffers=" << cap_buffers << " ! "
           << "video/x-raw(memory:NVMM),format=" << pixel_format
           << ",width=" << capture_width
           << ",height=" << capture_height
           << ",framerate=" << framerate << "/1 ! ";
    } else {
        ss << "v4l2src device=" << device << " do-timestamp=true";
        if (!v4l2_io_mode.empty() && v4l2_io_mode != "auto") {
            ss << " io-mode=" << v4l2_io_mode;
        }
        ss << " ! "
           << "video/x-raw,format=" << pixel_format
           << ",width=" << capture_width
           << ",height=" << capture_height
           << ",framerate=" << framerate << "/1 ! ";
    }

    ss << "nvvidconv interpolation-method=0 ! "
       << "video/x-raw,format=BGRx,width=" << output_width
       << ",height=" << output_height << " ! "
       << "videoconvert ! video/x-raw,format=BGR ! "
       << "appsink max-buffers=1 drop=true sync=false";
    return ss.str();
}

// 全局变量用于存储云台遥测数据
std::mutex telemetry_mutex;
geometry_msgs::Vector3 latest_angles;
geometry_msgs::Vector3 latest_rates;
std::atomic<bool> keep_reading_serial(true);
bool telemetry_valid = false;

void serialThreadFunc(std::string port_name, int baudrate) {
    int fd = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0) {
        ROS_ERROR("Failed to open serial port %s", port_name.c_str());
        return;
    }

    struct termios options;
    tcgetattr(fd, &options);
    
    speed_t speed;
    switch(baudrate) {
        case 9600: speed = B9600; break;
        case 19200: speed = B19200; break;
        case 38400: speed = B38400; break;
        case 57600: speed = B57600; break;
        case 115200: speed = B115200; break;
        default: speed = B115200; break;
    }
    
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);
    
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_oflag &= ~OPOST;
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_iflag &= ~(INLCR | ICRNL | IGNCR);
    
    tcsetattr(fd, TCSANOW, &options);
    fcntl(fd, F_SETFL, 0);

    uint8_t buffer[1024];
    std::vector<uint8_t> data_buf;

    ROS_INFO("Serial telemetry thread started on %s at %d baud", port_name.c_str(), baudrate);

    while (keep_reading_serial) {
        int n = read(fd, buffer, sizeof(buffer));
        if (n > 0) {
            data_buf.insert(data_buf.end(), buffer, buffer + n);
            while (data_buf.size() >= 32) {
                // 寻找帧头 0xEE 0x16
                if (data_buf[0] == 0xEE && data_buf[1] == 0x16) {
                    // 校验和
                    uint8_t sum = 0;
                    for (int i = 0; i < 31; ++i) sum += data_buf[i];
                    
                    if (sum == data_buf[31]) {
                        // 解析数据
                        int16_t roll_raw = data_buf[10] | (data_buf[11] << 8);
                        int16_t pitch_raw = data_buf[12] | (data_buf[13] << 8);
                        int16_t yaw_raw = data_buf[14] | (data_buf[15] << 8);

                        int16_t roll_rate_raw = data_buf[20] | (data_buf[21] << 8);
                        int16_t pitch_rate_raw = data_buf[22] | (data_buf[23] << 8);
                        int16_t yaw_rate_raw = data_buf[24] | (data_buf[25] << 8);

                        std::lock_guard<std::mutex> lock(telemetry_mutex);
                        // 0.01度 转 弧度
                        latest_angles.x = roll_raw * 0.01 * M_PI / 180.0;
                        latest_angles.y = yaw_raw * 0.01 * M_PI / 180.0;
                        latest_angles.z = pitch_raw * 0.01 * M_PI / 180.0;

                        latest_rates.x = roll_rate_raw * 0.01 * M_PI / 180.0;
                        latest_rates.y = yaw_rate_raw * 0.01 * M_PI / 180.0;
                        latest_rates.z = pitch_rate_raw * 0.01 * M_PI / 180.0;
                        telemetry_valid = true;

                        data_buf.erase(data_buf.begin(), data_buf.begin() + 32);
                    } else {
                        data_buf.erase(data_buf.begin());
                    }
                } else {
                    data_buf.erase(data_buf.begin());
                }
            }
        } else {
            usleep(1000); // 1ms
        }
    }
    close(fd);
}

int main(int argc, char** argv) {
    // 在 ROS 和 OpenCV 初始化之前，强制清除当前进程的显示环境变量
    // 强制底层的 EGLStream 进入无头（Headless）模式
    unsetenv("DISPLAY");
    unsetenv("WAYLAND_DISPLAY");
    cv::utils::logging::setLogLevel(cv::utils::logging::LOG_LEVEL_ERROR);
    ros::init(argc, argv, "dual_camera_node");
    ros::NodeHandle nh("~");

    int sensor_id;
    int width, height, fps;
    int capture_width, capture_height;
    bool enable_gimbal_telemetry;
    std::string video_device;
    std::string source_backend;
    std::string v4l2_io_mode;
    std::string pixel_format;
    std::string serial_port;
    int cap_buffers;
    int baudrate;

    nh.param("sensor_id", sensor_id, 0);
    nh.param("width", width, 1920);
    nh.param("height", height, 1080);
    nh.param("capture_width", capture_width, 1920);
    nh.param("capture_height", capture_height, 1080);
    nh.param("fps", fps, 60);
    nh.param("enable_gimbal_telemetry", enable_gimbal_telemetry, false);
    nh.param<std::string>("video_device", video_device, "/dev/video0");
    nh.param<std::string>("source_backend", source_backend, "v4l2");
    nh.param<std::string>("v4l2_io_mode", v4l2_io_mode, "auto");
    nh.param("cap_buffers", cap_buffers, 8);
    nh.param<std::string>("pixel_format", pixel_format, "UYVY");
    nh.param<std::string>("serial_port", serial_port, "/dev/ttyUSB0");
    nh.param("baudrate", baudrate, 115200);

    if (cap_buffers < 2) {
        cap_buffers = 2;
    } else if (cap_buffers > 16) {
        cap_buffers = 16;
    }

    std::string pipeline = v4l2_pipeline(
        video_device, source_backend, v4l2_io_mode, cap_buffers,
        pixel_format, capture_width, capture_height, width, height, fps);
    ROS_INFO("Using pipeline: %s", pipeline.c_str());

    cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);
    if (!cap.isOpened()) {
        ROS_ERROR("Failed to open camera device=%s", video_device.c_str());
        return -1;
    }

    image_transport::ImageTransport it(nh);
    image_transport::Publisher pub = it.advertise("image_raw", 1);

    // 维持原始的 Vector3 类型，兼容下游节点
    ros::Publisher pub_angles = nh.advertise<geometry_msgs::Vector3>("/flight/frame_angles_p", 10);
    ros::Publisher pub_rates = nh.advertise<geometry_msgs::Vector3>("/flight/dframe_angles", 10);
    
    std::thread* serial_thread = nullptr;

    if (enable_gimbal_telemetry) {
        serial_thread = new std::thread(serialThreadFunc, serial_port, baudrate);
        ROS_INFO("Camera %d is set to publish synchronized gimbal telemetry.", sensor_id);
    }

    cv::Mat frame;
    sensor_msgs::ImagePtr msg;
    ros::Rate rate(fps);

    ROS_INFO("Camera %d started", sensor_id);

    int fail_count = 0;
    while (nh.ok()) {
        cap >> frame;
        if (!frame.empty()) {
            fail_count = 0;
            std::string encoding = "bgr8";
            if (frame.type() == CV_8UC4) {
                encoding = "bgra8";
            }

            // 打包并发布图像
            msg = cv_bridge::CvImage(std_msgs::Header(), encoding, frame).toImageMsg();
            msg->header.stamp = ros::Time::now(); // 图像依然保留时间戳
            
            std::stringstream frame_id_ss;
            frame_id_ss << "camera_frame_" << sensor_id;
            msg->header.frame_id = frame_id_ss.str();
            pub.publish(msg);
            
            // 【软同步核心】在图像发出的同一瞬间，直接将最新的云台角度以原格式抛出
            // 因为被包裹在同一个帧处理循环中，所以它的发布频率会被相机帧率（如60Hz）严格卡住
            if (enable_gimbal_telemetry && telemetry_valid) {
                std::lock_guard<std::mutex> lock(telemetry_mutex);
                pub_angles.publish(latest_angles);
                pub_rates.publish(latest_rates);
            }
            
        } else {
            ROS_WARN("Camera %d: Failed to capture frame", sensor_id);
            fail_count++;
            if (fail_count > 30) {
                ROS_ERROR("Camera %d: Too many failures, attempting to restart...", sensor_id);
                cap.release();
                ros::Duration(1.0).sleep();
                cap.open(pipeline, cv::CAP_GSTREAMER);
                if (cap.isOpened()) {
                    ROS_INFO("Camera %d: Restarted successfully", sensor_id);
                    fail_count = 0;
                } else {
                    ROS_ERROR("Camera %d: Restart failed", sensor_id);
                }
            }
        }
        ros::spinOnce();
    }

    if (enable_gimbal_telemetry) {
        keep_reading_serial = false;
        if (serial_thread && serial_thread->joinable()) {
            serial_thread->join();
            delete serial_thread;
        }
    }
    cap.release();
    return 0;
}

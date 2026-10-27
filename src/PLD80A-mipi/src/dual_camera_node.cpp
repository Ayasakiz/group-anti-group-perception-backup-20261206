#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core/utils/logger.hpp>
#include <string>
#include <sstream>
#include "shm_image_writer.h"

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
       << "nvvideoconvert compute-hw=1 ! video/x-raw,format=BGR ! "
       << "appsink max-buffers=1 drop=true sync=false";
    return ss.str();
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
    std::string video_device;
    std::string source_backend;
    std::string v4l2_io_mode;
    std::string pixel_format;
    int cap_buffers;

    nh.param("sensor_id", sensor_id, 0);
    nh.param("width", width, 1920);
    nh.param("height", height, 1080);
    nh.param("capture_width", capture_width, 1920);
    nh.param("capture_height", capture_height, 1080);
    nh.param("fps", fps, 60);
    nh.param<std::string>("video_device", video_device, "/dev/video0");
    nh.param<std::string>("source_backend", source_backend, "v4l2");
    nh.param<std::string>("v4l2_io_mode", v4l2_io_mode, "auto");
    nh.param("cap_buffers", cap_buffers, 8);
    nh.param<std::string>("pixel_format", pixel_format, "UYVY");

    bool use_shm;
    nh.param("use_shm", use_shm, false);
    std::string shm_name;
    nh.param<std::string>("shm_name", shm_name, "tracker_img_shm");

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

    // Shared memory transport (zero serialization, matches Python ShmImageSubscriber)
    ShmImageWriter* shm_writer = nullptr;
    if (use_shm) {
        shm_writer = new ShmImageWriter("image_raw", shm_name, width, height, 3);
        if (!shm_writer->valid()) {
            ROS_WARN("Failed to init shared memory writer, falling back to ROS Image");
            delete shm_writer;
            shm_writer = nullptr;
        }
    }

    cv::Mat frame;
    // Pre-allocate a reusable Image message to avoid per-frame allocation
    sensor_msgs::ImagePtr msg(new sensor_msgs::Image());
    msg->encoding = "bgr8";
    msg->is_bigendian = 0;
    msg->step = width * 3;
    msg->data.resize(width * height * 3);
    const std::string frame_id = "camera_frame_" + std::to_string(sensor_id);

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

            if (shm_writer && shm_writer->valid()) {
                // Shared memory path: zero serialization
                int channels = frame.channels();
                shm_writer->publish(frame.data, frame.rows, frame.cols, channels);
            } else {
                // ROS Image path (fallback)
                msg->header.stamp = ros::Time::now();
                msg->header.frame_id = frame_id;
                msg->height = frame.rows;
                msg->width = frame.cols;
                msg->step = frame.step;
                msg->encoding = encoding;
                size_t data_size = frame.total() * frame.elemSize();
                if (msg->data.size() != data_size) {
                    msg->data.resize(data_size);
                }
                memcpy(msg->data.data(), frame.data, data_size);
                pub.publish(msg);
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

    if (shm_writer) {
        delete shm_writer;
    }
    cap.release();
    return 0;

}

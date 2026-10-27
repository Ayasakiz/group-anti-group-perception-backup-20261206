#include <ros/ros.h>
#include <std_msgs/UInt64.h>
#include <std_msgs/Float32MultiArray.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <thread>
#include "shm_image_writer.h"

#include <sensor_msgs/Image.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <atomic>
#include <string>
int main(int argc, char** argv) {
    ros::init(argc, argv, "video_publisher");
    ros::NodeHandle nh("~");

    // Minimal arg parsing: video_publisher <video> [--topic ...] [--fps ...] ...
    // Or use ROS params for convenience.
    std::string video_path;
    nh.param<std::string>("video", video_path, "");

    // Parse positional arg if video not set via param
    for (int i = 1; i < argc; i++) {
        std::string a(argv[i]);
        if (a == "--help" || a == "-h") {
            printf("Usage: video_publisher <video_file> [--topic T] [--fps F] [--loop] "
                   "[--max-frames N] [--start-delay S] [--use-shm] [--shm-name N] "
                   "[--ack-topic T] [--ack-timeout S]\n");
            return 0;
        }
        if (!a.empty() && a[0] != '-' && video_path.empty()) {
            video_path = a;
        }
    }

    std::string topic;
    nh.param<std::string>("topic", topic, "/camera1/camera_node/image_raw");

    double fps;
    nh.param("fps", fps, 60.0);

    bool loop;
    nh.param("loop", loop, false);

    int max_frames;
    nh.param("max_frames", max_frames, 0);

    double start_delay;
    nh.param("start_delay", start_delay, 5.0);

    bool use_shm;
    nh.param("use_shm", use_shm, false);

    std::string shm_name;
    nh.param<std::string>("shm_name", shm_name, "tracker_img_shm");

    std::string ack_topic;
    nh.param<std::string>("ack_topic", ack_topic, "");

    double ack_timeout;
    nh.param("ack_timeout", ack_timeout, 3.0);

    if (video_path.empty()) {
        ROS_ERROR("No video file specified");
        return -1;
    }

    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        ROS_ERROR("Cannot open video: %s", video_path.c_str());
        return -1;
    }

    int src_w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
    int src_h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    int nframes = (int)cap.get(cv::CAP_PROP_FRAME_COUNT);
    double src_fps = cap.get(cv::CAP_PROP_FPS);
    ROS_INFO("video=%s  %dx%d  %d frames  src_fps=%.1f",
             video_path.c_str(), src_w, src_h, nframes, src_fps);

    // Wait for tracker to load
    ROS_INFO("Waiting %.1fs for tracker model to load...", start_delay);
    ros::Duration(start_delay).sleep();

    // Set up publisher (shm or ros image)
    image_transport::ImageTransport it(nh);
    image_transport::Publisher img_pub;
    ShmImageWriter* shm_writer = nullptr;

    if (use_shm) {
        shm_writer = new ShmImageWriter(topic, shm_name, src_w, src_h, 3);
        if (!shm_writer->valid()) {
            ROS_WARN("Failed to init shm writer, falling back to ROS Image");
            delete shm_writer;
            shm_writer = nullptr;
            img_pub = it.advertise(topic, 1);
        }
    } else {
        img_pub = it.advertise(topic, 1);
    }

    // Pre-allocated ROS Image message (fallback path)
    sensor_msgs::ImagePtr msg(new sensor_msgs::Image());
    msg->encoding = "bgr8";
    msg->is_bigendian = 0;
    const std::string frame_id = "camera";

    // Ack subscriber (optional)
    bool use_ack = !ack_topic.empty() && fps <= 0;
    std::atomic<bool> ack_received(false);
    ros::Subscriber ack_sub;
    if (use_ack) {
        auto ack_cb = [&ack_received](const std_msgs::Float32MultiArray::ConstPtr&) {
            ack_received = true;
        };
        ack_sub = nh.subscribe<std_msgs::Float32MultiArray>(ack_topic, 10, ack_cb);
    }

    cv::Mat frame;
    int frame_idx = 0;
    int dropped = 0;
    auto t0 = std::chrono::high_resolution_clock::now();
    double frame_interval = (fps > 0) ? 1.0 / fps : 0.0;

    while (ros::ok()) {
        cap >> frame;
        if (frame.empty()) {
            if (loop) {
                cap.set(cv::CAP_PROP_POS_FRAMES, 0);
                frame_idx = 0;
                continue;
            }
            break;
        }

        // Publish via shm or ros image
        if (shm_writer && shm_writer->valid()) {
            shm_writer->publish(frame.data, frame.rows, frame.cols, frame.channels());
        } else {
            msg->header.stamp = ros::Time::now();
            msg->header.frame_id = frame_id;
            msg->height = frame.rows;
            msg->width = frame.cols;
            msg->step = frame.step;
            std::string encoding = "bgr8";
            if (frame.type() == CV_8UC4) encoding = "bgra8";
            msg->encoding = encoding;
            size_t data_size = frame.total() * frame.elemSize();
            if (msg->data.size() != data_size) msg->data.resize(data_size);
            memcpy(msg->data.data(), frame.data, data_size);
            img_pub.publish(msg);
        }

        frame_idx++;

        if (frame_idx % 200 == 0) {
            ROS_INFO("video_publisher: %d frames sent", frame_idx);
        }

        if (use_ack) {
            ack_received = false;
            auto t_ack = std::chrono::high_resolution_clock::now();
            while (!ack_received) {
                if (!ros::ok()) break;
                auto elapsed = std::chrono::duration<double>(
                    std::chrono::high_resolution_clock::now() - t_ack).count();
                if (elapsed > ack_timeout) {
                    dropped++;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }

        if (max_frames && frame_idx >= max_frames) break;

        // Rate limiting
        if (frame_interval > 0) {
            auto target = t0 + std::chrono::microseconds(
                (long long)(frame_idx * frame_interval * 1e6));
            if (target > std::chrono::high_resolution_clock::now()) {
                std::this_thread::sleep_until(target);
            }
        }

        ros::spinOnce();
    }

    cap.release();
    if (shm_writer) { delete shm_writer; }
    ROS_INFO("video_publisher done: %d frames (ack_timeouts=%d)", frame_idx, dropped);
    return 0;
}

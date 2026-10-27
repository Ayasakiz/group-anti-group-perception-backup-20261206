#ifndef SHM_IMAGE_WRITER_H
#define SHM_IMAGE_WRITER_H

#include <ros/ros.h>
#include <std_msgs/UInt64.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <string>
#include <cstdint>

/**
 * C++ shared-memory image writer — matches Python shm_image_transport.py.
 *
 * Memory layout (little-endian):
 *   offset 0:  uint64  frame_counter
 *   offset 8:  uint32  height
 *   offset 12: uint32  width
 *   offset 16: uint32  channels
 *   offset 20: uint8[] image_data
 *
 * ROS notification: publishes UInt64(frame_counter) on topic + "/shm_notify".
 */
class ShmImageWriter {
public:
    ShmImageWriter(const std::string& topic, const std::string& shm_name,
                   int max_width = 1920, int max_height = 1080, int channels = 3)
        : shm_name_(shm_name), max_data_((size_t)max_width * max_height * channels),
          frame_counter_(0), fd_(-1), ptr_(MAP_FAILED), shm_size_(0) {

        shm_size_ = HEADER_SIZE + max_data_;

        std::string shm_path = "/" + shm_name_;
        shm_unlink(shm_path.c_str());

        fd_ = shm_open(shm_path.c_str(), O_CREAT | O_RDWR, 0666);
        if (fd_ < 0) {
            ROS_ERROR("ShmImageWriter: shm_open failed for '%s'", shm_name_.c_str());
            return;
        }
        if (ftruncate(fd_, shm_size_) != 0) {
            ROS_ERROR("ShmImageWriter: ftruncate failed");
            ::close(fd_);
            fd_ = -1;
            return;
        }
        ptr_ = mmap(nullptr, shm_size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (ptr_ == MAP_FAILED) {
            ROS_ERROR("ShmImageWriter: mmap failed");
            ::close(fd_);
            fd_ = -1;
            return;
        }

        notify_pub_ = nh_.advertise<std_msgs::UInt64>(topic + "/shm_notify", 1);
        ROS_INFO("ShmImageWriter: shm='%s' size=%d notify='%s/shm_notify'",
                 shm_name_.c_str(), (int)shm_size_, topic.c_str());
    }

    ~ShmImageWriter() { close(); }

    bool valid() const { return ptr_ != MAP_FAILED && fd_ >= 0; }

    void publish(const uint8_t* data, int height, int width, int channels) {
        if (!valid()) return;
        size_t data_len = (size_t)height * width * channels;
        if (data_len > max_data_) {
            ROS_WARN_THROTTLE(5.0, "ShmImageWriter: frame too large (%zu > %zu)",
                              data_len, max_data_);
            return;
        }

        frame_counter_++;
        uint32_t h = (uint32_t)height, w = (uint32_t)width, c = (uint32_t)channels;
        // Write image data first, dimensions second, frame_counter LAST.
        // The reader checks frame_counter == notify before copying image data,
        // so it only reads a fully-written frame.  The counter is not
        // overwritten until the next frame, keeping the data stable.
        memcpy((uint8_t*)ptr_ + HEADER_SIZE, data, data_len);
        memcpy((uint8_t*)ptr_ + 8,  &h, 4);
        memcpy((uint8_t*)ptr_ + 12, &w, 4);
        memcpy((uint8_t*)ptr_ + 16, &c, 4);
        // Memory barrier: ensure data + dims are visible before counter update
        __sync_synchronize();
        memcpy((uint8_t*)ptr_ + 0,  &frame_counter_, 8);

        std_msgs::UInt64 msg;
        msg.data = frame_counter_;
        notify_pub_.publish(msg);
    }

    void close() {
        if (ptr_ != MAP_FAILED) { munmap(ptr_, shm_size_); ptr_ = MAP_FAILED; }
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
        std::string shm_path = "/" + shm_name_;
        shm_unlink(shm_path.c_str());
    }

private:
    static const size_t HEADER_SIZE = 20;
    std::string shm_name_;
    size_t max_data_;
    uint64_t frame_counter_;
    int fd_;
    void* ptr_;
    size_t shm_size_;
    ros::NodeHandle nh_;
    ros::Publisher notify_pub_;
};

#endif // SHM_IMAGE_WRITER_H

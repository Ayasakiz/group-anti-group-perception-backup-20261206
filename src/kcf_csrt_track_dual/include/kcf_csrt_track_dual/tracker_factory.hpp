/**
 * @file tracker_factory.hpp
 * @brief 跟踪算法工厂，按类型名称创建跟踪器实例
 *
 * 新增跟踪算法时：
 * 1. 继承 TrackerBase 并实现接口
 * 2. 在 TrackerFactory::create() 中注册新类型
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_FACTORY_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_FACTORY_HPP

#include "tracker_base.hpp"
#include <memory>
#include <string>
#include <ros/ros.h>

namespace kcf_csrt_track_dual {

/**
 * @class TrackerFactory
 * @brief 跟踪算法工厂类
 */
class TrackerFactory {
public:
    /**
     * @brief 根据类型名称创建跟踪器
     * @param type_name 算法类型，如 "kcf", "csrt"
     * @param nh ROS 节点句柄，用于读取参数
     * @return 跟踪器实例，若类型未知则返回 nullptr
     */
    static std::unique_ptr<TrackerBase> create(const std::string& type_name, ros::NodeHandle& nh);
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_FACTORY_HPP

/**
 * @file tracker_base.hpp
 * @brief 目标跟踪算法基类及统一接口定义
 *
 * 所有跟踪算法（KCF、CSRT 等）均继承此基类并实现相应接口，
 * 便于后续新算法无缝接入整体流程。
 */

#ifndef KCF_CSRT_TRACK_DUAL_TRACKER_BASE_HPP
#define KCF_CSRT_TRACK_DUAL_TRACKER_BASE_HPP

#include <opencv2/core.hpp>
#include <memory>
#include <string>

namespace kcf_csrt_track_dual {

/**
 * @class TrackerBase
 * @brief 目标跟踪算法抽象基类
 *
 * 定义跟踪算法的统一接口，所有具体实现（KCF、CSRT 等）必须继承并实现。
 */
class TrackerBase {
public:
    virtual ~TrackerBase() = default;

    /**
     * @brief 初始化跟踪器
     * @param frame 输入图像帧（灰度或彩色）
     * @param roi 初始目标区域 (x, y, width, height)
     * @return 初始化是否成功
     */
    virtual bool init(const cv::Mat& frame, const cv::Rect2d& roi) = 0;

    /**
     * @brief 更新跟踪结果
     * @param frame 当前图像帧
     * @param roi 输出：更新后的目标区域
     * @return 跟踪是否成功
     */
    virtual bool update(const cv::Mat& frame, cv::Rect2d& roi) = 0;

    /**
     * @brief 获取算法类型名称（用于工厂创建与日志）
     * @return 算法标识字符串，如 "kcf", "csrt"
     */
    virtual std::string getTypeName() const = 0;
};

}  // namespace kcf_csrt_track_dual

#endif  // KCF_CSRT_TRACK_DUAL_TRACKER_BASE_HPP

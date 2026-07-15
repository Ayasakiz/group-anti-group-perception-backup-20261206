/**
 * @file tracker_csrt_engine.hpp
 * @brief 包内嵌入式 CSRT 引擎声明（实现见 src/embedded_csrt/tracker_csrt_engine.cpp）。
 */

#ifndef KCF_CSRF_TRACKER_CSRT_ENGINE_HPP
#define KCF_CSRF_TRACKER_CSRT_ENGINE_HPP

#include "kcf_csrt_track_dual/embedded_csrt/embedded_csrt_precomp.hpp"

#include "kcf_csrt_track_dual/embedded_csrt/trackerCSRTSegmentation.hpp"
#include "kcf_csrt_track_dual/embedded_csrt/trackerCSRTUtils.hpp"
#include "kcf_csrt_track_dual/embedded_csrt/trackerCSRTScaleEstimation.hpp"

namespace kcf_csrt_track_dual {
namespace csrt_faster_impl {

using namespace cv;

/**
 * 从 OpenCV contrib TrackerCSRTImpl 剥离（不继承 cv::TrackerCSRT）。
 */
class CsrtFasterEngine {
public:
    explicit CsrtFasterEngine(const cv::TrackerCSRT::Params& parameters = cv::TrackerCSRT::Params());

    cv::TrackerCSRT::Params params;

    void init(cv::InputArray image, const cv::Rect& boundingBox);
    bool update(cv::InputArray image, cv::Rect& boundingBox);
    void setInitialMask(cv::InputArray mask);

private:
    void update_csr_filter(const Mat& image, const Mat& my_mask);
    void update_histograms(const Mat& image, const Rect& region);
    void extract_histograms(const Mat& image, cv::Rect region, Histogram& hf, Histogram& hb);
    std::vector<Mat> create_csr_filter(const std::vector<cv::Mat> img_features, const cv::Mat Y, const cv::Mat P);
    Mat calculate_response(const Mat& image, const std::vector<Mat> filter);
    Mat get_location_prior(const Rect roi, const Size2f target_size, const Size img_sz);
    Mat segment_region(const Mat& image, const Point2f& object_center, const Size2f& template_size,
                       const Size& target_size, float scale_factor);
    Point2f estimate_new_position(const Mat& image);
    std::vector<Mat> get_features(const Mat& patch, const Size2i& feature_size);

    bool check_mask_area(const Mat& mat, const double obj_area);
    float current_scale_factor{};
    Mat window;
    Mat yf;
    Rect2f bounding_box;
    std::vector<Mat> csr_filter;
    std::vector<float> filter_weights;
    Size2f original_target_size;
    Size2i image_size;
    Size2f template_size;
    Size2i rescaled_template_size;
    float rescale_ratio{};
    Point2f object_center;
    DSST dsst;
    Histogram hist_foreground;
    Histogram hist_background;
    double p_b{};
    Mat erode_element;
    Mat filter_mask;
    Mat preset_mask;
    Mat default_mask;
    float default_mask_area{};
    int cell_size{};
};

}  // namespace csrt_faster_impl
}  // namespace kcf_csrt_track_dual

#endif

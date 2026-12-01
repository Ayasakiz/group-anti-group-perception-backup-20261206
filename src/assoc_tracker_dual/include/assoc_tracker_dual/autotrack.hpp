#pragma once
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace assoc_tracker_dual {
struct AutoTrackParams {
  int cell_size = 4, admm_iterations = 4, num_scales = 33;
  float search_area_scale = 5.f, output_sigma_factor = .06f;
  float zeta = 13.f, delta = .2f, nu = .2f, variation_threshold = .3f;
  float scale_step = 1.03f, scale_learning_rate = .025f;
  // Required 32768 x 10 float32 Color Names table from the official repository.
  std::string color_names_path;
};
struct AutoTrackResult {
  cv::Rect2f box;
  float peak = 0, psr = 0, variation = 0, temporal_weight = 0;
  bool model_updated = false;
};
// CPU single-object tracker. init() receives the only supervision in pure mode.
// No detector, ROS, Python or OpenCV built-in tracker is used by this class.
class AutoTrack {
 public:
  explicit AutoTrack(const AutoTrackParams& params);
  void reset();
  void init(const cv::Mat& bgr, const cv::Rect2f& box);
  AutoTrackResult update(const cv::Mat& bgr);
  bool initialized() const { return initialized_; }
  cv::Rect2f box() const;

 private:
  AutoTrackParams p_;
  bool initialized_ = false;
  int frame_ = 0;
  cv::Point2f pos_;
  cv::Size2f base_target_;
  cv::Size sample_size_, grid_, scale_model_;
  float scale_ = 1, min_scale_ = .1f, max_scale_ = 10, ref_mu_ = 13, mu_ = 0;
  cv::Mat cn_, cosine_, yf_, spatial_, previous_response_;
  cv::Point2f previous_disp_;
  cv::Rect support_;
  std::vector<cv::Mat> filter_;
  std::vector<float> scale_factors_;
  cv::Mat scale_window_, scale_yf_, scale_num_, scale_den_;
  cv::Mat crop(const cv::Mat&, cv::Point2f, cv::Size2f, cv::Size) const;
  std::vector<cv::Mat> features(const cv::Mat&, bool all) const;
  std::vector<cv::Mat> sample(const cv::Mat&) const;
  cv::Mat scale_sample(const cv::Mat&) const;
  void train(const std::vector<cv::Mat>&, bool first);
  void train_scale(const cv::Mat&, bool first);
};
}  // namespace assoc_tracker_dual

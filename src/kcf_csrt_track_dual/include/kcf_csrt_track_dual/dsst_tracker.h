#pragma once

#include <opencv2/opencv.hpp>
#include <vector>
#include <cmath>
#include "kcf_csrt_track_dual/tracker_base.hpp"

namespace dsst {

struct TrackerInfo {
    int frame_id = 0;
    double peak_value = 0.0;
    double psr = 0.0;
    double scale_peak = 0.0;
    int scale_index = 0;
    double scale_change = 1.0;
    double scale_factor = 1.0;
    double roi[4] = {0, 0, 0, 0};
    bool tracking_ok = true;
};

struct DSSTParams {
    // Position estimation parameters
    double lambdar = 0.0001;
    double padding = 2.5;
    double output_sigma_factor = 0.125;
    double interp_factor = 0.012;
    double sigma = 0.6;
    int cell_size = 4;
    int template_size = 96;
    double min_peak_for_model_update = 0.02;

    bool hog = true;
    bool use_gray = true;
    bool use_cn = true;
    bool fixed_window = true;
    bool multi_scale = true;
    int n_scales = 41;
    double scale_step = 1.03;
    int scale_update_interval = 1;
    int scale_max_area = 512;
    bool use_gray_for_scale = false;
    double max_scale_step_per_frame = 1.03;
    double scale_damping = 0.6;
    double scale_lr = 0.04;
    double scale_lambda = 0.01;
    double scale_sigma_factor = 0.25;
    double scale_padding = 1.0;

    // Small-target adaptive parameters (0 = disabled, use normal defaults)
    double small_target_area_thresh = 0;
    int    small_target_cell_size = 1;
    int    small_target_template_size = 200;
    double small_target_padding = 3.0;
    double small_target_output_sigma_factor = 0.2;
    double small_target_min_peak = 0.005;
};

class DSSTTracker : public kcf_csrt_track_dual::TrackerBase {
public:
    explicit DSSTTracker(const DSSTParams& params = DSSTParams());

    // ── TrackerBase 接口 override ──────────────────────────────────────────
    bool init(const cv::Mat& frame, const cv::Rect2d& roi) override;
    // roi 输入：同步内部搜索中心（等效原 ext_roi），roi 输出：本帧跟踪结果
    bool update(const cv::Mat& frame, cv::Rect2d& roi) override;
    std::string getTypeName() const override { return "dsst"; }

    const TrackerInfo& lastInfo() const { return last_info_; }

    double currentScaleFactor;
    double base_width;
    double base_height;
    double min_scale_factor;
    double max_scale_factor;

    void update_roi();
    void train_scale(const cv::Mat& image, bool ini = false);
    cv::Mat getFeatures(const cv::Mat& image, bool inithann, double scale_adjust = 1.0);
    void train(const cv::Mat& x, double interp_factor);

    void setRoi(double x, double y, double w, double h) { roi_[0]=x; roi_[1]=y; roi_[2]=w; roi_[3]=h; }
    void getRoi(double out[4]) const { for(int i=0;i<4;i++) out[i]=roi_[i]; }
    void invalidateTmplCache() { tmpl_fft_cache_valid_ = false; }

private:
    double lambdar_;
    double padding_;
    double output_sigma_factor_;
    bool multiscale_;
    double template_size_;
    double scale_padding_;
    double scale_step_;
    double scale_sigma_factor_;
    int n_scales_;
    double scale_lr_;
    int scale_max_area_;
    double scale_lambda_;
    bool use_gray_for_scale_;
    bool hogfeatures_;
    bool use_gray_;
    bool use_cn_;
    double interp_factor_;
    double sigma_;
    int cell_size_;
    double max_scale_step_per_frame_;
    double scale_damping_;
    double min_peak_for_model_update_;
    int scale_update_interval_;

    double small_target_area_thresh_;
    int    small_target_cell_size_;
    int    small_target_template_size_;
    double small_target_padding_;
    double small_target_output_sigma_factor_;
    double small_target_min_peak_;

    int tmpl_sz_[2];
    double roi_[4];
    int size_patch_[3];
    double scale_;
    cv::Mat alphaf_;
    cv::Mat prob_;
    cv::Mat tmpl_;
    cv::Mat hann_;
    int frame_id_;

    double init_area_;
    double prev_cx_, prev_cy_;
    int stall_count_;
    int consecutive_low_psr_;

    std::vector<double> scaleFactors_;
    int scale_model_width_;
    int scale_model_height_;
    cv::Mat sf_den_;
    cv::Mat sf_num_;
    cv::Mat s_hann_;
    cv::Mat ysf_;

    std::vector<cv::Mat> tmpl_fft_cache_;
    bool tmpl_fft_cache_valid_;

    TrackerInfo last_info_;

    static cv::Mat fftd(const cv::Mat& img, bool backwards = false, bool byRow = false);
    static cv::Mat realPart(const cv::Mat& img);
    static cv::Mat imagPart(const cv::Mat& img);
    static cv::Mat complexMul(const cv::Mat& a, const cv::Mat& b);
    static cv::Mat complexDiv(const cv::Mat& a, const cv::Mat& b);
    static cv::Mat complexDivReal(const cv::Mat& a, const cv::Mat& b);
    static cv::Mat rearrange(const cv::Mat& img);
    static cv::Mat subwindow(const cv::Mat& img, int x, int y, int w, int h, int borderType = cv::BORDER_REPLICATE);
    static cv::Mat extractImage(const cv::Mat& img, double cx, double cy, double pw, double ph);

    double subPixelPeak(double left, double center, double right) const;
    void createHanningMats();
    cv::Mat createGaussianPeak(int sizey, int sizex) const;
    cv::Mat gaussianCorrelation(const cv::Mat& x1, const cv::Mat& x2);
    void detect(const cv::Mat& z, const cv::Mat& x, double& px, double& py, double& peak_value, double& psr);
    void limitRoi(const cv::Mat& image);

    cv::Mat computeYsf() const;
    cv::Mat createHanningMatsForScale() const;
    void dsstInit(const double roi[4], const cv::Mat& image);
    cv::Mat getScaleSample(const cv::Mat& image);
    void detectScale(const cv::Mat& image, int& scale_index, double& scale_change, double& peak_value);
};

} // namespace dsst

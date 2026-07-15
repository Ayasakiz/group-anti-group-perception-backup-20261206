#include "kcf_csrt_track_dual/dsst_tracker.h"
#include "kcf_csrt_track_dual/fhog.h"
#include "kcf_csrt_track_dual/color_names.h"
#include <cassert>
#include <cstring>
#include <algorithm>

namespace dsst {

// ==================== Static helpers ====================

cv::Mat DSSTTracker::fftd(const cv::Mat& img, bool backwards, bool byRow)
{
    cv::Mat result;
    int flags = backwards ? (cv::DFT_INVERSE | cv::DFT_SCALE) : cv::DFT_COMPLEX_OUTPUT;
    if (byRow) flags = cv::DFT_ROWS | cv::DFT_COMPLEX_OUTPUT;
    cv::Mat input;
    if (img.channels() == 1)
        img.convertTo(input, CV_32F);
    else
        img.convertTo(input, CV_32FC(img.channels()));
    cv::dft(input, result, flags);
    return result;
}

cv::Mat DSSTTracker::realPart(const cv::Mat& img)
{
    std::vector<cv::Mat> planes;
    cv::split(img, planes);
    return planes[0];
}

cv::Mat DSSTTracker::imagPart(const cv::Mat& img)
{
    std::vector<cv::Mat> planes;
    cv::split(img, planes);
    return planes[1];
}

cv::Mat DSSTTracker::complexMul(const cv::Mat& a, const cv::Mat& b)
{
    std::vector<cv::Mat> pa, pb;
    cv::split(a, pa);
    cv::split(b, pb);
    std::vector<cv::Mat> res(2);
    res[0] = pa[0].mul(pb[0]) - pa[1].mul(pb[1]);
    res[1] = pa[0].mul(pb[1]) + pa[1].mul(pb[0]);
    cv::Mat out;
    cv::merge(res, out);
    return out;
}

cv::Mat DSSTTracker::complexDiv(const cv::Mat& a, const cv::Mat& b)
{
    std::vector<cv::Mat> pa, pb;
    cv::split(a, pa);
    cv::split(b, pb);
    cv::Mat denom = pb[0].mul(pb[0]) + pb[1].mul(pb[1]);
    cv::Mat inv;
    cv::divide(1.0, denom, inv);
    std::vector<cv::Mat> res(2);
    res[0] = (pa[0].mul(pb[0]) + pa[1].mul(pb[1])).mul(inv);
    res[1] = (pa[1].mul(pb[0]) + pa[0].mul(pb[1])).mul(inv);
    cv::Mat out;
    cv::merge(res, out);
    return out;
}

cv::Mat DSSTTracker::complexDivReal(const cv::Mat& a, const cv::Mat& b)
{
    std::vector<cv::Mat> pa;
    cv::split(a, pa);
    cv::Mat inv;
    cv::divide(1.0, b, inv);
    std::vector<cv::Mat> res(2);
    res[0] = pa[0].mul(inv);
    res[1] = pa[1].mul(inv);
    cv::Mat out;
    cv::merge(res, out);
    return out;
}

cv::Mat DSSTTracker::rearrange(const cv::Mat& img)
{
    assert(img.dims == 2);
    cv::Mat result = cv::Mat::zeros(img.size(), img.type());
    int cx = img.cols / 2;
    int cy = img.rows / 2;
    cv::Mat q0(img, cv::Rect(0, 0, cx, cy));
    cv::Mat q1(img, cv::Rect(cx, 0, img.cols - cx, cy));
    cv::Mat q2(img, cv::Rect(0, cy, cx, img.rows - cy));
    cv::Mat q3(img, cv::Rect(cx, cy, img.cols - cx, img.rows - cy));

    cv::Mat d0(result, cv::Rect(img.cols - cx, img.rows - cy, cx, cy));
    cv::Mat d1(result, cv::Rect(0, img.rows - cy, img.cols - cx, cy));
    cv::Mat d2(result, cv::Rect(img.cols - cx, 0, cx, img.rows - cy));
    cv::Mat d3(result, cv::Rect(0, 0, img.cols - cx, img.rows - cy));

    q0.copyTo(d0);
    q1.copyTo(d1);
    q2.copyTo(d2);
    q3.copyTo(d3);
    return result;
}

cv::Mat DSSTTracker::subwindow(const cv::Mat& img, int x, int y, int w, int h, int borderType)
{
    int x0 = x, y0 = y, x1 = x + w, y1 = y + h;
    int cx0 = std::max(0, x0), cy0 = std::max(0, y0);
    int cx1 = std::min(img.cols, x1), cy1 = std::min(img.rows, y1);
    int cw = cx1 - cx0, ch = cy1 - cy0;
    if (cw <= 0 || ch <= 0) {
        return cv::Mat::zeros(h, w, img.type());
    }
    cv::Mat sub = img(cv::Rect(cx0, cy0, cw, ch));
    int top = cy0 - y0, bottom = y1 - cy1;
    int left = cx0 - x0, right = x1 - cx1;
    if (top == 0 && bottom == 0 && left == 0 && right == 0)
        return sub.clone();
    cv::Mat result;
    cv::copyMakeBorder(sub, result, top, bottom, left, right, borderType);
    return result;
}

cv::Mat DSSTTracker::extractImage(const cv::Mat& img, double cx, double cy, double pw, double ph)
{
    auto clamp = [](int v, int lo, int hi) { return std::max(lo, std::min(v, hi)); };
    int xs_s = clamp(static_cast<int>(std::floor(cx) - std::floor(pw / 2.0)), 0, img.cols - 1);
    int xs_e = clamp(static_cast<int>(std::floor(cx + pw - 1) - std::floor(pw / 2.0)), 0, img.cols - 1);
    int ys_s = clamp(static_cast<int>(std::floor(cy) - std::floor(ph / 2.0)), 0, img.rows - 1);
    int ys_e = clamp(static_cast<int>(std::floor(cy + ph - 1) - std::floor(ph / 2.0)), 0, img.rows - 1);
    if (xs_e <= xs_s || ys_e <= ys_s) {
        return cv::Mat::zeros(std::max(1, ys_e - ys_s), std::max(1, xs_e - xs_s), img.type());
    }
    return img(cv::Rect(xs_s, ys_s, xs_e - xs_s, ys_e - ys_s)).clone();
}

// ==================== DSSTTracker ====================

DSSTTracker::DSSTTracker(const DSSTParams& p)
    : currentScaleFactor(1.0), base_width(0), base_height(0),
      min_scale_factor(0), max_scale_factor(0),
      scale_model_width_(0), scale_model_height_(0),
      frame_id_(0), tmpl_fft_cache_valid_(false)
{
    lambdar_ = p.lambdar;
    padding_ = p.padding;
    output_sigma_factor_ = p.output_sigma_factor;
    multiscale_ = p.multi_scale;
    scale_step_ = p.scale_step;
    n_scales_ = p.n_scales;
    scale_lr_ = p.scale_lr;
    scale_max_area_ = p.scale_max_area;
    scale_lambda_ = p.scale_lambda;
    use_gray_for_scale_ = p.use_gray_for_scale;
    scale_padding_ = p.scale_padding;
    scale_sigma_factor_ = p.scale_sigma_factor;
    scale_update_interval_ = std::max(1, p.scale_update_interval);
    max_scale_step_per_frame_ = std::max(1.001, p.max_scale_step_per_frame);
    scale_damping_ = std::min(1.0, std::max(0.05, p.scale_damping));
    min_peak_for_model_update_ = p.min_peak_for_model_update;

    small_target_area_thresh_ = p.small_target_area_thresh;
    small_target_cell_size_ = p.small_target_cell_size;
    small_target_template_size_ = p.small_target_template_size;
    small_target_padding_ = p.small_target_padding;
    small_target_output_sigma_factor_ = p.small_target_output_sigma_factor;
    small_target_min_peak_ = p.small_target_min_peak;

    if (p.multi_scale) {
        template_size_ = p.template_size;
    } else if (p.fixed_window) {
        template_size_ = p.template_size;
        scale_step_ = 1;
    } else {
        template_size_ = 1;
        scale_step_ = 1;
    }

    hogfeatures_ = p.hog;
    use_gray_ = p.use_gray;
    use_cn_ = p.use_cn;
    interp_factor_ = p.interp_factor;
    sigma_ = p.sigma;
    cell_size_ = p.cell_size;

    tmpl_sz_[0] = tmpl_sz_[1] = 0;
    roi_[0] = roi_[1] = roi_[2] = roi_[3] = 0;
    size_patch_[0] = size_patch_[1] = size_patch_[2] = 0;
    scale_ = 1.0;
    init_area_ = 0.0;
    prev_cx_ = prev_cy_ = 0.0;
    stall_count_ = 0;
    consecutive_low_psr_ = 0;
}

double DSSTTracker::subPixelPeak(double left, double center, double right) const
{
    double divisor = 2.0 * center - right - left;
    return (std::abs(divisor) < 1e-3) ? 0.0 : 0.5 * (right - left) / divisor;
}

void DSSTTracker::createHanningMats()
{
    int h = size_patch_[0], w = size_patch_[1], c = size_patch_[2];
    cv::Mat hann2d(h, w, CV_32F);
    for (int i = 0; i < h; ++i) {
        float wy = 0.5f * (1.0f - std::cos(2.0f * static_cast<float>(M_PI) * i / (h - 1)));
        for (int j = 0; j < w; ++j) {
            float wx = 0.5f * (1.0f - std::cos(2.0f * static_cast<float>(M_PI) * j / (w - 1)));
            hann2d.at<float>(i, j) = wy * wx;
        }
    }
    if (hogfeatures_) {
        cv::Mat flat = hann2d.reshape(1, 1);
        hann_ = cv::Mat(c, h * w, CV_32F);
        for (int ch = 0; ch < c; ++ch) {
            flat.copyTo(hann_.row(ch));
        }
    } else {
        hann_ = hann2d;
    }
}

cv::Mat DSSTTracker::createGaussianPeak(int sizey, int sizex) const
{
    double syh = sizey / 2.0, sxh = sizex / 2.0;
    double output_sigma = std::sqrt(static_cast<double>(sizex * sizey)) / padding_ * output_sigma_factor_;
    double mult = -0.5 / (output_sigma * output_sigma);

    cv::Mat res(sizey, sizex, CV_32F);
    for (int i = 0; i < sizey; ++i) {
        double dy = (i - syh) * (i - syh);
        for (int j = 0; j < sizex; ++j) {
            double dx = (j - sxh) * (j - sxh);
            res.at<float>(i, j) = static_cast<float>(std::exp(mult * (dy + dx)));
        }
    }
    return fftd(res);
}

cv::Mat DSSTTracker::gaussianCorrelation(const cv::Mat& x1, const cv::Mat& x2)
{
    int h = size_patch_[0], w = size_patch_[1], c = size_patch_[2];
    cv::Mat cResult;

    if (hogfeatures_) {
        cResult = cv::Mat::zeros(h, w, CV_32F);

        bool x2_is_tmpl = (x2.data == tmpl_.data);
        if (x2_is_tmpl && !tmpl_fft_cache_valid_) {
            tmpl_fft_cache_.resize(c);
            for (int i = 0; i < c; ++i) {
                cv::Mat ch = x2.row(i).reshape(1, h);
                tmpl_fft_cache_[i] = fftd(ch);
            }
            tmpl_fft_cache_valid_ = true;
        }

        for (int i = 0; i < c; ++i) {
            cv::Mat x1ch = x1.row(i).reshape(1, h);
            cv::Mat x1f = fftd(x1ch);
            cv::Mat x2f = (x2_is_tmpl && tmpl_fft_cache_valid_) ? tmpl_fft_cache_[i] : fftd(x2.row(i).reshape(1, h));
            cv::Mat caux;
            cv::mulSpectrums(x1f, x2f, caux, 0, true);
            caux = realPart(fftd(caux, true));
            cResult += caux;
        }
        cResult = rearrange(cResult);
    } else {
        cv::Mat c12;
        cv::mulSpectrums(fftd(x1), fftd(x2), c12, 0, true);
        c12 = fftd(c12, true);
        cResult = realPart(c12);
        cResult = rearrange(cResult);
    }

    int n = h * w * c;
    double sumx1 = cv::sum(x1.mul(x1))[0];
    double sumx2 = cv::sum(x2.mul(x2))[0];
    cv::Mat d = (sumx1 + sumx2 - 2.0 * cResult) / n;
    cv::max(d, 0.0, d);
    cv::exp(-d / (sigma_ * sigma_), d);
    return d;
}

cv::Mat DSSTTracker::getFeatures(const cv::Mat& image, bool inithann, double scale_adjust)
{
    double cx = roi_[0] + roi_[2] / 2.0;
    double cy = roi_[1] + roi_[3] / 2.0;

    if (inithann) {
        double padded_w = roi_[2] * padding_;
        double padded_h = roi_[3] * padding_;
        if (template_size_ > 1) {
            if (padded_w >= padded_h)
                scale_ = padded_w / template_size_;
            else
                scale_ = padded_h / template_size_;
            tmpl_sz_[0] = static_cast<int>(padded_w / scale_);
            tmpl_sz_[1] = static_cast<int>(padded_h / scale_);
        } else {
            tmpl_sz_[0] = static_cast<int>(padded_w);
            tmpl_sz_[1] = static_cast<int>(padded_h);
            scale_ = 1.0;
        }
        if (hogfeatures_) {
            tmpl_sz_[0] = tmpl_sz_[0] / (2 * cell_size_) * 2 * cell_size_ + 2 * cell_size_;
            tmpl_sz_[1] = tmpl_sz_[1] / (2 * cell_size_) * 2 * cell_size_ + 2 * cell_size_;
        } else {
            tmpl_sz_[0] = tmpl_sz_[0] / 2 * 2;
            tmpl_sz_[1] = tmpl_sz_[1] / 2 * 2;
        }
    }

    int ew = static_cast<int>(scale_adjust * scale_ * tmpl_sz_[0] * currentScaleFactor);
    int eh = static_cast<int>(scale_adjust * scale_ * tmpl_sz_[1] * currentScaleFactor);
    int ex = static_cast<int>(cx - ew / 2.0);
    int ey = static_cast<int>(cy - eh / 2.0);

    cv::Mat z = subwindow(image, ex, ey, ew, eh, cv::BORDER_REPLICATE);
    if (z.cols != tmpl_sz_[0] || z.rows != tmpl_sz_[1]) {
        cv::resize(z, z, cv::Size(tmpl_sz_[0], tmpl_sz_[1]));
    }

    cv::Mat FeaturesMap;
    if (hogfeatures_) {
        FHOGMap mapp;
        getFeatureMaps(z, cell_size_, mapp);
        normalizeAndTruncate(mapp, 0.2f);
        PCAFeatureMaps(mapp);
        int fh = mapp.sizeY;
        int fw = mapp.sizeX;
        int fc = mapp.numFeatures;
        int spatial = fh * fw;

        int gray_ch = (use_gray_ ? 1 : 0);
        int cn_ch = (use_cn_ && z.channels() == 3) ? 10 : 0;
        size_patch_[0] = fh;
        size_patch_[1] = fw;
        size_patch_[2] = fc + gray_ch + cn_ch;

        FeaturesMap = cv::Mat(size_patch_[2], spatial, CV_32F);
        for (int ch = 0; ch < fc; ++ch) {
            for (int s = 0; s < spatial; ++s) {
                FeaturesMap.at<float>(ch, s) = mapp.map[s * fc + ch];
            }
        }

        int extra_row = fc;
        if (use_gray_) {
            cv::Mat gray;
            if (z.channels() == 3)
                cv::cvtColor(z, gray, cv::COLOR_BGR2GRAY);
            else
                gray = z.clone();
            cv::Mat graySmall;
            cv::resize(gray, graySmall, cv::Size(fw, fh), 0, 0, cv::INTER_AREA);
            cv::Mat grayF;
            graySmall.convertTo(grayF, CV_32F, 1.0 / 255.0, -0.5);
            cv::Mat grayFlat = grayF.reshape(1, 1);
            grayFlat.copyTo(FeaturesMap.row(extra_row));
            extra_row++;
        }

        if (cn_ch > 0) {
            cv::Mat cnMat = dsst::extractColorNames(z, fw, fh);
            for (int c = 0; c < 10; ++c) {
                cnMat.row(c).copyTo(FeaturesMap.row(extra_row + c));
            }
        }
    } else {
        cv::Mat gray;
        if (z.channels() == 3)
            cv::cvtColor(z, gray, cv::COLOR_BGR2GRAY);
        else
            gray = z;
        gray.convertTo(FeaturesMap, CV_32F, 1.0 / 255.0, -0.5);
        size_patch_[0] = z.rows;
        size_patch_[1] = z.cols;
        size_patch_[2] = 1;
    }

    if (inithann)
        createHanningMats();

    FeaturesMap = hann_.mul(FeaturesMap);
    return FeaturesMap;
}

void DSSTTracker::train(const cv::Mat& x, double train_interp_factor)
{
    cv::Mat k = gaussianCorrelation(x, x);
    cv::Mat alphaf = complexDiv(prob_, fftd(k) + lambdar_);
    tmpl_ = (1.0 - train_interp_factor) * tmpl_ + train_interp_factor * x;
    alphaf_ = (1.0 - train_interp_factor) * alphaf_ + train_interp_factor * alphaf;
    tmpl_fft_cache_valid_ = false;
}

void DSSTTracker::detect(const cv::Mat& z, const cv::Mat& x, double& px, double& py, double& peak_value, double& psr)
{
    cv::Mat k = gaussianCorrelation(x, z);
    cv::Mat res = realPart(fftd(complexMul(alphaf_, fftd(k)), true));
    double minVal;
    cv::Point minLoc, maxLoc;
    cv::minMaxLoc(res, &minVal, &peak_value, &minLoc, &maxLoc);

    double p0 = static_cast<double>(maxLoc.x);
    double p1 = static_cast<double>(maxLoc.y);

    if (maxLoc.x > 0 && maxLoc.x < res.cols - 1)
        p0 += subPixelPeak(res.at<float>(maxLoc.y, maxLoc.x - 1), peak_value, res.at<float>(maxLoc.y, maxLoc.x + 1));
    if (maxLoc.y > 0 && maxLoc.y < res.rows - 1)
        p1 += subPixelPeak(res.at<float>(maxLoc.y - 1, maxLoc.x), peak_value, res.at<float>(maxLoc.y + 1, maxLoc.x));

    px = p0 - res.cols / 2.0;
    py = p1 - res.rows / 2.0;

    cv::Scalar mean, stddev;
    cv::meanStdDev(res, mean, stddev);
    psr = (stddev[0] > 1e-8) ? (peak_value - mean[0]) / stddev[0] : 0.0;
}

void DSSTTracker::limitRoi(const cv::Mat& image)
{
    if (roi_[0] >= image.cols - 1) roi_[0] = image.cols - 2;
    if (roi_[1] >= image.rows - 1) roi_[1] = image.rows - 2;
    if (roi_[0] + roi_[2] <= 0) roi_[0] = -roi_[2] + 2;
    if (roi_[1] + roi_[3] <= 0) roi_[1] = -roi_[3] + 2;
}


// ==================== Scale filter ====================

cv::Mat DSSTTracker::computeYsf() const
{
    double scale_sigma2 = std::pow(n_scales_ / std::sqrt(static_cast<double>(n_scales_)) * scale_sigma_factor_, 2.0);
    double ceilS = std::ceil(n_scales_ / 2.0);
    cv::Mat res(1, n_scales_, CV_32F);
    for (int i = 0; i < n_scales_; ++i) {
        double v = i + 1.0 - ceilS;
        res.at<float>(0, i) = static_cast<float>(std::exp(-0.5 * v * v / scale_sigma2));
    }
    return fftd(res);
}

cv::Mat DSSTTracker::createHanningMatsForScale() const
{
    cv::Mat h(1, n_scales_, CV_32F);
    for (int i = 0; i < n_scales_; ++i) {
        h.at<float>(0, i) = 0.5f * (1.0f - std::cos(2.0f * static_cast<float>(M_PI) * i / (n_scales_ - 1)));
    }
    return h;
}

void DSSTTracker::dsstInit(const double roi[4], const cv::Mat& image)
{
    base_width = roi[2];
    base_height = roi[3];
    ysf_ = computeYsf();
    s_hann_ = createHanningMatsForScale();

    scaleFactors_.resize(n_scales_);
    double half = std::floor(n_scales_ / 2.0);
    for (int i = 0; i < n_scales_; ++i) {
        scaleFactors_[i] = std::pow(scale_step_, half - i);
    }

    double scale_model_factor = 1.0;
    if (base_width * base_height > scale_max_area_) {
        scale_model_factor = std::sqrt(static_cast<double>(scale_max_area_) / (base_width * base_height));
    }
    scale_model_width_ = static_cast<int>(base_width * scale_model_factor);
    scale_model_height_ = static_cast<int>(base_height * scale_model_factor);

    double log_ss = std::log(scale_step_);
    if (std::abs(log_ss) < 1e-6) log_ss = 1e-6;
    min_scale_factor = std::pow(scale_step_,
        std::ceil(std::log(std::max(5.0 / base_width, 5.0 / base_height) * (1 + scale_padding_)) / log_ss));
    max_scale_factor = std::pow(scale_step_,
        std::floor(std::log(std::min(static_cast<double>(image.rows) / base_width,
                                     static_cast<double>(image.cols) / base_height) * (1 + scale_padding_)) / log_ss));

    train_scale(image, true);
    update_roi();
}

cv::Mat DSSTTracker::getScaleSample(const cv::Mat& image)
{
    cv::Mat xsf;
    double cx = roi_[0] + roi_[2] / 2.0;
    double cy = roi_[1] + roi_[3] / 2.0;

    for (int i = 0; i < n_scales_; ++i) {
        double pw = base_width * scaleFactors_[i] * currentScaleFactor;
        double ph = base_height * scaleFactors_[i] * currentScaleFactor;
        cv::Mat patch = extractImage(image, cx, cy, pw, ph);
        if (patch.empty() || patch.rows < 1 || patch.cols < 1) {
            patch = cv::Mat::zeros(std::max(1, scale_model_height_), std::max(1, scale_model_width_), image.type());
        }

        int interp = (scale_model_width_ > patch.cols) ? cv::INTER_LINEAR : cv::INTER_AREA;
        cv::Mat resized;
        cv::resize(patch, resized, cv::Size(scale_model_width_, scale_model_height_), 0, 0, interp);

        cv::Mat feat;
        if (use_gray_for_scale_) {
            if (resized.channels() == 3)
                cv::cvtColor(resized, feat, cv::COLOR_BGR2GRAY);
            else
                feat = resized;
            feat.convertTo(feat, CV_32F, 1.0 / 255.0, -0.5);
        } else {
            FHOGMap mapp;
            getFeatureMaps(resized, cell_size_, mapp);
            normalizeAndTruncate(mapp, 0.2f);
            PCAFeatureMaps(mapp);
            int totalSize = mapp.numFeatures * mapp.sizeX * mapp.sizeY;
            feat = cv::Mat(totalSize, 1, CV_32F, mapp.map.data()).clone();
        }

        int totalSize = feat.total();
        if (i == 0) {
            xsf = cv::Mat(totalSize, n_scales_, CV_32F, cv::Scalar(0));
        }

        float hann_val = s_hann_.at<float>(0, i);
        for (int k = 0; k < totalSize; ++k) {
            xsf.at<float>(k, i) = feat.at<float>(k) * hann_val;
        }
    }

    return fftd(xsf, false, true);
}

void DSSTTracker::train_scale(const cv::Mat& image, bool ini)
{
    cv::Mat xsf = getScaleSample(image);
    if (ini) {
        int totalSize = xsf.rows;
        cv::Mat ysf_rep;
        cv::repeat(ysf_, totalSize, 1, ysf_rep);
        ysf_ = ysf_rep;
    }
    cv::Mat new_sf_num, new_sf_den;
    cv::mulSpectrums(ysf_, xsf, new_sf_num, 0, true);
    cv::mulSpectrums(xsf, xsf, new_sf_den, 0, true);

    cv::Mat den_real = realPart(new_sf_den);
    cv::reduce(den_real, new_sf_den, 0, cv::REDUCE_SUM);

    if (ini) {
        sf_den_ = new_sf_den;
        sf_num_ = new_sf_num;
    } else {
        cv::addWeighted(sf_den_, 1.0 - scale_lr_, new_sf_den, scale_lr_, 0, sf_den_);
        cv::addWeighted(sf_num_, 1.0 - scale_lr_, new_sf_num, scale_lr_, 0, sf_num_);
    }
}

void DSSTTracker::detectScale(const cv::Mat& image, int& scale_index, double& scale_change, double& peak_value)
{
    cv::Mat xsf = getScaleSample(image);
    cv::Mat add_temp;
    cv::reduce(complexMul(sf_num_, xsf), add_temp, 0, cv::REDUCE_SUM);

    cv::Mat resp;
    cv::Mat denom = sf_den_ + scale_lambda_;
    cv::Mat divided = complexDivReal(add_temp, denom);
    cv::idft(divided, resp, cv::DFT_REAL_OUTPUT);

    resp = resp.reshape(1, 1);
    double minVal;
    cv::Point minLoc, maxLoc;
    cv::minMaxLoc(resp, &minVal, &peak_value, &minLoc, &maxLoc);
    scale_index = maxLoc.x;

    float left_val = resp.at<float>(0, (scale_index - 1 + n_scales_) % n_scales_);
    float center_val = resp.at<float>(0, scale_index);
    float right_val = resp.at<float>(0, (scale_index + 1) % n_scales_);
    double delta = subPixelPeak(left_val, center_val, right_val);

    double center_idx = (n_scales_ - 1) / 2.0;
    double scale_exp = center_idx - (scale_index + delta);
    scale_change = std::pow(scale_step_, scale_exp);
}

void DSSTTracker::update_roi()
{
    double cx = roi_[0] + roi_[2] / 2.0;
    double cy = roi_[1] + roi_[3] / 2.0;
    roi_[2] = base_width * currentScaleFactor;
    roi_[3] = base_height * currentScaleFactor;
    roi_[0] = cx - roi_[2] / 2.0;
    roi_[1] = cy - roi_[3] / 2.0;
}

bool DSSTTracker::init(const cv::Mat& frame, const cv::Rect2d& roi)
{
    roi_[0] = roi.x;  roi_[1] = roi.y;
    roi_[2] = roi.width;  roi_[3] = roi.height;
    assert(roi_[2] > 0 && roi_[3] > 0);

    if (small_target_area_thresh_ > 0 && roi.width * roi.height < small_target_area_thresh_) {
        cell_size_ = small_target_cell_size_;
        template_size_ = small_target_template_size_;
        padding_ = small_target_padding_;
        output_sigma_factor_ = small_target_output_sigma_factor_;
        min_peak_for_model_update_ = small_target_min_peak_;
    }

    init_area_ = roi_[2] * roi_[3];
    prev_cx_ = roi_[0] + roi_[2] / 2.0;
    prev_cy_ = roi_[1] + roi_[3] / 2.0;
    stall_count_ = 0;
    consecutive_low_psr_ = 0;

    tmpl_ = getFeatures(frame, true);
    prob_ = createGaussianPeak(size_patch_[0], size_patch_[1]);
    alphaf_ = cv::Mat::zeros(size_patch_[0], size_patch_[1], CV_32FC2);

    if (multiscale_)
        dsstInit(roi_, frame);

    train(tmpl_, 1.0);
    for (int i = 0; i < 4; ++i) last_info_.roi[i] = roi_[i];
    return true;
}

bool DSSTTracker::update(const cv::Mat& frame, cv::Rect2d& roi)
{
    frame_id_++;

    // 使用输入 roi 同步内部搜索中心（等效原 ext_roi），非法值时保留上一帧 roi_
    const bool roi_valid = (roi.width > 0) && (roi.height > 0) &&
                           std::isfinite(roi.x) && std::isfinite(roi.y) &&
                           std::isfinite(roi.width) && std::isfinite(roi.height);
    if (roi_valid) {
        roi_[0] = roi.x;  roi_[1] = roi.y;
        roi_[2] = roi.width;  roi_[3] = roi.height;
        if (multiscale_) {
            double new_scale = std::sqrt(roi.width * roi.height / (base_width * base_height));
            currentScaleFactor = std::max(min_scale_factor, std::min(max_scale_factor, new_scale));
            tmpl_fft_cache_valid_ = false;
        }
    }

    limitRoi(frame);

    double cx = roi_[0] + roi_[2] / 2.0;
    double cy = roi_[1] + roi_[3] / 2.0;
    cv::Mat x_feat = getFeatures(frame, false, 1.0);
    double loc_x, loc_y, peak_value, psr;
    detect(tmpl_, x_feat, loc_x, loc_y, peak_value, psr);

    roi_[0] = cx - roi_[2] / 2.0 + loc_x * cell_size_ * scale_ * currentScaleFactor;
    roi_[1] = cy - roi_[3] / 2.0 + loc_y * cell_size_ * scale_ * currentScaleFactor;

    double scale_peak = 0.0;
    int scale_idx = 0;
    double scale_change = 1.0;

    if (multiscale_) {
        limitRoi(frame);
        bool run_scale = (frame_id_ % scale_update_interval_ == 0);
        if (run_scale) {
            detectScale(frame, scale_idx, scale_change, scale_peak);
            double min_change = 1.0 / max_scale_step_per_frame_;
            double max_change = max_scale_step_per_frame_;
            scale_change = std::min(std::max(scale_change, min_change), max_change);
            scale_change = std::pow(scale_change, scale_damping_);

            currentScaleFactor *= scale_change;
            currentScaleFactor = std::max(min_scale_factor, std::min(max_scale_factor, currentScaleFactor));
            train_scale(frame);
        }
        update_roi();
        limitRoi(frame);
        assert(roi_[2] > 0 && roi_[3] > 0);
    }

    if (peak_value >= min_peak_for_model_update_)
        train(x_feat, interp_factor_);

    double new_cx = roi_[0] + roi_[2] / 2.0;
    double new_cy = roi_[1] + roi_[3] / 2.0;
    double motion = std::sqrt((new_cx - prev_cx_) * (new_cx - prev_cx_) +
                              (new_cy - prev_cy_) * (new_cy - prev_cy_));
    double min_side = std::min(roi_[2], roi_[3]);
    bool tiny_motion = motion <= std::max(0.5, min_side * 0.05);
    if (tiny_motion && psr > 5.0) {
        stall_count_++;
    } else {
        stall_count_ = 0;
    }
    prev_cx_ = new_cx;
    prev_cy_ = new_cy;

    bool tracking_ok = peak_value > min_peak_for_model_update_;
    if (stall_count_ >= 15) tracking_ok = false;

    last_info_.frame_id = frame_id_;
    last_info_.peak_value = peak_value;
    last_info_.psr = psr;
    last_info_.scale_peak = scale_peak;
    last_info_.scale_index = scale_idx;
    last_info_.scale_change = scale_change;
    last_info_.scale_factor = currentScaleFactor;
    last_info_.tracking_ok = tracking_ok;
    for (int i = 0; i < 4; ++i) last_info_.roi[i] = roi_[i];

    roi = cv::Rect2d(roi_[0], roi_[1], roi_[2], roi_[3]);
    return tracking_ok;
}

} // namespace dsst

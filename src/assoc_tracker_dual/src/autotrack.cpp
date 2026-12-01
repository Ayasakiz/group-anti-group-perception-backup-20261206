#include "assoc_tracker_dual/autotrack.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <fstream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

void gradMag(float*, float*, float*, int, int, int, bool);
void fhog(float*, float*, float*, int, int, int, int, int, float);
namespace assoc_tracker_dual {
namespace {
using C = cv::Vec2f;
constexpr float pi = 3.14159265358979323846f;
cv::Mat fft(const cv::Mat& x) {
  cv::Mat f;
  cv::dft(x, f, cv::DFT_COMPLEX_OUTPUT);
  return f;
}
cv::Mat realifft(const cv::Mat& x) {
  cv::Mat r;
  cv::dft(x, r, cv::DFT_INVERSE | cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);
  return r;
}
cv::Mat mul(const cv::Mat& a, const cv::Mat& b, bool conj = false) {
  cv::Mat c;
  cv::mulSpectrums(a, b, c, 0, conj);
  return c;
}
C cmul(C a, C b) {
  return {a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]};
}
cv::Mat shift(const cv::Mat& a, int dx, int dy) {
  cv::Mat b(a.size(), a.type());
  for (int y = 0; y < a.rows; ++y)
    for (int x = 0; x < a.cols; ++x)
      b.at<float>((y + dy % a.rows + a.rows) % a.rows,
                  (x + dx % a.cols + a.cols) % a.cols) = a.at<float>(y, x);
  return b;
}
int freq(int k, int n) { return k <= (n - 1) / 2 ? k : k - n; }
cv::Point2f peak_newton(const cv::Mat& r, const cv::Mat& rf, cv::Point peak) {
  double ax = 2 * pi * freq(peak.x, r.cols) / r.cols,
         ay = 2 * pi * freq(peak.y, r.rows) / r.rows;
  const double initx = ax, inity = ay;
  double initial = r.at<float>(peak);
  auto evaluate = [&](double px, double py, double* out) {
    std::fill(out, out + 6, 0.0);
    for (int y = 0; y < r.rows; ++y) {
      int ky = freq(y, r.rows);
      for (int x = 0; x < r.cols; ++x) {
        int kx = freq(x, r.cols);
        C v = rf.at<C>(y, x);
        double ang = kx * px + ky * py, re = v[0] * cos(ang) - v[1] * sin(ang),
               im = v[0] * sin(ang) + v[1] * cos(ang);
        out[0] += re;
        out[1] -= kx * im;
        out[2] -= ky * im;
        out[3] -= kx * kx * re;
        out[4] -= ky * ky * re;
        out[5] -= kx * ky * re;
      }
    }
  };
  double a[6];
  for (int i = 0; i < 5; ++i) {
    evaluate(ax, ay, a);
    double det = a[3] * a[4] - a[5] * a[5];
    if (std::abs(det) < 1e-10) break;
    double dx = (a[4] * a[1] - a[5] * a[2]) / det,
           dy = (a[3] * a[2] - a[5] * a[1]) / det;
    if (!std::isfinite(dx) || !std::isfinite(dy)) break;
    ax -= dx;
    ay -= dy;
  }
  evaluate(ax, ay, a);
  if (a[0] / r.total() < initial) {
    ax = initx;
    ay = inity;
  }
  return {float(std::remainder(ax, 2 * pi) * r.cols / (2 * pi)),
          float(std::remainder(ay, 2 * pi) * r.rows / (2 * pi))};
}
}  // namespace
AutoTrack::AutoTrack(const AutoTrackParams& p) : p_(p) {
  if (p_.cell_size != 4 || p_.num_scales < 3 || p_.num_scales % 2 != 1 ||
      p_.admm_iterations < 1 || p_.scale_step <= 1 || p_.search_area_scale <= 1)
    throw std::invalid_argument(
        "AutoTrack requires cell_size=4, odd num_scales>=3, positive ADMM "
        "iterations, scale_step/search_area_scale>1");
  std::ifstream in(p_.color_names_path, std::ios::binary | std::ios::ate);
  if (!in || in.tellg() != 32768 * 10 * int(sizeof(float)))
    throw std::runtime_error("CNnorm.bin missing or invalid: " +
                             p_.color_names_path);
  cn_ = cv::Mat(32768, 10, CV_32F);
  in.seekg(0);
  in.read(reinterpret_cast<char*>(cn_.data), 32768 * 10 * sizeof(float));
}
void AutoTrack::reset() {
  initialized_ = false;
  frame_ = 0;
  filter_.clear();
  previous_response_.release();
  scale_num_.release();
}
cv::Rect2f AutoTrack::box() const {
  cv::Size2f s = base_target_ * scale_;
  return {pos_.x - s.width / 2, pos_.y - s.height / 2, s.width, s.height};
}
cv::Mat AutoTrack::crop(const cv::Mat& im, cv::Point2f pos, cv::Size2f size,
                        cv::Size dst) const {
  int w = std::max(2, int(std::round(size.width))),
      h = std::max(2, int(std::round(size.height)));
  cv::Mat roi, out;
  cv::getRectSubPix(im, {w, h},
                    {float(std::floor(pos.x)), float(std::floor(pos.y))}, roi);
  cv::resize(
      roi, out, dst, 0, 0,
      (w > dst.width || h > dst.height) ? cv::INTER_AREA : cv::INTER_LINEAR);
  return out;
}
std::vector<cv::Mat> AutoTrack::features(const cv::Mat& patch, bool all) const {
  int h = patch.rows, w = patch.cols, ch = patch.channels(), n = h * w,
      rows = h / 4, cols = w / 4, nb = rows * cols;
  std::vector<float> planar(n * ch), mag(n), ori(n), hog(nb * 32, 0);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x)
      for (int k = 0; k < ch; ++k)
        planar[k * n + x * h + y] = patch.ptr<unsigned char>(y)[x * ch + k];
  gradMag(planar.data(), mag.data(), ori.data(), h, w, ch, true);
  fhog(mag.data(), ori.data(), hog.data(), h, w, 4, 9, -1, .2f);
  std::vector<cv::Mat> f(all ? 42 : 31);
  for (auto& a : f) a = cv::Mat::zeros(rows, cols, CV_32F);
  int offset = all ? 1 : 0;
  for (int k = 0; k < 31; ++k)
    for (int y = 0; y < rows; ++y)
      for (int x = 0; x < cols; ++x)
        f[k + offset].at<float>(y, x) = hog[k * nb + x * rows + y];
  if (all)
    for (int y = 0; y < rows * 4; ++y)
      for (int x = 0; x < cols * 4; ++x) {
        cv::Vec3b b = patch.at<cv::Vec3b>(y, x);
        int idx = b[2] / 8 + 32 * (b[1] / 8) + 1024 * (b[0] / 8);
        f[0].at<float>(y / 4, x / 4) +=
            (.2989f * b[2] + .5870f * b[1] + .1140f * b[0]) / (255.f * 16.f) -
            .5f / 16.f;
        for (int k = 0; k < 10; ++k)
          f[k + 32].at<float>(y / 4, x / 4) += cn_.at<float>(idx, k) / 16;
      }
  return f;
}
std::vector<cv::Mat> AutoTrack::sample(const cv::Mat& im) const {
  auto f = features(
      crop(im, pos_, cv::Size2f(sample_size_) * scale_, sample_size_), true);
  for (auto& a : f) a = fft(a.mul(cosine_));
  return f;
}
void AutoTrack::init(const cv::Mat& im, const cv::Rect2f& b) {
  if (im.empty() || im.type() != CV_8UC3 || b.width < 2 || b.height < 2 ||
      !std::isfinite(b.x + b.y + b.width + b.height))
    throw std::invalid_argument("invalid BGR image or initial box");
  if ((b & cv::Rect2f(0, 0, float(im.cols), float(im.rows))).area() <= 0)
    throw std::invalid_argument("initial box outside image");
  reset();
  pos_ = {b.x + b.width / 2, b.y + b.height / 2};
  float search_area = b.area() * p_.search_area_scale * p_.search_area_scale;
  scale_ =
      std::sqrt(search_area /
                std::max(150.f * 150.f, std::min(200.f * 200.f, search_area)));
  base_target_ = {b.width / scale_, b.height / scale_};
  int side = std::max(16, int(std::round(std::sqrt(base_target_.area()) *
                                         p_.search_area_scale / 4)) *
                              4);
  sample_size_ = {side, side};
  grid_ = {side / 4, side / 4};
  cosine_ = cv::Mat(grid_, CV_32F);
  cv::Mat y(grid_, CV_32F);
  float sigma = std::sqrt(std::floor(base_target_.width / 4) *
                          std::floor(base_target_.height / 4)) *
                p_.output_sigma_factor;
  sigma = std::max(.1f, sigma);
  for (int r = 0; r < grid_.height; ++r)
    for (int c = 0; c < grid_.width; ++c) {
      cosine_.at<float>(r, c) =
          .25f * (1 - std::cos(2 * pi * (r + 1) / (grid_.height + 1))) *
          (1 - std::cos(2 * pi * (c + 1) / (grid_.width + 1)));
      int ry = freq(r, grid_.height), cx = freq(c, grid_.width);
      y.at<float>(r, c) =
          std::exp(-.5f * (ry * ry + cx * cx) / (sigma * sigma));
    }
  yf_ = fft(y);
  spatial_ = cv::Mat(grid_, CV_32F, cv::Scalar(1e5f));
  int rw = std::max(1, int(base_target_.width / 4)),
      rh = std::max(1, int(base_target_.height / 4));
  rw = std::min(rw, grid_.width);
  rh = std::min(rh, grid_.height);
  support_ = {grid_.width / 2 - rw / 2, grid_.height / 2 - rh / 2, rw, rh};
  spatial_(support_).setTo(1e-3);
  min_scale_ = std::pow(
      p_.scale_step, std::ceil(std::log(5.f / side) / std::log(p_.scale_step)));
  max_scale_ =
      std::pow(p_.scale_step,
               std::floor(std::log(std::min(im.cols / base_target_.width,
                                            im.rows / base_target_.height)) /
                          std::log(p_.scale_step)));
  float model_factor = std::min(1.f, std::sqrt(512.f / b.area()));
  scale_model_ = {std::max(8, int(b.width * model_factor) / 4 * 4),
                  std::max(8, int(b.height * model_factor) / 4 * 4)};
  scale_factors_.resize(p_.num_scales);
  scale_window_ = cv::Mat(1, p_.num_scales, CV_32F);
  cv::Mat sy(1, p_.num_scales, CV_32F);
  for (int i = 0; i < p_.num_scales; ++i) {
    int d = i - p_.num_scales / 2;
    scale_factors_[i] = std::pow(p_.scale_step, -d);
    scale_window_.at<float>(i) =
        .5f * (1 - std::cos(2 * pi * i / (p_.num_scales - 1)));
    sy.at<float>(i) = std::exp(-.5f * d * d / (p_.num_scales * .25f));
  }
  scale_yf_ = fft(sy);
  train(sample(im), true);
  train_scale(scale_sample(im), true);
  frame_ = 1;
  initialized_ = true;
}
void AutoTrack::train(const std::vector<cv::Mat>& xf, bool first) {
  int nch = int(xf.size()), T = int(xf[0].total());
  float gamma = 1, mu = first ? 0 : p_.zeta;
  std::vector<cv::Mat> g(nch), h(nch), l(nch), pre = filter_;
  if (first) {
    pre.resize(nch);
    for (auto& a : pre) a = cv::Mat::zeros(grid_, CV_32FC2);
  }
  cv::Mat sxx = cv::Mat::zeros(grid_, CV_32F);
  for (int k = 0; k < nch; ++k) {
    g[k] = cv::Mat::zeros(grid_, CV_32FC2);
    h[k] = g[k].clone();
    l[k] = g[k].clone();
    cv::Mat xx = mul(xf[k], xf[k], true);
    for (int i = 0; i < T; ++i) sxx.ptr<float>()[i] += xx.ptr<C>()[i][0];
  }
  for (int iter = 0; iter < p_.admm_iterations; ++iter) {
    cv::Mat sq = cv::Mat::zeros(grid_, CV_32FC2);
    std::vector<cv::Mat> q(nch);
    for (int k = 0; k < nch; ++k) {
      q[k] = mul(yf_, xf[k]) * (1.f / T) - l[k] + gamma * h[k] + mu * pre[k];
      sq += mul(q[k], xf[k], true);
    }
    float D = gamma + mu;
    for (int k = 0; k < nch; ++k) {
      const C* xp = xf[k].ptr<C>();
      const C* qp = q[k].ptr<C>();
      const C* sp = sq.ptr<C>();
      C* gp = g[k].ptr<C>();
      for (int i = 0; i < T; ++i)
        gp[i] = (qp[i] -
                 cmul(xp[i], sp[i]) * (1.f / (T * D + sxx.ptr<float>()[i]))) *
                (1.f / D);
      cv::Mat ht = realifft(gamma * (g[k] + l[k]));
      float* hp = ht.ptr<float>();
      for (int i = 0; i < T; ++i) {
        float w = spatial_.ptr<float>()[i];
        hp[i] *= float(T) / (w * w + gamma * T);
      }
      h[k] = fft(ht);
    }
    if (frame_ > 1 && iter + 1 < p_.admm_iterations) {
      // Joint scalar minimizer of paper Eq.(5), using all channels and a
      // nonnegative constraint. The Matlab release overwrites mu per channel.
      double d = 0;
      for (int k = 0; k < nch; ++k) d += cv::norm(g[k], pre[k], cv::NORM_L2SQR);
      mu = std::max(0.f, ref_mu_ - float(.5 * d));
    }
    for (int k = 0; k < nch; ++k) l[k] += gamma * (g[k] - h[k]);
    gamma = std::min(10000.f, gamma * 10);
  }
  for (auto& a : g)
    if (!cv::checkRange(a))
      throw std::runtime_error("non-finite AutoTrack filter");
  filter_ = g;
  mu_ = mu;
}
cv::Mat AutoTrack::scale_sample(const cv::Mat& im) const {
  int dim = (scale_model_.width / 4) * (scale_model_.height / 4) * 31;
  cv::Mat data(dim, p_.num_scales, CV_32F);
  for (int s = 0; s < p_.num_scales; ++s) {
    auto fs =
        features(crop(im, pos_, base_target_ * (scale_ * scale_factors_[s]),
                      scale_model_),
                 false);
    int i = 0;
    for (auto& f : fs)
      for (int x = 0; x < f.cols; ++x)
        for (int y = 0; y < f.rows; ++y)
          data.at<float>(i++, s) =
              f.at<float>(y, x) * scale_window_.at<float>(s);
  }
  cv::Mat out;
  cv::dft(data, out, cv::DFT_ROWS | cv::DFT_COMPLEX_OUTPUT);
  return out;
}
void AutoTrack::train_scale(const cv::Mat& xs, bool first) {
  cv::Mat num(xs.size(), CV_32FC2),
      den = cv::Mat::zeros(1, p_.num_scales, CV_32F);
  for (int y = 0; y < xs.rows; ++y)
    for (int x = 0; x < xs.cols; ++x) {
      C v = xs.at<C>(y, x);
      num.at<C>(y, x) = cmul(scale_yf_.at<C>(x), {v[0], -v[1]});
      den.at<float>(x) += v.dot(v);
    }
  if (first) {
    scale_num_ = num;
    scale_den_ = den;
  } else {
    float lr = p_.scale_learning_rate;
    scale_num_ = (1 - lr) * scale_num_ + lr * num;
    scale_den_ = (1 - lr) * scale_den_ + lr * den;
  }
}
AutoTrackResult AutoTrack::update(const cv::Mat& im) {
  if (!initialized_) throw std::logic_error("call init before update");
  if (im.empty() || im.type() != CV_8UC3)
    throw std::invalid_argument("update requires nonempty CV_8UC3 image");
  auto xf = sample(im);
  cv::Mat rf = cv::Mat::zeros(grid_, CV_32FC2);
  for (size_t k = 0; k < xf.size(); ++k) rf += mul(xf[k], filter_[k], true);
  cv::Mat response = realifft(rf);
  cv::Point pk;
  double peak;
  cv::minMaxLoc(response, nullptr, &peak, nullptr, &pk);
  auto disp = peak_newton(response, rf, pk);
  AutoTrackResult out;
  out.peak = float(peak);
  double sum = 0, sum2 = 0;
  int count = 0;
  for (int y = 0; y < response.rows; ++y)
    for (int x = 0; x < response.cols; ++x) {
      int dx = std::abs(x - pk.x), dy = std::abs(y - pk.y);
      dx = std::min(dx, response.cols - dx);
      dy = std::min(dy, response.rows - dy);
      if (dx <= 2 && dy <= 2) continue;
      float v = response.at<float>(y, x);
      sum += v;
      sum2 += v * v;
      ++count;
    }
  if (count > 0) {
    double mean = sum / count;
    out.psr = float((peak - mean) /
                    std::sqrt(std::max(1e-12, sum2 / count - mean * mean)));
  }
  bool freeze = false;
  if (!previous_response_.empty()) {
    auto cur =
        shift(response, -int(std::floor(disp.x)), -int(std::floor(disp.y)));
    auto prev = shift(previous_response_, -int(std::floor(previous_disp_.x)),
                      -int(std::floor(previous_disp_.y)));
    cv::Mat diff(grid_, CV_32F);
    for (int i = 0; i < int(diff.total()); ++i)
      diff.ptr<float>()[i] =
          std::abs(cur.ptr<float>()[i] - prev.ptr<float>()[i]) /
          std::max(1e-6f, std::abs(prev.ptr<float>()[i]));
    // Official updateRefmu uses matrix spectral norm / 1e4, not vector L2.
    cv::Mat singular;
    cv::SVD::compute(diff, singular, cv::SVD::NO_UV);
    out.variation = singular.at<float>(0) / 1e4f;
    freeze = out.variation >= p_.variation_threshold;
    ref_mu_ = p_.zeta / (1 + std::log1p(p_.nu * out.variation));
    diff = shift(diff, grid_.width / 2, grid_.height / 2);
    spatial_.setTo(1e5f);
    for (int y = support_.y; y < support_.y + support_.height; ++y)
      for (int x = support_.x; x < support_.x + support_.width; ++x)
        spatial_.at<float>(y, x) = p_.delta * std::log1p(diff.at<float>(y, x));
  }
  previous_response_ = response;
  previous_disp_ = disp;
  cv::Point2f translation(std::round(disp.x * 4 * scale_),
                          std::round(disp.y * 4 * scale_));
  pos_ += translation;
  pos_.x = std::max(0.f, std::min(float(im.cols - 1), pos_.x));
  pos_.y = std::max(0.f, std::min(float(im.rows - 1), pos_.y));
  auto xs = scale_sample(im);
  cv::Mat sr = cv::Mat::zeros(1, p_.num_scales, CV_32FC2);
  for (int y = 0; y < xs.rows; ++y)
    for (int x = 0; x < xs.cols; ++x)
      sr.at<C>(x) += cmul(scale_num_.at<C>(y, x), xs.at<C>(y, x));
  for (int x = 0; x < sr.cols; ++x)
    sr.at<C>(x) *= 1.f / (scale_den_.at<float>(x) + 1e-4f);
  cv::Mat scale_response = realifft(sr);
  cv::Point sp;
  cv::minMaxLoc(scale_response, nullptr, nullptr, nullptr, &sp);
  scale_ =
      std::max(min_scale_, std::min(max_scale_, scale_ * scale_factors_[sp.x]));
  if (!freeze) {
    // Reuse detection features with the Fourier translation used by AutoTrack.
    cv::Mat phase(grid_, CV_32FC2);
    for (int y = 0; y < grid_.height; ++y)
      for (int x = 0; x < grid_.width; ++x) {
        float a = 2 * pi *
                  (freq(x, grid_.width) * translation.x /
                       (scale_ * sample_size_.width) +
                   freq(y, grid_.height) * translation.y /
                       (scale_ * sample_size_.height));
        phase.at<C>(y, x) = {std::cos(a), std::sin(a)};
      }
    for (auto& f : xf) f = mul(f, phase);
    train(xf, false);
  }
  // Resample the scale bank at the updated scale instead of Matlab's reuse
  // shortcut.
  train_scale(scale_sample(im), false);
  ++frame_;
  out.box = box();
  out.model_updated = !freeze;
  out.temporal_weight = mu_;
  return out;
}
}  // namespace assoc_tracker_dual

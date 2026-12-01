#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "assoc_tracker_dual/autotrack.hpp"
using namespace assoc_tracker_dual;
int main(int argc, char** argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("usage: autotrack_selftest CNnorm.bin");
    cv::setNumThreads(1);
    AutoTrackParams p;
    p.color_names_path = argv[1];
    AutoTrack t(p);
    cv::Mat texture(24, 28, CV_8UC3);
    cv::RNG rng(12345);
    rng.fill(texture, cv::RNG::UNIFORM, 10, 245);
    auto image = [&](int dx, int dy) {
      cv::Mat im(220, 320, CV_8UC3, cv::Scalar(90, 90, 90));
      texture.copyTo(im(cv::Rect(90 + dx, 80 + dy, 28, 24)));
      return im;
    };
    bool threw = false;
    try {
      t.update(image(0, 0));
    } catch (const std::logic_error&) {
      threw = true;
    }
    if (!threw) throw std::runtime_error("uninitialized update accepted");
    t.init(image(0, 0), {90, 80, 28, 24});
    double err = 0;
    for (int i = 1; i <= 20; ++i) {
      auto r = t.update(image(i * 2, i));
      float e = cv::norm(
          cv::Point2f(r.box.x + r.box.width / 2, r.box.y + r.box.height / 2) -
          cv::Point2f(104 + i * 2, 92 + i));
      err += e;
      if (!std::isfinite(r.psr + r.variation + r.temporal_weight) ||
          !std::isfinite(r.box.x + r.box.y) || e > 10)
        throw std::runtime_error(
            "translation or finite-state check failed, error=" +
            std::to_string(e));
    }
    cv::Mat blank(220, 320, CV_8UC3, cv::Scalar(90, 90, 90));
    for (int i = 0; i < 5; ++i) {
      auto r = t.update(blank);
      if (!std::isfinite(r.variation + r.psr))
        throw std::runtime_error("blank frame produced NaN");
    }
    t.reset();
    if (t.initialized()) throw std::runtime_error("reset failed");
    t.init(image(0, 0), {90, 80, 28, 24});
    auto r = t.update(image(2, 1));
    if (std::abs(r.box.x - 92) > 10)
      throw std::runtime_error("reinitialize failed");
    threw = false;
    try {
      t.init(image(0, 0), {0, 0, 0, 0});
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    if (!threw) throw std::runtime_error("invalid box accepted");
    std::cout << "PASS translation mean center error=" << err / 20
              << " px; finite blank frames; reset; reinit; invalid inputs\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

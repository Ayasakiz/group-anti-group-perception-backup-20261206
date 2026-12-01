#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <sstream>

#include "assoc_tracker_dual/assoc_tracker.hpp"
#include "assoc_tracker_dual/autotrack.hpp"
using namespace assoc_tracker_dual;
using Clock = std::chrono::steady_clock;
float iou(cv::Rect2f a, cv::Rect2f b) {
  float i = (a & b).area();
  return i / std::max(1e-6f, a.area() + b.area() - i);
}
cv::Point2f center(cv::Rect2f b) {
  return {b.x + b.width / 2, b.y + b.height / 2};
}
float distance(cv::Rect2f a, cv::Rect2f b) {
  return cv::norm(center(a) - center(b));
}
cv::Rect2f rect(const Detection& d) { return {d.xmin, d.ymin, d.w(), d.h()}; }
void draw(cv::Mat& im, cv::Rect2f box, const cv::Scalar& color,
          const std::string& label) {
  cv::rectangle(im, box, color, 2);
  cv::putText(im, label,
              {std::max(0, int(box.x)), std::max(85, int(box.y) - 5)},
              cv::FONT_HERSHEY_SIMPLEX, .45, color, 1, cv::LINE_AA);
}
void emit(std::ofstream& csv, int f, const std::string& mode,
          const AutoTrackResult& r, double ms, bool correction,
          const std::vector<Detection>& d) {
  float best = 0, dist = 1e9;
  for (auto& a : d) {
    best = std::max(best, iou(r.box, rect(a)));
    dist = std::min(dist, distance(r.box, rect(a)));
  }
  csv << f << ',' << mode << ',' << r.box.x << ',' << r.box.y << ','
      << r.box.width << ',' << r.box.height << ',' << r.peak << ',' << r.psr
      << ',' << r.variation << ',' << r.temporal_weight << ','
      << r.model_updated << ',' << ms << ',' << correction << ',' << best << ','
      << (d.empty() ? -1 : dist) << ',' << d.size() << '\n';
}
int main(int argc, char** argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("usage: autotrack_benchmark config.json");
    cv::setNumThreads(1);
    cv::FileStorage cfg(argv[1], cv::FileStorage::READ);
    if (!cfg.isOpened()) throw std::runtime_error("cannot open config");
    std::string video, detfile, out, cn;
    cfg["video"] >> video;
    cfg["detections"] >> detfile;
    cfg["output"] >> out;
    cfg["color_names"] >> cn;
    int start = int(cfg["init_frame"]), limit = int(cfg["max_frames"]);
    std::vector<float> b;
    cfg["init_box"] >> b;
    if (b.size() != 4) throw std::runtime_error("init_box must be xywh");
    cv::Rect2f init(b[0], b[1], b[2], b[3]);
    cv::FileStorage dfs(detfile, cv::FileStorage::READ);
    if (!dfs.isOpened()) throw std::runtime_error("cannot read detections");
    std::vector<std::vector<Detection>> detections;
    for (auto fn : dfs["frames"]) {
      std::vector<Detection> ds;
      for (auto dn : fn) {
        std::vector<float> v;
        dn >> v;
        if (v.size() < 6) throw std::runtime_error("invalid detection record");
        Detection d;
        d.xmin = v[0];
        d.ymin = v[1];
        d.xmax = v[2];
        d.ymax = v[3];
        d.confidence = v[4];
        d.cls = int(v[5]);
        ds.push_back(d);
      }
      detections.push_back(ds);
    }
    cv::VideoCapture cap(video);
    if (!cap.isOpened()) throw std::runtime_error("cannot open video " + video);
    int width = int(cap.get(cv::CAP_PROP_FRAME_WIDTH)),
        height = int(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = cap.get(cv::CAP_PROP_FPS);
    cv::VideoWriter writer(out + "/overlay.mp4",
                           cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps,
                           {width, height});
    if (!writer.isOpened())
      throw std::runtime_error("cannot open video writer");
    std::ofstream csv(out + "/tracks.csv");
    if (!csv) throw std::runtime_error("cannot open tracks.csv");
    csv << std::setprecision(8)
        << "frame,mode,x,y,w,h,peak,psr,variation,mu,updated,step_ms,detector_"
           "correction,nearest_det_iou,nearest_det_center_px,det_count\n";
    AutoTrackParams p;
    p.color_names_path = cn;
    AutoTrack pure(p), hybrid(p);
    AssocParams ap;
    ap.init_confirm_frames = 1;
    ap.init_window_size = 1;
    ap.init_required_hits = 1;
    ap.gate_dist_abs_min = 100;
    ap.box_blend_alpha = .8f;
    ap.max_missed_tracking = 15;
    ap.max_lost_frames = 20;
    ap.tracking_far_candidate_enable = true;
    ap.use_velocity = true;
    AssocTracker assoc(ap);
    int i = 0, last_correction = start;
    cv::Mat frame;
    auto wall = Clock::now();
    while (cap.read(frame)) {
      if (limit > 0 && i >= limit) break;
      if (i >= int(detections.size()))
        throw std::runtime_error("detections shorter than video");
      const auto& ds = detections[i];
      if (i < start) {
        cv::putText(frame, "WAITING FOR INITIALIZATION", {16, 28},
                    cv::FONT_HERSHEY_SIMPLEX, .6, {255, 255, 255}, 2);
        writer.write(frame);
        ++i;
        continue;
      }
      AutoTrackResult pr, hr, ar;
      double pm = 0, hm = 0, am = 0;
      bool correction = false;
      if (i == start) {
        auto t = Clock::now();
        pure.init(frame, init);
        pm =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        hybrid.init(frame, init);
        hm =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        Detection d;
        d.xmin = init.x;
        d.ymin = init.y;
        d.xmax = init.x + init.width;
        d.ymax = init.y + init.height;
        d.confidence = 1;
        t = Clock::now();
        assoc.step(frame, {d});
        am =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        pr.box = hr.box = ar.box = init;
      } else {
        auto t = Clock::now();
        pr = pure.update(frame);
        pm =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        hr = hybrid.update(frame);
        // Deployment experiment: local detector correction whenever a gated
        // detection is available. No global target switch; candidate must lie
        // in the current local gate.
        if (i - last_correction >= 1) {
          int best = -1;
          float cost = 1e9;
          float gate = std::max(100.f, 6 * std::sqrt(hr.box.area()));
          for (int k = 0; k < int(ds.size()); ++k) {
            auto rb = rect(ds[k]);
            float d = distance(hr.box, rb),
                  ratio = rb.area() / std::max(1.f, hr.box.area());
            if (ds[k].confidence < .4f || d > gate || ratio < .15f || ratio > 6)
              continue;
            float c = d / gate + .1f * std::abs(std::log(ratio));
            if (c < cost) {
              cost = c;
              best = k;
            }
          }
          if (best >= 0) {
            hr.box = rect(ds[best]);
            hybrid.init(frame, hr.box);
            last_correction = i;
            correction = true;
          }
        }
        hm =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        auto result = assoc.step(frame, ds);
        am =
            std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        if (result.has_box)
          ar.box = {result.box[0], result.box[1], result.box[2], result.box[3]};
      }
      emit(csv, i, "pure", pr, pm, false, ds);
      emit(csv, i, "hybrid", hr, hm, correction, ds);
      emit(csv, i, "assoc", ar, am, false, ds);
      for (auto& d : ds) cv::rectangle(frame, rect(d), {130, 130, 130}, 1);
      draw(frame, pr.box, {0, 255, 0}, "AutoTrack");
      draw(frame, hr.box, {0, 200, 255}, "AutoTrack+YOLO");
      if (ar.box.area() > 0) draw(frame, ar.box, {255, 100, 30}, "Assoc C++");
      cv::rectangle(frame, {0, 0, width, 74}, {20, 20, 20}, -1);
      cv::putText(
          frame,
          "Frame " + std::to_string(i) +
              " | pure AutoTrack green | YOLO correction yellow | Assoc blue",
          {12, 24}, cv::FONT_HERSHEY_SIMPLEX, .55, {240, 240, 240}, 1,
          cv::LINE_AA);
      std::ostringstream text;
      text << std::fixed << std::setprecision(1) << "PSR " << pr.psr
           << " | update " << pr.model_updated << " | tracker " << pm
           << " ms | corrected " << correction;
      cv::putText(frame, text.str(), {12, 53}, cv::FONT_HERSHEY_SIMPLEX, .5,
                  {230, 230, 230}, 1, cv::LINE_AA);
      writer.write(frame);
      ++i;
      if (i % 300 == 0)
        std::cout << video << " frame " << i << '\n' << std::flush;
    }
    if (i <= start)
      throw std::runtime_error("initialization frame not decoded");
    if (limit <= 0 && i != int(detections.size()))
      throw std::runtime_error(
          "video decoded frame count differs from detection records");
    std::cout << "DONE " << i << " frames, wall "
              << std::chrono::duration<double>(Clock::now() - wall).count()
              << " s\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "ERROR " << e.what() << '\n';
    return 1;
  }
}

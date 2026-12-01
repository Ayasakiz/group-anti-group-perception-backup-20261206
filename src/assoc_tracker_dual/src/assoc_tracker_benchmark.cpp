// Offline benchmark for the native AssocTracker (the C++ port of the Python
// association tracker). No detector, no AutoTrack, no ROS: detections come
// from a cached per-frame JSON recorded with the real YOLO model.
//
// usage: assoc_tracker_benchmark config.json
//
// config.json:
//   video, detections, output, init_frame, init_box[xywh], max_frames
//   params|assoc       : AssocParams fields (launch-style names accepted)
//   params_alt         : optional second parameter set; when present both
//                        trackers run on the same frames and the overlay shows
//                        both boxes plus enlarged target crops
//   label_base/label_alt : names written into tracks.csv and the overlay
//   detection_conf_min : confidence floor applied to tracker input only
//   write_overlay      : 0/1, default 1
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <sstream>

#include "assoc_tracker_dual/assoc_tracker.hpp"

using namespace assoc_tracker_dual;
using Clock = std::chrono::steady_clock;

namespace {
cv::Rect2f rect(const Detection& d) { return {d.xmin, d.ymin, d.w(), d.h()}; }
cv::Point2f center(cv::Rect2f b) {
  return {b.x + b.width / 2, b.y + b.height / 2};
}
float distance(cv::Rect2f a, cv::Rect2f b) {
  return cv::norm(center(a) - center(b));
}
float iou(cv::Rect2f a, cv::Rect2f b) {
  float i = (a & b).area();
  return i / std::max(1e-6f, a.area() + b.area() - i);
}

void read_assoc_params(const cv::FileNode& n, AssocParams& p) {
  if (n.isNone()) return;
#define ASSOC_PARAM(name)      \
  if (!n[#name].isNone()) n[#name] >> p.name
  ASSOC_PARAM(hist_h_bins);
  ASSOC_PARAM(hist_s_bins);
  ASSOC_PARAM(hist_inner_ratio);
  ASSOC_PARAM(s_min);
  ASSOC_PARAM(v_min);
  ASSOC_PARAM(v_max);
  ASSOC_PARAM(gate_dist_ratio);
  ASSOC_PARAM(gate_dist_abs_min);
  ASSOC_PARAM(gate_area_ratio_min);
  ASSOC_PARAM(gate_area_ratio_max);
  ASSOC_PARAM(gate_iou_min);
  ASSOC_PARAM(gate_hist_dist);
  ASSOC_PARAM(w_dist);
  ASSOC_PARAM(w_area);
  ASSOC_PARAM(w_hist);
  ASSOC_PARAM(w_iou);
  ASSOC_PARAM(box_blend_alpha);
  ASSOC_PARAM(hist_blend_beta);
  ASSOC_PARAM(hist_update_cost_th);
  ASSOC_PARAM(init_confirm_frames);
  ASSOC_PARAM(init_window_size);
  ASSOC_PARAM(init_required_hits);
  ASSOC_PARAM(max_missed_tracking);
  ASSOC_PARAM(max_lost_frames);
  ASSOC_PARAM(lost_gate_inflate);
  ASSOC_PARAM(lost_gate_iou_min);
  ASSOC_PARAM(lost_reacquire_confirm_frames);
  ASSOC_PARAM(lost_reacquire_iou_min);
  ASSOC_PARAM(miss_retry_inflate);
  ASSOC_PARAM(tracking_switch_confirm_frames);
  ASSOC_PARAM(tracking_switch_dist_ratio);
  ASSOC_PARAM(tracking_switch_dist_abs_min);
  ASSOC_PARAM(tracking_switch_iou_min);
  ASSOC_PARAM(tracking_switch_candidate_iou_min);
  ASSOC_PARAM(tracking_switch_candidate_dist_ratio);
  ASSOC_PARAM(tracking_switch_candidate_dist_abs_min);
  ASSOC_PARAM(tracking_far_candidate_enable);
  ASSOC_PARAM(tracking_far_candidate_conf_min);
  ASSOC_PARAM(tracking_far_candidate_hist_dist);
  ASSOC_PARAM(init_strategy);
  ASSOC_PARAM(init_conf_threshold);
  ASSOC_PARAM(init_candidate_max_missed);
  ASSOC_PARAM(use_velocity);
  ASSOC_PARAM(velocity_lr);
  ASSOC_PARAM(iff_temporal_enable);
  ASSOC_PARAM(iff_temporal_window);
  ASSOC_PARAM(iff_temporal_min_obs);
#undef ASSOC_PARAM
}

// 64x48 source pixels around the box centre, scaled 4x so a 6 px target is
// actually visible in the comparison video.
cv::Mat zoom_crop(const cv::Mat& frame, cv::Rect2f box, cv::Size out,
                  const cv::Scalar& color) {
  const int cw = 64, ch = 48;
  const cv::Point2f c = center(box);
  const int x0 = int(std::lround(c.x)) - cw / 2;
  const int y0 = int(std::lround(c.y)) - ch / 2;
  cv::Mat crop(ch, cw, frame.type(), cv::Scalar(35, 35, 35));
  for (int y = 0; y < ch; ++y)
    for (int x = 0; x < cw; ++x) {
      const int sx = x0 + x, sy = y0 + y;
      if (sx < 0 || sy < 0 || sx >= frame.cols || sy >= frame.rows) continue;
      crop.at<cv::Vec3b>(y, x) = frame.at<cv::Vec3b>(sy, sx);
    }
  cv::rectangle(crop,
                {int(box.x) - x0, int(box.y) - y0,
                 std::max(1, int(box.width)), std::max(1, int(box.height))},
                color, 1);
  cv::Mat big;
  cv::resize(crop, big, out, 0, 0, cv::INTER_NEAREST);
  return big;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("usage: assoc_tracker_benchmark config.json");
    cv::setNumThreads(1);
    cv::FileStorage cfg(argv[1], cv::FileStorage::READ);
    if (!cfg.isOpened()) throw std::runtime_error("cannot open config");
    std::string video, detfile, out;
    cfg["video"] >> video;
    cfg["detections"] >> detfile;
    cfg["output"] >> out;
    int start = int(cfg["init_frame"]), limit = int(cfg["max_frames"]);
    std::vector<float> b;
    cfg["init_box"] >> b;
    if (b.size() != 4) throw std::runtime_error("init_box must be xywh");
    cv::Rect2f init(b[0], b[1], b[2], b[3]);
    float conf_min = 0, conf_alt = -1, overlay_on = 1;
    if (!cfg["detection_conf_min"].isNone()) cfg["detection_conf_min"] >> conf_min;
    if (!cfg["detection_conf_min_alt"].isNone())
      cfg["detection_conf_min_alt"] >> conf_alt;
    if (conf_alt < 0) conf_alt = conf_min;
    if (!cfg["write_overlay"].isNone()) cfg["write_overlay"] >> overlay_on;
    std::string label_base = "base", label_alt = "alt";
    if (!cfg["label_base"].isNone()) cfg["label_base"] >> label_base;
    if (!cfg["label_alt"].isNone()) cfg["label_alt"] >> label_alt;
    const bool dual = !cfg["params_alt"].isNone();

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

    // Shared defaults; the benchmark pins initialization to the given first
    // box so every parameter set starts identically.
    auto make_params = [&](const char* node, AssocParams& p) {
      p.init_confirm_frames = 1;
      p.init_window_size = 1;
      p.init_required_hits = 1;
      p.gate_dist_abs_min = 100;
      p.box_blend_alpha = .8f;
      p.max_missed_tracking = 15;
      p.max_lost_frames = 20;
      p.tracking_far_candidate_enable = true;
      p.use_velocity = true;
      if (node != nullptr) read_assoc_params(cfg[node], p);
    };
    AssocParams p_base, p_alt;
    make_params("params", p_base);
    if (cfg["params"].isNone()) read_assoc_params(cfg["assoc"], p_base);
    if (dual) make_params("params_alt", p_alt);
    AssocTracker t_base(p_base);
    AssocTracker t_alt(dual ? p_alt : p_base);

    cv::VideoCapture cap(video);
    if (!cap.isOpened()) throw std::runtime_error("cannot open video " + video);
    int width = int(cap.get(cv::CAP_PROP_FRAME_WIDTH)),
        height = int(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = cap.get(cv::CAP_PROP_FPS);
    const int panel = dual && overlay_on > 0 ? 196 : 0;
    cv::VideoWriter writer;
    if (overlay_on > 0) {
      writer.open(out + "/overlay.mp4",
                  cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps,
                  {width, height + panel});
      if (!writer.isOpened()) throw std::runtime_error("cannot open writer");
    }
    std::ofstream csv(out + "/tracks.csv");
    if (!csv) throw std::runtime_error("cannot open tracks.csv");
    csv << std::setprecision(8)
        << "frame,mode,x,y,w,h,step_ms,state,hit,missed,lost_frames,last_cost,"
           "nearest_det_iou,nearest_det_center_px,det_count\n";

    const cv::Scalar c_base(255, 128, 32);   // BGR blue
    const cv::Scalar c_alt(32, 220, 72);     // BGR green

    int i = 0;
    cv::Mat frame;
    auto wall = Clock::now();
    while (cap.read(frame)) {
      if (limit > 0 && i >= limit) break;
      if (i >= int(detections.size()))
        throw std::runtime_error("detections shorter than video");
      const auto& ds = detections[i];
      std::vector<Detection> buf_base, buf_alt;
      auto filtered = [&](float floor, std::vector<Detection>& buf) -> const std::vector<Detection>& {
        if (floor <= 0) return ds;
        buf.reserve(ds.size());
        for (const auto& d : ds)
          if (d.confidence >= floor) buf.push_back(d);
        return buf;
      };
      const auto& dets = filtered(conf_min, buf_base);
      const auto& dets_alt = dual ? filtered(conf_alt, buf_alt) : dets;
      if (i < start) {
        if (overlay_on > 0) {
          cv::putText(frame, "WAITING FOR INITIALIZATION", {16, 28},
                      cv::FONT_HERSHEY_SIMPLEX, .6, {255, 255, 255}, 2);
          writer.write(frame);
        }
        ++i;
        continue;
      }

      Detection seed;
      seed.xmin = init.x;
      seed.ymin = init.y;
      seed.xmax = init.x + init.width;
      seed.ymax = init.y + init.height;
      seed.confidence = 1;

      double ms_base = 0, ms_alt = 0;
      TrackerStepResult r_base, r_alt;
      {
        auto t = Clock::now();
        r_base = (i == start) ? t_base.step(frame, {seed}) : t_base.step(frame, dets);
        ms_base = std::chrono::duration<double, std::milli>(Clock::now() - t).count();
      }
      if (dual) {
        auto t = Clock::now();
        r_alt = (i == start) ? t_alt.step(frame, {seed}) : t_alt.step(frame, dets_alt);
        ms_alt = std::chrono::duration<double, std::milli>(Clock::now() - t).count();
      }

      auto emit_row = [&](const std::string& label, const TrackerStepResult& r,
                          const AssocTracker& tr, double ms) {
        cv::Rect2f box = r.has_box
                             ? cv::Rect2f(r.box[0], r.box[1], r.box[2], r.box[3])
                             : init;
        float best_iou = 0, best_dist = 1e9f;
        for (const auto& d : ds) {
          best_iou = std::max(best_iou, iou(box, rect(d)));
          best_dist = std::min(best_dist, distance(box, rect(d)));
        }
        csv << i << ',' << label << ',' << box.x << ',' << box.y << ','
            << box.width << ',' << box.height << ',' << ms << ','
            << int(r.state) << ',' << tr.last_step_hit << ','
            << tr.missed_streak << ',' << tr.lost_frames << ','
            << (std::isfinite(tr.last_cost) ? tr.last_cost : -1) << ','
            << best_iou << ',' << (ds.empty() ? -1 : best_dist) << ','
            << ds.size() << '\n';
      };
      emit_row(label_base, r_base, t_base, ms_base);
      if (dual) emit_row(label_alt, r_alt, t_alt, ms_alt);

      if (overlay_on > 0) {
        for (const auto& d : ds) cv::rectangle(frame, rect(d), {130, 130, 130}, 1);
        cv::Rect2f box_base = r_base.has_box
                                  ? cv::Rect2f(r_base.box[0], r_base.box[1],
                                               r_base.box[2], r_base.box[3])
                                  : init;
        cv::Rect2f box_alt = r_alt.has_box
                                 ? cv::Rect2f(r_alt.box[0], r_alt.box[1],
                                              r_alt.box[2], r_alt.box[3])
                                 : init;
        cv::rectangle(frame, box_base, c_base, 2);
        cv::putText(frame, label_base,
                    {std::max(0, int(box_base.x)), std::max(85, int(box_base.y) - 5)},
                    cv::FONT_HERSHEY_SIMPLEX, .45, c_base, 1, cv::LINE_AA);
        if (dual) {
          cv::rectangle(frame, box_alt, c_alt, 2);
          cv::putText(frame, label_alt,
                      {std::max(0, int(box_alt.x)), std::max(120, int(box_alt.y) - 5)},
                      cv::FONT_HERSHEY_SIMPLEX, .45, c_alt, 1, cv::LINE_AA);
        }

        cv::Mat canvas;
        if (panel > 0) {
          canvas = cv::Mat(height + panel, width, frame.type(),
                           cv::Scalar(22, 22, 22));
          frame.copyTo(canvas(cv::Rect(0, 0, width, height)));
          cv::Mat zb = zoom_crop(frame, box_base, {192, 144}, c_base);
          cv::Mat za = zoom_crop(frame, box_alt, {192, 144}, c_alt);
          zb.copyTo(canvas(cv::Rect(20, height + 42, 192, 144)));
          za.copyTo(canvas(cv::Rect(232, height + 42, 192, 144)));
          cv::putText(canvas, label_base + " (" + std::to_string(int(ms_base)) +
                                   " ms)",
                      {20, height + 30}, cv::FONT_HERSHEY_SIMPLEX, .5, c_base,
                      1, cv::LINE_AA);
          cv::putText(canvas, label_alt + " (" + std::to_string(int(ms_alt)) +
                                   " ms)",
                      {232, height + 30}, cv::FONT_HERSHEY_SIMPLEX, .5, c_alt,
                      1, cv::LINE_AA);
          const float di = iou(box_base, box_alt);
          std::ostringstream info;
          info << std::fixed << std::setprecision(2)
               << "frame " << i << " | box IoU old/new " << di
               << " | dets " << ds.size()
               << " | enlarged 64x48 source px (4x, nearest)";
          cv::putText(canvas, info.str(), {446, height + 60},
                      cv::FONT_HERSHEY_SIMPLEX, .5, {225, 225, 225}, 1,
                      cv::LINE_AA);
          writer.write(canvas);
        } else {
          cv::rectangle(frame, {0, 0, width, 52}, {20, 20, 20}, -1);
          std::ostringstream text;
          text << std::fixed << std::setprecision(1) << "Frame " << i
               << " | state " << int(r_base.state) << " | " << ms_base << " ms"
               << " | det " << ds.size();
          cv::putText(frame, text.str(), {12, 32}, cv::FONT_HERSHEY_SIMPLEX,
                      .55, {240, 240, 240}, 1, cv::LINE_AA);
          writer.write(frame);
        }
      }
      ++i;
      if (i % 300 == 0)
        std::cout << video << " frame " << i << '\n' << std::flush;
    }
    if (i <= start) throw std::runtime_error("initialization frame not decoded");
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

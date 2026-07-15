/**
 * bench_dsst_dual.cpp
 *
 * 使用本地视频文件 + 嵌入 Python YOLO 测试 kcf_csrt_track_dual 包中的 DSST 跟踪器。
 * 不依赖 ROS，直接链接包内 dsst_tracker / fhog 实现。
 *
 * 编译方式：catkin_make --pkg kcf_csrt_track_dual
 * 运行方式：./devel/lib/kcf_csrt_track_dual/bench_dsst_dual [选项]
 */

#include "kcf_csrt_track_dual/dsst_tracker.h"

#include <Python.h>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

// ==================== 工具函数 ====================

static double nowSec()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static std::string timestamp()
{
    auto t = std::time(nullptr);
    auto tm = *std::localtime(&t);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return std::string(buf);
}

// ==================== Python YOLO 封装 ====================

struct Detection {
    float x1, y1, x2, y2, conf;
    int cls;
};

class PyYOLO {
public:
    PyYOLO() : pModel_(nullptr), pDevice_("cpu") {}
    ~PyYOLO() { Py_XDECREF(pModel_); }

    bool load(const std::string& yolo_dir, const std::string& weights,
              float conf, float iou_thresh, bool use_half, const std::string& device)
    {
        pDevice_ = device;
        PyObject* pTorchHub = PyImport_ImportModule("torch");
        if (!pTorchHub) { PyErr_Print(); return false; }

        PyObject* pHub = PyObject_GetAttrString(pTorchHub, "hub");
        Py_DECREF(pTorchHub);
        if (!pHub) { PyErr_Print(); return false; }

        PyObject* pLoadFn = PyObject_GetAttrString(pHub, "load");
        Py_DECREF(pHub);
        if (!pLoadFn) { PyErr_Print(); return false; }

        PyObject* pArgs = Py_BuildValue("(sss)", yolo_dir.c_str(), "custom", weights.c_str());
        PyObject* pKwargs = PyDict_New();
        PyDict_SetItemString(pKwargs, "source", PyUnicode_FromString("local"));
        PyDict_SetItemString(pKwargs, "device", PyUnicode_FromString(device.c_str()));

        pModel_ = PyObject_Call(pLoadFn, pArgs, pKwargs);
        Py_DECREF(pLoadFn); Py_DECREF(pArgs); Py_DECREF(pKwargs);
        if (!pModel_) { PyErr_Print(); return false; }

        PyObject_SetAttrString(pModel_, "conf", PyFloat_FromDouble(conf));
        PyObject_SetAttrString(pModel_, "iou", PyFloat_FromDouble(iou_thresh));
        PyObject_SetAttrString(pModel_, "max_det", PyLong_FromLong(20));

        if (use_half && device.find("cuda") != std::string::npos) {
            PyObject* pHalf = PyObject_CallMethod(pModel_, "half", nullptr);
            if (pHalf) Py_DECREF(pHalf);
        }

        return true;
    }

    std::vector<Detection> detect(const cv::Mat& frame, int imgsz)
    {
        std::vector<Detection> dets;
        if (!pModel_) return dets;

        PyObject* pNp = PyImport_ImportModule("numpy");
        if (!pNp) { PyErr_Print(); return dets; }

        PyObject* pArray = createNumpyArray(frame);
        if (!pArray) { Py_DECREF(pNp); return dets; }

        PyObject* pArgs = PyTuple_New(1);
        PyTuple_SetItem(pArgs, 0, pArray);
        PyObject* pKwargs = PyDict_New();
        PyDict_SetItemString(pKwargs, "size", PyLong_FromLong(imgsz));

        PyObject* pResult = PyObject_Call(pModel_, pArgs, pKwargs);
        Py_DECREF(pArgs); Py_DECREF(pKwargs); Py_DECREF(pNp);
        if (!pResult) { PyErr_Print(); return dets; }

        PyObject* pXyxy = PyObject_GetAttrString(pResult, "xyxy");
        if (!pXyxy) { PyErr_Print(); Py_DECREF(pResult); return dets; }

        PyObject* pDet = PyObject_GetItem(pXyxy, PyLong_FromLong(0));
        Py_DECREF(pXyxy);
        if (!pDet) { PyErr_Print(); Py_DECREF(pResult); return dets; }

        PyObject* pCpu = PyObject_CallMethod(pDet, "cpu", nullptr);
        Py_DECREF(pDet);
        if (!pCpu) { PyErr_Print(); Py_DECREF(pResult); return dets; }

        PyObject* pNumpyArr = PyObject_CallMethod(pCpu, "numpy", nullptr);
        Py_DECREF(pCpu);
        if (!pNumpyArr) { PyErr_Print(); Py_DECREF(pResult); return dets; }

        PyObject* pShape = PyObject_GetAttrString(pNumpyArr, "shape");
        long nrows = 0;
        if (pShape && PyTuple_Check(pShape) && PyTuple_Size(pShape) >= 1)
            nrows = PyLong_AsLong(PyTuple_GetItem(pShape, 0));
        Py_XDECREF(pShape);

        for (long i = 0; i < nrows; ++i) {
            Detection d;
            for (int j = 0; j < 6; ++j) {
                PyObject* pIdx = Py_BuildValue("(li)", i, j);
                PyObject* pVal = PyObject_GetItem(pNumpyArr, pIdx);
                Py_DECREF(pIdx);
                float v = static_cast<float>(PyFloat_AsDouble(pVal));
                Py_DECREF(pVal);
                switch (j) {
                    case 0: d.x1 = v; break;
                    case 1: d.y1 = v; break;
                    case 2: d.x2 = v; break;
                    case 3: d.y2 = v; break;
                    case 4: d.conf = v; break;
                    case 5: d.cls = static_cast<int>(v); break;
                }
            }
            dets.push_back(d);
        }

        Py_DECREF(pNumpyArr);
        Py_DECREF(pResult);
        return dets;
    }

    std::string deviceStr() const { return pDevice_; }

private:
    PyObject* pModel_;
    std::string pDevice_;

    PyObject* createNumpyArray(const cv::Mat& frame)
    {
        PyObject* pNp = PyImport_ImportModule("numpy");
        if (!pNp) { PyErr_Print(); return nullptr; }

        int h = frame.rows, w = frame.cols, ch = frame.channels();
        cv::Mat cont;
        if (frame.isContinuous()) cont = frame;
        else cont = frame.clone();

        PyObject* pBytes = PyBytes_FromStringAndSize(
            reinterpret_cast<const char*>(cont.data), h * w * ch);
        PyObject* pFromBuf = PyObject_GetAttrString(pNp, "frombuffer");
        PyObject* pDtype = PyObject_GetAttrString(pNp, "uint8");
        PyObject* pArr = PyObject_CallFunctionObjArgs(pFromBuf, pBytes, pDtype, nullptr);
        Py_DECREF(pFromBuf); Py_DECREF(pDtype); Py_DECREF(pBytes);

        if (!pArr) { PyErr_Print(); Py_DECREF(pNp); return nullptr; }

        PyObject* pCopy = PyObject_CallMethod(pArr, "copy", nullptr);
        Py_DECREF(pArr);
        if (!pCopy) { PyErr_Print(); Py_DECREF(pNp); return nullptr; }

        PyObject* pShaped = PyObject_CallMethod(pCopy, "reshape", "(iii)", h, w, ch);
        Py_DECREF(pCopy);
        Py_DECREF(pNp);
        return pShaped;
    }
};

// ==================== BBox 工具 ====================

struct BBox { double x, y, w, h; };

static const Detection* pickBest(const std::vector<Detection>& dets, const BBox& last)
{
    if (dets.empty()) return nullptr;
    double cx = last.x + last.w / 2.0, cy = last.y + last.h / 2.0;
    const Detection* best = nullptr;
    double best_dist = 1e18;
    for (auto& d : dets) {
        double dcx = (d.x1 + d.x2) / 2.0, dcy = (d.y1 + d.y2) / 2.0;
        double dist = (dcx - cx) * (dcx - cx) + (dcy - cy) * (dcy - cy);
        if (dist < best_dist) { best_dist = dist; best = &d; }
    }
    return best;
}

static const Detection* pickHighestConfMinSize(const std::vector<Detection>& dets, int min_box_size)
{
    const Detection* best = nullptr;
    float best_conf = -1.0f;
    for (const auto& d : dets) {
        double w = d.x2 - d.x1, h = d.y2 - d.y1;
        if (w < min_box_size || h < min_box_size) continue;
        if (d.conf > best_conf) { best_conf = d.conf; best = &d; }
    }
    return best;
}

static double computeIoU(const BBox& a, const BBox& b)
{
    double ax2 = a.x + a.w, ay2 = a.y + a.h;
    double bx2 = b.x + b.w, by2 = b.y + b.h;
    double ix1 = std::max(a.x, b.x), iy1 = std::max(a.y, b.y);
    double ix2 = std::min(ax2, bx2), iy2 = std::min(ay2, by2);
    double iw = std::max(0.0, ix2 - ix1), ih = std::max(0.0, iy2 - iy1);
    double inter = iw * ih;
    double uni = a.w * a.h + b.w * b.h - inter;
    return (uni > 0) ? (inter / uni) : 0.0;
}

static double bboxDiag(const BBox& b)
{
    return std::sqrt(std::max(1e-6, b.w * b.w + b.h * b.h));
}

static double bboxCenterDist(const BBox& a, const BBox& b)
{
    double acx = a.x + 0.5 * a.w, acy = a.y + 0.5 * a.h;
    double bcx = b.x + 0.5 * b.w, bcy = b.y + 0.5 * b.h;
    double dx = acx - bcx, dy = acy - bcy;
    return std::sqrt(dx * dx + dy * dy);
}

static double sizeSimilarity(const BBox& a, const BBox& b)
{
    if (a.w <= 0 || a.h <= 0 || b.w <= 0 || b.h <= 0) return 0.0;
    double rw = std::min(a.w, b.w) / std::max(a.w, b.w);
    double rh = std::min(a.h, b.h) / std::max(a.h, b.h);
    return rw * rh;
}

static const Detection* pickRecoveryCandidate(const std::vector<Detection>& dets,
                                              const BBox& last_roi, int min_box_size,
                                              int lost_count, int max_lost_frames, float base_conf)
{
    if (dets.empty()) return nullptr;
    const Detection* best = nullptr;
    double best_score = -1e18;
    const double last_diag = bboxDiag(last_roi);
    const double search_radius = last_diag * (1.6 + 0.2 * std::min(lost_count, 8));
    const float conf_gate = std::max(0.12f, std::min(0.55f, base_conf - 0.08f));

    for (const auto& d : dets) {
        double w = d.x2 - d.x1, h = d.y2 - d.y1;
        if (w < min_box_size || h < min_box_size) continue;
        if (d.conf < conf_gate) continue;
        BBox cand = {static_cast<double>(d.x1), static_cast<double>(d.y1), w, h};
        double dist = bboxCenterDist(last_roi, cand);
        if (lost_count <= max_lost_frames && dist > search_radius) continue;
        double iou = computeIoU(last_roi, cand);
        double sim = sizeSimilarity(last_roi, cand);
        double dist_norm = dist / std::max(1.0, search_radius);
        double score = 0.55 * d.conf + 0.25 * iou + 0.20 * sim - 0.20 * dist_norm;
        if (score > best_score) { best_score = score; best = &d; }
    }
    return best;
}

// ==================== YOLO 校正/恢复 ====================

static bool applyYoloCorrectionDSST(dsst::DSSTTracker& tracker, const dsst::DSSTParams& params,
                                     const cv::Mat& frame,
                                     const std::vector<Detection>& dets, BBox& last_roi,
                                     int min_box_size, double iou_threshold)
{
    const Detection* best = pickBest(dets, last_roi);
    if (!best) return false;
    double w_y = best->x2 - best->x1, h_y = best->y2 - best->y1;
    if (w_y < min_box_size || h_y < min_box_size) return false;
    BBox yolo_box = {static_cast<double>(best->x1), static_cast<double>(best->y1), w_y, h_y};
    double iou = computeIoU(last_roi, yolo_box);
    double sim = sizeSimilarity(last_roi, yolo_box);
    double dist = bboxCenterDist(last_roi, yolo_box);
    bool geom_close = dist <= (bboxDiag(last_roi) * 1.2);
    bool pass_iou = iou >= iou_threshold;
    if (!pass_iou && !(geom_close && sim >= 0.35)) return false;

    cv::Rect2d reinit_rect(yolo_box.x, yolo_box.y, yolo_box.w, yolo_box.h);
    tracker = dsst::DSSTTracker(params);
    if (tracker.init(frame, reinit_rect)) { last_roi = yolo_box; return true; }
    return false;
}

static bool applyYoloRecoveryDSST(dsst::DSSTTracker& tracker, const dsst::DSSTParams& params,
                                    const cv::Mat& frame,
                                    const std::vector<Detection>& dets, BBox& last_roi,
                                    int min_box_size)
{
    const Detection* best = pickHighestConfMinSize(dets, min_box_size);
    if (!best) return false;
    double w_y = best->x2 - best->x1, h_y = best->y2 - best->y1;
    BBox yolo_box = {static_cast<double>(best->x1), static_cast<double>(best->y1), w_y, h_y};
    cv::Rect2d reinit_rect(yolo_box.x, yolo_box.y, yolo_box.w, yolo_box.h);
    tracker = dsst::DSSTTracker(params);
    if (tracker.init(frame, reinit_rect)) { last_roi = yolo_box; return true; }
    return false;
}

// ==================== 参数 ====================

struct Args {
    std::string video = "/home/ubuntu/video/PLD80Amipi_pinggu_video_20260208_080510_25mm.mp4";
    std::string yolo_dir = "/home/ubuntu/yolov5";
    std::string yolo_model = "/home/ubuntu/catkin_ws/yolov5_ros/yolov5n_best.pt";
    std::string device = "auto";
    std::string bbox_str;
    double start_sec = 0.0;
    int proc_width = 0;
    int min_init_size = 10;
    int yolo_imgsz = 640;
    int yolo_interval = 5;
    float conf = 0.25f;
    float iou_thresh = 0.45f;
    double iou_threshold = 0.1;
    bool no_half = false;
    bool no_show = false;
    int console_interval = 5;
    std::string save_video;
    double save_fps = 0.0;
    std::string save_codec = "mp4v";
    double max_run_sec = 60.0;
    int max_lost_frames = 10;

    bool use_gray = true;
    bool use_cn = true;

    int n_scales = 41;
    double scale_step = 1.03;
    int scale_interval = 1;
    int scale_max_area = 512;
    double max_scale_step = 1.03;
    double scale_damping = 0.6;
    double min_peak_update = 0.01;
    double lambdar = 0.0001;
    double padding = 3.0;
    double sigma = 0.6;
    double interp_factor = 0.025;
    int template_size = 200;
    double scale_lr = 0.04;
};

static void printUsage()
{
    std::cerr
        << "用法: bench_dsst_dual [选项]\n"
        << "  --video PATH            视频路径\n"
        << "  --yolo-dir PATH         YOLOv5 仓库路径\n"
        << "  --yolo-model PATH       YOLO .pt 权重路径\n"
        << "  --device auto|cpu|cuda:0\n"
        << "  --bbox x,y,w,h          手动初始框\n"
        << "  --start-sec N           起始秒\n"
        << "  --proc-width N          处理宽度, 0=原始\n"
        << "  --min-init-size N       初始框最小边长\n"
        << "  --yolo-imgsz N          YOLO 输入尺寸\n"
        << "  --yolo-interval N       YOLO 纠正间隔 (0=禁用)\n"
        << "  --conf F                置信度阈值\n"
        << "  --iou F                 NMS IoU 阈值\n"
        << "  --iou-threshold F       YOLO纠正IoU门限\n"
        << "  --max-lost-frames N     连续丢失帧上限\n"
        << "  --no-half               禁用半精度\n"
        << "  --no-show               不显示窗口\n"
        << "  --console-interval N    控制台打印间隔\n"
        << "  --save-video PATH       保存视频路径\n"
        << "  --save-fps F            输出 FPS\n"
        << "  --save-codec FOURCC     视频编码\n"
        << "  --max-run-sec F         最大处理时长\n"
        << "  --use-gray BOOL         融合灰度特征\n"
        << "  --use-cn BOOL           融合Color Names特征\n"
        << "  --n-scales N            尺度数\n"
        << "  --scale-step F          尺度步长\n"
        << "  --scale-interval N      尺度更新间隔\n"
        << "  --scale-max-area N      尺度最大面积\n"
        << "  --max-scale-step F      单帧最大尺度变化\n"
        << "  --scale-damping F       尺度阻尼\n"
        << "  --min-peak-update F     更新峰值下限\n"
        << "  --lambdar F             正则化系数\n"
        << "  --padding F             搜索区域倍数\n"
        << "  --sigma F               高斯核宽度\n"
        << "  --interp-factor F       模型学习率\n"
        << "  --template-size N       模板大小\n"
        << "  --scale-lr F            尺度学习率\n"
        << std::endl;
}

static Args parseArgs(int argc, char** argv)
{
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 < argc) return argv[++i];
            return "";
        };
        if      (arg == "--video" || arg == "-v")  a.video = next();
        else if (arg == "--yolo-dir")              a.yolo_dir = next();
        else if (arg == "--yolo-model")            a.yolo_model = next();
        else if (arg == "--device")                a.device = next();
        else if (arg == "--bbox")                  a.bbox_str = next();
        else if (arg == "--start-sec")             a.start_sec = std::stod(next());
        else if (arg == "--proc-width")            a.proc_width = std::stoi(next());
        else if (arg == "--min-init-size")         a.min_init_size = std::stoi(next());
        else if (arg == "--yolo-imgsz")            a.yolo_imgsz = std::stoi(next());
        else if (arg == "--yolo-interval")         a.yolo_interval = std::stoi(next());
        else if (arg == "--conf")                  a.conf = std::stof(next());
        else if (arg == "--iou")                   a.iou_thresh = std::stof(next());
        else if (arg == "--iou-threshold")         a.iou_threshold = std::stod(next());
        else if (arg == "--max-lost-frames")       a.max_lost_frames = std::stoi(next());
        else if (arg == "--no-half")               a.no_half = true;
        else if (arg == "--no-show")               a.no_show = true;
        else if (arg == "--console-interval")      a.console_interval = std::stoi(next());
        else if (arg == "--save-video")            a.save_video = next();
        else if (arg == "--save-fps")              a.save_fps = std::stod(next());
        else if (arg == "--save-codec")            a.save_codec = next();
        else if (arg == "--max-run-sec")           a.max_run_sec = std::stod(next());
        else if (arg == "--use-gray")              { std::string v = next(); a.use_gray = (v == "true" || v == "1"); }
        else if (arg == "--use-cn")                { std::string v = next(); a.use_cn = (v == "true" || v == "1"); }
        else if (arg == "--n-scales")              a.n_scales = std::stoi(next());
        else if (arg == "--scale-step")            a.scale_step = std::stod(next());
        else if (arg == "--scale-interval")        a.scale_interval = std::stoi(next());
        else if (arg == "--scale-max-area")        a.scale_max_area = std::stoi(next());
        else if (arg == "--max-scale-step")        a.max_scale_step = std::stod(next());
        else if (arg == "--scale-damping")         a.scale_damping = std::stod(next());
        else if (arg == "--min-peak-update")       a.min_peak_update = std::stod(next());
        else if (arg == "--lambdar")               a.lambdar = std::stod(next());
        else if (arg == "--padding")               a.padding = std::stod(next());
        else if (arg == "--sigma")                 a.sigma = std::stod(next());
        else if (arg == "--interp-factor")         a.interp_factor = std::stod(next());
        else if (arg == "--template-size")         a.template_size = std::stoi(next());
        else if (arg == "--scale-lr")              a.scale_lr = std::stod(next());
        else if (arg == "--help" || arg == "-h")   { printUsage(); std::exit(0); }
        else { std::cerr << "未知参数: " << arg << "\n"; printUsage(); std::exit(1); }
    }
    return a;
}

static BBox parseBBox(const std::string& s)
{
    BBox b{};
    std::sscanf(s.c_str(), "%lf,%lf,%lf,%lf", &b.x, &b.y, &b.w, &b.h);
    return b;
}

// ==================== 主逻辑 ====================

static void runBench(const Args& args)
{
    // --- 设备选择 ---
    std::string device_str;
    if (args.device == "auto") {
        PyObject* pTorch = PyImport_ImportModule("torch");
        PyObject* pCuda = PyObject_GetAttrString(pTorch, "cuda");
        PyObject* pAvail = PyObject_CallMethod(pCuda, "is_available", nullptr);
        bool has_cuda = (pAvail == Py_True);
        Py_DECREF(pAvail); Py_DECREF(pCuda); Py_DECREF(pTorch);
        device_str = has_cuda ? "cuda:0" : "cpu";
    } else {
        device_str = args.device;
    }

    // --- 加载 YOLO ---
    std::string yolo_dir = args.yolo_dir;
    {
        PyObject* pOs = PyImport_ImportModule("os.path");
        PyObject* pIsDir = PyObject_CallMethod(pOs, "isdir", "s", yolo_dir.c_str());
        if (pIsDir != Py_True) {
            std::string alt = "/home/ubuntu/catkin_ws/src/yolov5_ros/src/yolov5";
            PyObject* pAlt = PyObject_CallMethod(pOs, "isdir", "s", alt.c_str());
            if (pAlt == Py_True) yolo_dir = alt;
            Py_XDECREF(pAlt);
        }
        Py_XDECREF(pIsDir); Py_DECREF(pOs);
    }

    std::printf("正在加载 YOLOv5 模型: %s ...\n", args.yolo_model.c_str());
    PyYOLO yolo;
    if (!yolo.load(yolo_dir, args.yolo_model, args.conf, args.iou_thresh, !args.no_half, device_str)) {
        std::cerr << "YOLO 模型加载失败!" << std::endl;
        return;
    }
    std::printf("YOLO 运行设备: %s\n", device_str.c_str());

    // --- 打开视频 ---
    cv::VideoCapture cap(args.video);
    if (!cap.isOpened()) { std::cerr << "无法打开视频: " << args.video << std::endl; return; }
    if (args.start_sec > 0) cap.set(cv::CAP_PROP_POS_MSEC, args.start_sec * 1000.0);
    double start_pos_msec = cap.get(cv::CAP_PROP_POS_MSEC);
    double max_run_msec = std::max(0.0, args.max_run_sec) * 1000.0;

    cv::Mat frame;
    if (!cap.read(frame)) { std::cerr << "无法读取首帧" << std::endl; cap.release(); return; }

    double proc_scale = 1.0;
    if (args.proc_width > 0 && frame.cols > args.proc_width)
        proc_scale = static_cast<double>(args.proc_width) / frame.cols;

    auto toProc = [&](const cv::Mat& img) -> cv::Mat {
        if (proc_scale == 1.0) return img;
        cv::Mat out;
        cv::resize(img, out, cv::Size(), proc_scale, proc_scale, cv::INTER_LINEAR);
        return out;
    };

    cv::Mat frame_proc = toProc(frame);
    int min_box_size = std::max(2, args.min_init_size);

    // --- 初始 bbox ---
    BBox init_bbox{};
    if (!args.bbox_str.empty()) {
        init_bbox = parseBBox(args.bbox_str);
        init_bbox.x *= proc_scale; init_bbox.y *= proc_scale;
        init_bbox.w *= proc_scale; init_bbox.h *= proc_scale;
    } else {
        std::printf("正在使用 YOLO 自动检测初始目标...\n");
        bool found = false;
        int init_count = 0;
        while (true) {
            init_count++;
            auto dets = yolo.detect(frame_proc, args.yolo_imgsz);
            if (!dets.empty()) {
                std::sort(dets.begin(), dets.end(),
                          [](const Detection& a, const Detection& b) { return a.conf > b.conf; });
                auto& best = dets[0];
                double w0 = best.x2 - best.x1, h0 = best.y2 - best.y1;
                if (w0 >= min_box_size && h0 >= min_box_size) {
                    init_bbox = {static_cast<double>(best.x1), static_cast<double>(best.y1), w0, h0};
                    std::printf("第 %d 帧检测到目标: (%.0f, %.0f, %.0f, %.0f) conf=%.2f\n",
                                init_count, init_bbox.x, init_bbox.y, init_bbox.w, init_bbox.h, best.conf);
                    found = true;
                    break;
                }
            }
            if (!cap.read(frame)) { std::cerr << "视频结束，未检测到目标。" << std::endl; cap.release(); return; }
            frame_proc = toProc(frame);
            if (init_count % 30 == 0) std::printf("第 %d 帧仍未检测到目标...\n", init_count);
        }
        if (!found) return;
    }

    if (init_bbox.w < min_box_size || init_bbox.h < min_box_size) {
        std::printf("初始框过小 (%.1f x %.1f)\n", init_bbox.w, init_bbox.h);
        cap.release(); return;
    }

    // --- 构造 DSSTParams ---
    dsst::DSSTParams dp;
    dp.lambdar                = args.lambdar;
    dp.padding                = args.padding;
    dp.output_sigma_factor    = 0.125;
    dp.interp_factor          = args.interp_factor;
    dp.sigma                  = args.sigma;
    dp.cell_size              = 2;
    dp.template_size          = args.template_size;
    dp.min_peak_for_model_update = args.min_peak_update;
    dp.use_gray               = args.use_gray;
    dp.use_cn                 = args.use_cn;
    dp.multi_scale            = true;
    dp.n_scales               = args.n_scales;
    dp.scale_step             = args.scale_step;
    dp.scale_update_interval  = args.scale_interval;
    dp.scale_max_area         = args.scale_max_area;
    dp.max_scale_step_per_frame = args.max_scale_step;
    dp.scale_damping          = args.scale_damping;
    dp.scale_lr               = args.scale_lr;
    dp.scale_lambda           = 0.01;
    dp.scale_sigma_factor     = 0.25;
    dp.scale_padding          = 1.0;

    // --- 初始化跟踪器 ---
    cv::Rect2d init_rect(init_bbox.x, init_bbox.y, init_bbox.w, init_bbox.h);
    dsst::DSSTTracker tracker(dp);
    if (!tracker.init(frame_proc, init_rect)) {
        std::cerr << "DSSTTracker 初始化失败!" << std::endl;
        cap.release(); return;
    }

    std::printf("初始化完成 | yolo_interval=%d proc_scale=%.3f\n", args.yolo_interval, proc_scale);
    std::printf("特征配置 | HOG=1 Gray=%d CN=%d\n", args.use_gray ? 1 : 0, args.use_cn ? 1 : 0);

    // --- 视频输出 ---
    std::string out_path;
    if (!args.save_video.empty()) {
        out_path = args.save_video;
    } else {
        std::string out_dir;
        auto vslash = args.video.find_last_of("/\\");
        out_dir = (vslash != std::string::npos) ? args.video.substr(0, vslash) : ".";
        std::string src_name = args.video;
        auto slash = src_name.find_last_of("/\\");
        if (slash != std::string::npos) src_name = src_name.substr(slash + 1);
        auto dot = src_name.rfind('.');
        if (dot != std::string::npos) src_name = src_name.substr(0, dot);
        out_path = out_dir + "/" + src_name + "_bench_" + timestamp() + ".mp4";
    }
    {
        auto sep = out_path.find_last_of("/\\");
        std::string od = (sep != std::string::npos) ? out_path.substr(0, sep) : "";
        if (!od.empty()) { std::error_code ec; std::filesystem::create_directories(od, ec); }
    }

    double cap_fps = cap.get(cv::CAP_PROP_FPS);
    double save_fps = (args.save_fps > 0) ? args.save_fps : ((cap_fps > 1.0) ? cap_fps : 25.0);
    int fourcc = cv::VideoWriter::fourcc(args.save_codec[0], args.save_codec[1],
                                          args.save_codec[2], args.save_codec[3]);
    cv::VideoWriter writer(out_path, fourcc, save_fps, cv::Size(frame_proc.cols, frame_proc.rows));
    if (writer.isOpened())
        std::printf("保存视频到: %s | fps=%.2f\n", out_path.c_str(), save_fps);

    bool show = !args.no_show;
    if (show) {
        try { cv::namedWindow("DSST Bench", cv::WINDOW_NORMAL); }
        catch (const cv::Exception&) { show = false; }
    }

    // --- 主循环 ---
    int frame_id = 0;
    double total_elapsed = 0.0, total_fps_sum = 0.0;
    int yolo_count = 0; double yolo_time_sum = 0.0;
    int dsst_count = 0; double dsst_time_sum = 0.0;
    BBox last_bbox = init_bbox;
    int lost_count = 0, reinit_count = 0;
    int missed_calibrations = 0;
    const int MAX_MISSED_CALIBRATIONS = 5;
    int low_conf_streak = 0, center_lock_streak = 0;

    while (true) {
        if (!cap.read(frame)) break;
        if (max_run_msec > 0) {
            double cur = cap.get(cv::CAP_PROP_POS_MSEC);
            if (cur > 0 && (cur - start_pos_msec) >= max_run_msec) {
                std::printf("\n已到达时长上限 %.1f 秒\n", args.max_run_sec);
                break;
            }
        }
        frame_proc = toProc(frame);
        frame_id++;

        double t0 = nowSec();
        bool yolo_corrected = false, reinitialized = false, ran_yolo = false, track_ok = true;
        std::vector<Detection> dets;
        int adaptive_min_box = std::max(
            4, std::min(min_box_size, static_cast<int>(std::floor(std::min(last_bbox.w, last_bbox.h) * 0.8))));

        // YOLO 周期校准
        if (args.yolo_interval > 0 && (frame_id % args.yolo_interval == 0)) {
            dets = yolo.detect(frame_proc, args.yolo_imgsz);
            ran_yolo = true;
            yolo_corrected = applyYoloCorrectionDSST(tracker, dp, frame_proc, dets,
                                                      last_bbox, adaptive_min_box, args.iou_threshold);
            if (yolo_corrected) { missed_calibrations = 0; low_conf_streak = 0; center_lock_streak = 0; }
            else { missed_calibrations++; }
        }

        if (yolo_corrected) {
            lost_count = 0;
        } else {
            cv::Rect2d out_rect(last_bbox.x, last_bbox.y, last_bbox.w, last_bbox.h);
            track_ok = tracker.update(frame_proc, out_rect);
            auto info = tracker.lastInfo();

            if (track_ok) {
                BBox out_bbox = {out_rect.x, out_rect.y, out_rect.width, out_rect.height};
                const double min_side = std::min(out_bbox.w, out_bbox.h);
                const bool small_target = min_side <= std::max(20.0, min_box_size * 2.0);
                const double psr_gate = small_target ? 6.8 : 5.6;
                const double peak_gate = small_target ? 0.26 : 0.20;
                const bool low_conf = (info.psr < psr_gate) || (info.peak_value < peak_gate);
                low_conf_streak = low_conf ? (low_conf_streak + 1) : 0;

                const BBox frame_box = {0.0, 0.0, (double)frame_proc.cols, (double)frame_proc.rows};
                const BBox center_box = {frame_box.w * 0.5 - out_bbox.w * 0.5,
                                         frame_box.h * 0.5 - out_bbox.h * 0.5,
                                         out_bbox.w, out_bbox.h};
                const double center_dist = bboxCenterDist(out_bbox, center_box);
                const double motion = bboxCenterDist(last_bbox, out_bbox);
                const bool tiny_motion = motion <= std::max(0.5, min_side * 0.10);
                const bool near_center = center_dist <= std::max(8.0, 0.015 * std::sqrt(frame_box.w * frame_box.w + frame_box.h * frame_box.h));

                if (small_target && low_conf && tiny_motion && near_center) center_lock_streak++;
                else center_lock_streak = 0;

                if (low_conf_streak >= 3 || center_lock_streak >= 2) track_ok = false;
            }

            if (track_ok && missed_calibrations >= MAX_MISSED_CALIBRATIONS) {
                track_ok = false; missed_calibrations = 0;
            }

            if (track_ok) {
                lost_count = 0; center_lock_streak = 0;
                last_bbox = {out_rect.x, out_rect.y, out_rect.width, out_rect.height};
            } else {
                lost_count++;
                if (!ran_yolo) { dets = yolo.detect(frame_proc, args.yolo_imgsz); ran_yolo = true; }

                const Detection* rec = pickRecoveryCandidate(
                    dets, last_bbox, adaptive_min_box, lost_count, args.max_lost_frames, args.conf);
                if (!rec) rec = pickHighestConfMinSize(dets, adaptive_min_box);

                if (rec) {
                    double rw = rec->x2 - rec->x1, rh = rec->y2 - rec->y1;
                    if (rw >= adaptive_min_box && rh >= adaptive_min_box) {
                        cv::Rect2d reinit_rect(rec->x1, rec->y1, rw, rh);
                        tracker = dsst::DSSTTracker(dp);
                        if (tracker.init(frame_proc, reinit_rect)) {
                            last_bbox = {reinit_rect.x, reinit_rect.y, reinit_rect.width, reinit_rect.height};
                            lost_count = 0; missed_calibrations = 0;
                            low_conf_streak = 0; center_lock_streak = 0;
                            reinit_count++; yolo_corrected = true; reinitialized = true;
                        }
                    }
                }
                if (!reinitialized)
                    last_bbox = {out_rect.x, out_rect.y, out_rect.width, out_rect.height};
            }
        }

        double elapsed = nowSec() - t0;
        total_elapsed += elapsed;
        double fps = (elapsed > 0) ? (1.0 / elapsed) : 0.0;
        total_fps_sum += fps;
        if (yolo_corrected) { yolo_count++; yolo_time_sum += elapsed; }
        else { dsst_count++; dsst_time_sum += elapsed; }

        if (frame_id % std::max(1, args.console_interval) == 0) {
            auto& info = tracker.lastInfo();
            int bx = (int)(last_bbox.x / proc_scale), by = (int)(last_bbox.y / proc_scale);
            int bw = (int)(last_bbox.w / proc_scale), bh = (int)(last_bbox.h / proc_scale);
            const char* tag = reinitialized ? " [R]" : (yolo_corrected ? " [Y]" : "");
            std::printf("\rFrame %5d | FPS %6.2f | PSR %6.2f | Peak %7.4f | Scale x%6.3f | Lost %2d | Miss %d | Reinit %3d | BBox [%4d,%4d,%4d,%4d]%s",
                        frame_id, fps, info.psr, info.peak_value, info.scale_factor,
                        lost_count, missed_calibrations, reinit_count, bx, by, bw, bh, tag);
            std::fflush(stdout);
        }

        if (show || writer.isOpened()) {
            cv::Scalar color = yolo_corrected ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
            if (lost_count > 0) color = cv::Scalar(0, 0, 255);
            cv::Mat vis = frame_proc.clone();
            cv::rectangle(vis, cv::Rect((int)last_bbox.x, (int)last_bbox.y, (int)last_bbox.w, (int)last_bbox.h), color, 2);
            char label[80];
            snprintf(label, sizeof(label), "DSST FPS:%.1f L:%d M:%d R:%d", fps, lost_count, missed_calibrations, reinit_count);
            cv::putText(vis, label, cv::Point(8, 28), cv::FONT_HERSHEY_SIMPLEX, 0.65, color, 2);
            if (writer.isOpened()) writer.write(vis);
            if (show) { cv::imshow("DSST Bench", vis); if ((cv::waitKey(1) & 0xFF) == 27) break; }
        }
    }

    cap.release();
    if (writer.isOpened()) writer.release();
    if (show) cv::destroyAllWindows();

    // --- 性能报告 ---
    std::printf("\n");
    if (frame_id > 0) {
        double avg_fps = (total_elapsed > 0) ? (frame_id / total_elapsed) : 0.0;
        double avg_ms  = total_elapsed * 1000.0 / frame_id;
        double ms_dsst = (dsst_count > 0) ? (dsst_time_sum / dsst_count * 1000.0) : 0.0;
        double ms_yolo = (yolo_count > 0) ? (yolo_time_sum / yolo_count * 1000.0) : 0.0;
        double fps_dsst = (dsst_time_sum > 0) ? (dsst_count / dsst_time_sum) : 0.0;
        double fps_yolo = (yolo_time_sum > 0) ? (yolo_count / yolo_time_sum) : 0.0;

        std::printf("============================================================\n");
        std::printf("[DSST + YOLO Bench 结果]\n");
        std::printf("  总帧数             : %d\n", frame_id);
        std::printf("  YOLO 纠正帧数      : %d  (间隔 %d 帧)\n", yolo_count, args.yolo_interval);
        std::printf("  重初始化次数       : %d\n", reinit_count);
        std::printf("  平均 FPS           : %.2f  (%.3f ms/帧)\n", avg_fps, avg_ms);
        std::printf("  纯 DSST 帧         : %.2f FPS  (%.3f ms, %d 帧)\n", fps_dsst, ms_dsst, dsst_count);
        std::printf("  YOLO 纠正帧        : %.2f FPS  (%.3f ms, %d 帧)\n", fps_yolo, ms_yolo, yolo_count);
        std::printf("  特征配置           : HOG=1 Gray=%d CN=%d\n", args.use_gray ? 1 : 0, args.use_cn ? 1 : 0);
        std::printf("============================================================\n");
    }
}

int main(int argc, char** argv)
{
    std::setlocale(LC_ALL, "");
    Args args = parseArgs(argc, argv);
    Py_Initialize();
    PyRun_SimpleString("import warnings; warnings.filterwarnings('ignore', category=FutureWarning)");
    runBench(args);
    Py_Finalize();
    return 0;
}

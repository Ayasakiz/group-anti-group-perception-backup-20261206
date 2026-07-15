/**
 * @file tracker_factory.cpp
 * @brief 跟踪算法工厂实现
 */

 #include "kcf_csrt_track_dual/tracker_factory.hpp"
 #include "kcf_csrt_track_dual/tracker_kcf.hpp"
 #include "kcf_csrt_track_dual/tracker_csrt.hpp"
 #include "kcf_csrt_track_dual/tracker_csrt_faster.hpp"
 #include "kcf_csrt_track_dual/tracker_dsst.hpp"
 #include "kcf_csrt_track_dual/tracker_hybrid.hpp"
 #include <algorithm>
 #include <cctype>
 
 namespace kcf_csrt_track_dual {
 
 std::unique_ptr<TrackerBase> TrackerFactory::create(const std::string& type_name, ros::NodeHandle& nh) {
     std::string lower = type_name;
     std::transform(lower.begin(), lower.end(), lower.begin(),
                    [](unsigned char c) { return std::tolower(c); });
 
     if (lower == "kcf") {
         cv::TrackerKCF::Params params;
         // KCF parameters
         nh.param<float>("kcf/detect_thresh", params.detect_thresh, 0.5f);
         nh.param<float>("kcf/sigma", params.sigma, 0.2f);
         nh.param<float>("kcf/lambda", params.lambda, 0.0001f);
         nh.param<float>("kcf/interp_factor", params.interp_factor, 0.075f);
         nh.param<float>("kcf/output_sigma_factor", params.output_sigma_factor, 1.0f / 16.0f);
         nh.param<bool>("kcf/resize", params.resize, true);
         nh.param<int>("kcf/max_patch_size", params.max_patch_size, 80 * 80);
         return std::make_unique<TrackerKCF>(params);
     }
   if (lower == "csrt") {
         cv::TrackerCSRT::Params params;
         // CSRT parameters
         nh.param<float>("csrt/padding", params.padding, 3.0f);
         nh.param<float>("csrt/template_size", params.template_size, 200.0f);
         nh.param<float>("csrt/gsl_sigma", params.gsl_sigma, 1.0f);
         nh.param<float>("csrt/hog_orientations", params.hog_orientations, 9.0f);
         nh.param<int>("csrt/num_hog_channels_used", params.num_hog_channels_used, 18);
         nh.param<float>("csrt/hog_clip", params.hog_clip, 0.2f);
         nh.param<bool>("csrt/use_hog", params.use_hog, true);
         nh.param<bool>("csrt/use_color_names", params.use_color_names, true);
         nh.param<bool>("csrt/use_gray", params.use_gray, true);
         nh.param<bool>("csrt/use_rgb", params.use_rgb, false);
         nh.param<std::string>("csrt/window_function", params.window_function, "hann");
         nh.param<float>("csrt/kaiser_alpha", params.kaiser_alpha, 3.75f);
         nh.param<float>("csrt/cheb_attenuation", params.cheb_attenuation, 45.0f);
         nh.param<float>("csrt/filter_lr", params.filter_lr, 0.02f);
         nh.param<float>("csrt/weights_lr", params.weights_lr, 0.02f);
         nh.param<int>("csrt/admm_iterations", params.admm_iterations, 4);
         nh.param<int>("csrt/number_of_scales", params.number_of_scales, 5);
         nh.param<float>("csrt/scale_sigma_factor", params.scale_sigma_factor, 0.25f);
         nh.param<float>("csrt/scale_model_max_area", params.scale_model_max_area, 512.0f);
         nh.param<float>("csrt/scale_lr", params.scale_lr, 0.025f);
         nh.param<float>("csrt/scale_step", params.scale_step, 1.020f);
        return std::make_unique<TrackerCSRT>(params);
    }
    if (lower == "csrt_faster" || lower == "csrtfaster") {
        cv::TrackerCSRT::Params params;
        nh.param<float>("csrt_faster/padding", params.padding, 3.0f);
        nh.param<float>("csrt_faster/template_size", params.template_size, 200.0f);
        nh.param<float>("csrt_faster/gsl_sigma", params.gsl_sigma, 1.0f);
        nh.param<float>("csrt_faster/hog_orientations", params.hog_orientations, 9.0f);
        nh.param<int>("csrt_faster/num_hog_channels_used", params.num_hog_channels_used, 9);
        nh.param<float>("csrt_faster/hog_clip", params.hog_clip, 0.2f);
        nh.param<bool>("csrt_faster/use_hog", params.use_hog, true);
        nh.param<bool>("csrt_faster/use_color_names", params.use_color_names, true);
        nh.param<bool>("csrt_faster/use_gray", params.use_gray, true);
        nh.param<bool>("csrt_faster/use_rgb", params.use_rgb, false);
        nh.param<bool>("csrt_faster/use_segmentation", params.use_segmentation, false);
        nh.param<bool>("csrt_faster/use_channel_weights", params.use_channel_weights, true);
        nh.param<std::string>("csrt_faster/window_function", params.window_function, "hann");
        nh.param<float>("csrt_faster/kaiser_alpha", params.kaiser_alpha, 3.75f);
        nh.param<float>("csrt_faster/cheb_attenuation", params.cheb_attenuation, 45.0f);
        nh.param<float>("csrt_faster/filter_lr", params.filter_lr, 0.02f);
        nh.param<float>("csrt_faster/weights_lr", params.weights_lr, 0.02f);
        nh.param<int>("csrt_faster/admm_iterations", params.admm_iterations, 4);
        nh.param<int>("csrt_faster/number_of_scales", params.number_of_scales, 17);
        nh.param<float>("csrt_faster/scale_sigma_factor", params.scale_sigma_factor, 0.25f);
        nh.param<float>("csrt_faster/scale_model_max_area", params.scale_model_max_area, 512.0f);
        nh.param<float>("csrt_faster/scale_lr", params.scale_lr, 0.025f);
        nh.param<float>("csrt_faster/scale_step", params.scale_step, 1.02f);
        return std::make_unique<TrackerCSRTFaster>(params);
    }
     if (lower == "dsst") {
         TrackerDSST::Params params;
         nh.param<float>("dsst/lambdar",                  params.lambdar,                  0.0001f);
         nh.param<float>("dsst/padding",                  params.padding,                  2.5f);
         nh.param<float>("dsst/output_sigma_factor",      params.output_sigma_factor,      0.125f);
         nh.param<float>("dsst/interp_factor",            params.interp_factor,            0.012f);
         nh.param<float>("dsst/sigma",                    params.sigma,                    0.6f);
         nh.param<int>  ("dsst/cell_size",                params.cell_size,                4);
         nh.param<float>("dsst/min_peak_for_model_update",params.min_peak_for_model_update,0.02f);
         nh.param<bool> ("dsst/use_gray",                 params.use_gray,                 true);
         nh.param<bool> ("dsst/use_cn",                   params.use_cn,                   true);
         nh.param<bool> ("dsst/multi_scale",              params.multi_scale,              true);
         nh.param<int>  ("dsst/n_scales",                 params.n_scales,                 41);
         nh.param<float>("dsst/scale_step",               params.scale_step,               1.03f);
         nh.param<int>  ("dsst/scale_update_interval",    params.scale_update_interval,    1);
         nh.param<int>  ("dsst/scale_max_area",           params.scale_max_area,           512);
         nh.param<bool> ("dsst/use_gray_for_scale",       params.use_gray_for_scale,       false);
         nh.param<float>("dsst/max_scale_step_per_frame", params.max_scale_step_per_frame, 1.03f);
         nh.param<float>("dsst/scale_damping",            params.scale_damping,            0.6f);
         nh.param<float>("dsst/scale_lr",                 params.scale_lr,                 0.04f);
         nh.param<float>("dsst/scale_lambda",             params.scale_lambda,             0.01f);
         nh.param<float>("dsst/scale_sigma_factor",       params.scale_sigma_factor,       0.25f);
         nh.param<int>  ("dsst/template_size",            params.template_size,            96);
         nh.param<float>("dsst/scale_padding",            params.scale_padding,            1.0f);
         nh.param<float>("dsst/small_target_area_thresh",         params.small_target_area_thresh,         0.0f);
         nh.param<int>  ("dsst/small_target_cell_size",           params.small_target_cell_size,           1);
         nh.param<int>  ("dsst/small_target_template_size",       params.small_target_template_size,       200);
         nh.param<float>("dsst/small_target_padding",             params.small_target_padding,             3.0f);
         nh.param<float>("dsst/small_target_output_sigma_factor", params.small_target_output_sigma_factor, 0.2f);
         nh.param<float>("dsst/small_target_min_peak",            params.small_target_min_peak,            0.005f);
         return std::make_unique<TrackerDSST>(params);
     }
     if (lower == "hybrid") {
         TrackerHybrid::Params hp;
         nh.param<double>("hybrid/area_thresh_to_dsst", hp.area_thresh_to_dsst, 360.0);
         nh.param<double>("hybrid/area_thresh_to_csrt", hp.area_thresh_to_csrt, 300.0);
         nh.param<int>   ("hybrid/switch_confirm_frames", hp.switch_confirm_frames, 5);
         nh.param<int>   ("hybrid/switch_cooldown_frames", hp.switch_cooldown_frames, 20);

         // CSRT_FASTER 子跟踪器参数（复用 csrt_faster/* 命名空间）
         nh.param<float>("csrt_faster/padding", hp.csrt_params.padding, 3.0f);
         nh.param<float>("csrt_faster/template_size", hp.csrt_params.template_size, 200.0f);
         nh.param<float>("csrt_faster/gsl_sigma", hp.csrt_params.gsl_sigma, 1.0f);
         nh.param<float>("csrt_faster/hog_orientations", hp.csrt_params.hog_orientations, 9.0f);
         nh.param<int>("csrt_faster/num_hog_channels_used", hp.csrt_params.num_hog_channels_used, 9);
         nh.param<float>("csrt_faster/hog_clip", hp.csrt_params.hog_clip, 0.2f);
         nh.param<bool>("csrt_faster/use_hog", hp.csrt_params.use_hog, true);
         nh.param<bool>("csrt_faster/use_color_names", hp.csrt_params.use_color_names, true);
         nh.param<bool>("csrt_faster/use_gray", hp.csrt_params.use_gray, true);
         nh.param<bool>("csrt_faster/use_rgb", hp.csrt_params.use_rgb, false);
         nh.param<bool>("csrt_faster/use_segmentation", hp.csrt_params.use_segmentation, false);
         nh.param<bool>("csrt_faster/use_channel_weights", hp.csrt_params.use_channel_weights, true);
         nh.param<std::string>("csrt_faster/window_function", hp.csrt_params.window_function, "hann");
         nh.param<float>("csrt_faster/kaiser_alpha", hp.csrt_params.kaiser_alpha, 3.75f);
         nh.param<float>("csrt_faster/cheb_attenuation", hp.csrt_params.cheb_attenuation, 45.0f);
         nh.param<float>("csrt_faster/filter_lr", hp.csrt_params.filter_lr, 0.02f);
         nh.param<float>("csrt_faster/weights_lr", hp.csrt_params.weights_lr, 0.02f);
         nh.param<int>("csrt_faster/admm_iterations", hp.csrt_params.admm_iterations, 4);
         nh.param<int>("csrt_faster/number_of_scales", hp.csrt_params.number_of_scales, 17);
         nh.param<float>("csrt_faster/scale_sigma_factor", hp.csrt_params.scale_sigma_factor, 0.25f);
         nh.param<float>("csrt_faster/scale_model_max_area", hp.csrt_params.scale_model_max_area, 512.0f);
         nh.param<float>("csrt_faster/scale_lr", hp.csrt_params.scale_lr, 0.025f);
         nh.param<float>("csrt_faster/scale_step", hp.csrt_params.scale_step, 1.02f);

         // DSST 子跟踪器参数（复用 dsst/* 命名空间）
         nh.param<float>("dsst/lambdar",                  hp.dsst_params.lambdar,                  0.0001f);
         nh.param<float>("dsst/padding",                  hp.dsst_params.padding,                  2.5f);
         nh.param<float>("dsst/output_sigma_factor",      hp.dsst_params.output_sigma_factor,      0.125f);
         nh.param<float>("dsst/interp_factor",            hp.dsst_params.interp_factor,            0.012f);
         nh.param<float>("dsst/sigma",                    hp.dsst_params.sigma,                    0.6f);
         nh.param<int>  ("dsst/cell_size",                hp.dsst_params.cell_size,                4);
         nh.param<float>("dsst/min_peak_for_model_update",hp.dsst_params.min_peak_for_model_update,0.02f);
         nh.param<bool> ("dsst/use_gray",                 hp.dsst_params.use_gray,                 true);
         nh.param<bool> ("dsst/use_cn",                   hp.dsst_params.use_cn,                   true);
         nh.param<bool> ("dsst/multi_scale",              hp.dsst_params.multi_scale,              true);
         nh.param<int>  ("dsst/n_scales",                 hp.dsst_params.n_scales,                 41);
         nh.param<float>("dsst/scale_step",               hp.dsst_params.scale_step,               1.03f);
         nh.param<int>  ("dsst/scale_update_interval",    hp.dsst_params.scale_update_interval,    1);
         nh.param<int>  ("dsst/scale_max_area",           hp.dsst_params.scale_max_area,           512);
         nh.param<bool> ("dsst/use_gray_for_scale",       hp.dsst_params.use_gray_for_scale,       false);
         nh.param<float>("dsst/max_scale_step_per_frame", hp.dsst_params.max_scale_step_per_frame, 1.03f);
         nh.param<float>("dsst/scale_damping",            hp.dsst_params.scale_damping,            0.6f);
         nh.param<float>("dsst/scale_lr",                 hp.dsst_params.scale_lr,                 0.04f);
         nh.param<float>("dsst/scale_lambda",             hp.dsst_params.scale_lambda,             0.01f);
         nh.param<float>("dsst/scale_sigma_factor",       hp.dsst_params.scale_sigma_factor,       0.25f);
         nh.param<int>  ("dsst/template_size",            hp.dsst_params.template_size,            96);
         nh.param<float>("dsst/scale_padding",            hp.dsst_params.scale_padding,            1.0f);
         nh.param<float>("dsst/small_target_area_thresh",         hp.dsst_params.small_target_area_thresh,         0.0f);
         nh.param<int>  ("dsst/small_target_cell_size",           hp.dsst_params.small_target_cell_size,           1);
         nh.param<int>  ("dsst/small_target_template_size",       hp.dsst_params.small_target_template_size,       200);
         nh.param<float>("dsst/small_target_padding",             hp.dsst_params.small_target_padding,             3.0f);
         nh.param<float>("dsst/small_target_output_sigma_factor", hp.dsst_params.small_target_output_sigma_factor, 0.2f);
         nh.param<float>("dsst/small_target_min_peak",            hp.dsst_params.small_target_min_peak,            0.005f);

         return std::make_unique<TrackerHybrid>(hp);
     }
     return nullptr;
 }
 
 }  // namespace kcf_csrt_track_dual
 
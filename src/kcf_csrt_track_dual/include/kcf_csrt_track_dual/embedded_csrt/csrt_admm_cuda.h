/**
 * @file csrt_admm_cuda.h
 * @brief C 接口：嵌入式 CSRT 与 OpenCV contrib 同源的 batch ADMM（csrt_admm_cuda.cu）。
 *
 * 仅在编译定义 KCF_CSRT_EMBEDDED_CUDA_ADMM 且链接 kcf_csrt_admm_cuda 时由 tracker_csrt_engine 调用。
 */
#ifndef KCF_CSRT_TRACK_DUAL_EMBEDDED_CSRT_ADMM_CUDA_H
#define KCF_CSRT_TRACK_DUAL_EMBEDDED_CSRT_ADMM_CUDA_H

#ifdef __cplusplus
extern "C" {
#endif

/** 释放全局 GPU 缓冲与 cuFFT plan（可选；多实例共享全局状态，与 OpenCV 行为一致） */
void csrt_admm_cuda_cleanup(void);

/**
 * 多通道 CSR 滤波器频域 ADMM（与 opencv_contrib trackerCSRT.cpp 中 HAVE_CUDA 分支一致）。
 *
 * @param feature_data  每通道 CV_32FC2 频谱，连续 float2，长度 rows*cols
 * @param y_data        CV_32FC2 标签频谱
 * @param p_data        CV_32F 空间掩膜 P
 * @param result_data   输出每通道 CV_32FC2，调用方已 create 且连续
 */
void csrt_admm_cuda_batch(
    const float* const* feature_data,
    const float* y_data,
    const float* p_data,
    int rows, int cols, int num_channels,
    int admm_iterations,
    float** result_data);

#ifdef __cplusplus
}
#endif

#endif

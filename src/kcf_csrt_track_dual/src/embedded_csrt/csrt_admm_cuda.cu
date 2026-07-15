// Batch ADMM solver for CSRT using CUDA
// All channels processed on GPU simultaneously via batch cuFFT

#include <cufft.h>
#include <cuda_runtime.h>
#include <cstdio>
#include <cstring>
#include <vector>

// Complex float2 operations done element-wise across all channels

__global__ void divide_complex_kernel(const float2* A, const float2* B, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    float a = A[idx].x, b = A[idx].y;
    float c = B[idx].x, d = B[idx].y;
    float div = c*c + d*d;
    C[idx].x = (a*c + b*d) / div;
    C[idx].y = (b*c - a*d) / div;
}

// C = A + scalar (added to real part only) — for Sxx + lambda
__global__ void add_scalar_kernel(const float2* A, float scalar, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    C[idx].x = A[idx].x + scalar;
    C[idx].y = A[idx].y;
}

// C = A + B
__global__ void add_complex_kernel(const float2* A, const float2* B, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    C[idx].x = A[idx].x + B[idx].x;
    C[idx].y = A[idx].y + B[idx].y;
}

// C = A - B
__global__ void sub_complex_kernel(const float2* A, const float2* B, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    C[idx].x = A[idx].x - B[idx].x;
    C[idx].y = A[idx].y - B[idx].y;
}

// C = A * scalar (real scalar applied to complex)
__global__ void scale_complex_kernel(const float2* A, float scalar, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    C[idx].x = A[idx].x * scalar;
    C[idx].y = A[idx].y * scalar;
}

// C = a*A + b*B  (real scalars, complex vectors)
__global__ void axpby_complex_kernel(float a, const float2* A, float b, const float2* B, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    C[idx].x = a * A[idx].x + b * B[idx].x;
    C[idx].y = a * A[idx].y + b * B[idx].y;
}

// mulSpectrums conjugate: C[i] = A[i] * conj(B[i])
__global__ void mul_spectrums_conj_kernel(const float2* A, const float2* B, float2* C, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    float a = A[idx].x, b = A[idx].y;
    float c = B[idx].x, d = B[idx].y;
    C[idx].x = a*c + b*d;
    C[idx].y = b*c - a*d;
}

// Apply spatial mask P (real, single-channel, shared across all batches)
// H_real[batch*n + i] *= P[i] * scale
__global__ void apply_mask_kernel(float* H_real, const float* P, float scale, int n, int batch_count)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int total = n * batch_count;
    if (idx >= total) return;
    int local = idx % n;
    H_real[idx] *= P[local] * scale;
}

// Convert interleaved complex (float2) to real-only (extract real parts)
// DFT_REAL_OUTPUT + DFT_SCALE equivalent: take real part and scale by 1/N
__global__ void complex_to_real_scaled_kernel(const float2* src, float* dst, float scale, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    dst[idx] = src[idx].x * scale;
}

// Convert real to complex (set imaginary to 0)
__global__ void real_to_complex_kernel(const float* src, float2* dst, int total)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    dst[idx].x = src[idx];
    dst[idx].y = 0.0f;
}

extern "C" {

struct CsrtAdmmCudaState {
    cufftHandle plan_fwd;
    cufftHandle plan_inv;
    int rows, cols, n, batch;
    bool initialized;

    // Device buffers (persistent)
    float2 *d_F, *d_Y, *d_Sxy, *d_Sxx;
    float2 *d_H_complex, *d_G, *d_L;
    float2 *d_tmp1, *d_tmp2;
    float *d_H_real, *d_P;
    float *d_result_real;
};

static CsrtAdmmCudaState g_state = {};

void csrt_admm_cuda_cleanup()
{
    if (!g_state.initialized) return;
    cufftDestroy(g_state.plan_fwd);
    cufftDestroy(g_state.plan_inv);
    cudaFree(g_state.d_F);
    cudaFree(g_state.d_Y);
    cudaFree(g_state.d_Sxy);
    cudaFree(g_state.d_Sxx);
    cudaFree(g_state.d_H_complex);
    cudaFree(g_state.d_G);
    cudaFree(g_state.d_L);
    cudaFree(g_state.d_tmp1);
    cudaFree(g_state.d_tmp2);
    cudaFree(g_state.d_H_real);
    cudaFree(g_state.d_P);
    cudaFree(g_state.d_result_real);
    g_state.initialized = false;
}

static void ensure_state(int rows, int cols, int batch)
{
    if (g_state.initialized && g_state.rows == rows && g_state.cols == cols && g_state.batch >= batch)
        return;

    csrt_admm_cuda_cleanup();

    int n = rows * cols;
    size_t complex_batch_bytes = sizeof(float2) * n * batch;
    size_t real_batch_bytes = sizeof(float) * n * batch;
    size_t real_single_bytes = sizeof(float) * n;

    cudaMalloc(&g_state.d_F, complex_batch_bytes);
    cudaMalloc(&g_state.d_Y, sizeof(float2) * n);
    cudaMalloc(&g_state.d_Sxy, complex_batch_bytes);
    cudaMalloc(&g_state.d_Sxx, complex_batch_bytes);
    cudaMalloc(&g_state.d_H_complex, complex_batch_bytes);
    cudaMalloc(&g_state.d_G, complex_batch_bytes);
    cudaMalloc(&g_state.d_L, complex_batch_bytes);
    cudaMalloc(&g_state.d_tmp1, complex_batch_bytes);
    cudaMalloc(&g_state.d_tmp2, complex_batch_bytes);
    cudaMalloc(&g_state.d_H_real, real_batch_bytes);
    cudaMalloc(&g_state.d_P, real_single_bytes);
    cudaMalloc(&g_state.d_result_real, real_batch_bytes);

    int dims[2] = {rows, cols};
    int inembed[2] = {rows, cols};
    int onembed[2] = {rows, cols};

    cufftPlanMany(&g_state.plan_fwd, 2, dims,
                  inembed, 1, n, onembed, 1, n,
                  CUFFT_C2C, batch);
    cufftPlanMany(&g_state.plan_inv, 2, dims,
                  inembed, 1, n, onembed, 1, n,
                  CUFFT_C2C, batch);

    g_state.rows = rows;
    g_state.cols = cols;
    g_state.n = n;
    g_state.batch = batch;
    g_state.initialized = true;
}

// Main entry: runs ADMM for all channels on GPU
// features: vector of CV_32FC2 Mats (DFT of features)
// Y: CV_32FC2 Mat (DFT of labels)
// P: CV_32F Mat (spatial mask)
// admm_iterations: number of ADMM iterations
// result: output vector of CV_32FC2 Mats (filters in frequency domain)
void csrt_admm_cuda_batch(
    const float* const* feature_data,
    const float* y_data,
    const float* p_data,
    int rows, int cols, int num_channels,
    int admm_iterations,
    float** result_data)
{
    int n = rows * cols;
    int batch = num_channels;
    int total = n * batch;
    int threads = 256;
    int blocks = (total + threads - 1) / threads;
    int blocks_n = (n + threads - 1) / threads;

    ensure_state(rows, cols, batch);

    // Upload Y (shared across channels) and P
    cudaMemcpy(g_state.d_Y, y_data, sizeof(float2) * n, cudaMemcpyHostToDevice);
    cudaMemcpy(g_state.d_P, p_data, sizeof(float) * n, cudaMemcpyHostToDevice);

    // Upload features (each channel contiguous in batch buffer)
    for (int ch = 0; ch < batch; ch++) {
        cudaMemcpy(g_state.d_F + ch * n, feature_data[ch],
                   sizeof(float2) * n, cudaMemcpyHostToDevice);
    }

    // Sxy[ch] = F[ch] .* conj(Y)  — Y is broadcast to all channels
    // Sxx[ch] = F[ch] .* conj(F[ch])
    for (int ch = 0; ch < batch; ch++) {
        mul_spectrums_conj_kernel<<<blocks_n, threads>>>(
            g_state.d_F + ch * n, g_state.d_Y, g_state.d_Sxy + ch * n, n);
        mul_spectrums_conj_kernel<<<blocks_n, threads>>>(
            g_state.d_F + ch * n, g_state.d_F + ch * n, g_state.d_Sxx + ch * n, n);
    }

    float mu = 5.0f;
    float beta = 3.0f;
    float mu_max = 20.0f;
    float lambda = mu / 100.0f;
    float inv_n = 1.0f / (float)n;

    // H = divide_complex(Sxy, Sxx + lambda)
    add_scalar_kernel<<<blocks, threads>>>(g_state.d_Sxx, lambda, g_state.d_tmp1, total);
    divide_complex_kernel<<<blocks, threads>>>(g_state.d_Sxy, g_state.d_tmp1, g_state.d_H_complex, total);

    // H_real = IDFT(H) — batch inverse FFT then extract real + scale
    cufftExecC2C(g_state.plan_inv, g_state.d_H_complex, g_state.d_H_complex, CUFFT_INVERSE);
    complex_to_real_scaled_kernel<<<blocks, threads>>>(g_state.d_H_complex, g_state.d_H_real, inv_n, total);

    // H_real *= P
    apply_mask_kernel<<<blocks, threads>>>(g_state.d_H_real, g_state.d_P, 1.0f, n, batch);

    // H = DFT(H_real) — convert real to complex, then batch forward FFT
    real_to_complex_kernel<<<blocks, threads>>>(g_state.d_H_real, g_state.d_H_complex, total);
    cufftExecC2C(g_state.plan_fwd, g_state.d_H_complex, g_state.d_H_complex, CUFFT_FORWARD);

    // L = zeros
    cudaMemset(g_state.d_L, 0, sizeof(float2) * total);

    for (int iter = 0; iter < admm_iterations; iter++) {
        // tmp1 = Sxy + mu*H - L
        axpby_complex_kernel<<<blocks, threads>>>(mu, g_state.d_H_complex, -1.0f, g_state.d_L, g_state.d_tmp1, total);
        add_complex_kernel<<<blocks, threads>>>(g_state.d_Sxy, g_state.d_tmp1, g_state.d_tmp1, total);

        // tmp2 = Sxx + mu
        add_scalar_kernel<<<blocks, threads>>>(g_state.d_Sxx, mu, g_state.d_tmp2, total);

        // G = tmp1 / tmp2
        divide_complex_kernel<<<blocks, threads>>>(g_state.d_tmp1, g_state.d_tmp2, g_state.d_G, total);

        // tmp1 = mu*G + L
        axpby_complex_kernel<<<blocks, threads>>>(mu, g_state.d_G, 1.0f, g_state.d_L, g_state.d_tmp1, total);

        // H_real = IDFT(tmp1) (real, scaled)
        cufftExecC2C(g_state.plan_inv, g_state.d_tmp1, g_state.d_tmp1, CUFFT_INVERSE);
        complex_to_real_scaled_kernel<<<blocks, threads>>>(g_state.d_tmp1, g_state.d_H_real, inv_n, total);

        // H_real *= P * lm
        float lm = 1.0f / (lambda + mu);
        apply_mask_kernel<<<blocks, threads>>>(g_state.d_H_real, g_state.d_P, lm, n, batch);

        // H = DFT(H_real)
        real_to_complex_kernel<<<blocks, threads>>>(g_state.d_H_real, g_state.d_H_complex, total);
        cufftExecC2C(g_state.plan_fwd, g_state.d_H_complex, g_state.d_H_complex, CUFFT_FORWARD);

        // L = L + mu*(G - H)
        sub_complex_kernel<<<blocks, threads>>>(g_state.d_G, g_state.d_H_complex, g_state.d_tmp1, total);
        axpby_complex_kernel<<<blocks, threads>>>(1.0f, g_state.d_L, mu, g_state.d_tmp1, g_state.d_L, total);

        mu = fminf(mu_max, beta * mu);
    }

    // Download results — H is now the filter in frequency domain (CV_32FC2)
    for (int ch = 0; ch < batch; ch++) {
        cudaMemcpy(result_data[ch], g_state.d_H_complex + ch * n,
                   sizeof(float2) * n, cudaMemcpyDeviceToHost);
    }
}

} // extern "C"

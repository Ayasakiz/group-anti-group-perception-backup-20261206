#include "kcf_csrt_track_dual/fhog.h"
#include <cstring>

namespace dsst {

static void computeGradients(const cv::Mat& image,
                             std::vector<float>& r,
                             std::vector<int>& alfa0,
                             std::vector<int>& alfa1,
                             int height, int width, int numChannels)
{
    cv::Mat fimg;
    image.convertTo(fimg, CV_32F);

    cv::Mat kernel = (cv::Mat_<float>(1, 3) << -1.f, 0.f, 1.f);
    cv::Mat dx, dy;
    cv::filter2D(fimg, dx, -1, kernel);
    cv::filter2D(fimg, dy, -1, kernel.t());

    float arg_vector[NUM_SECTOR + 1];
    float boundary_x[NUM_SECTOR + 1];
    float boundary_y[NUM_SECTOR + 1];
    for (int i = 0; i <= NUM_SECTOR; ++i) {
        arg_vector[i] = static_cast<float>(i) * static_cast<float>(M_PI) / NUM_SECTOR;
        boundary_x[i] = std::cos(arg_vector[i]);
        boundary_y[i] = std::sin(arg_vector[i]);
    }

    r.assign(height * width, 0.0f);
    alfa0.assign(height * width, 0);
    alfa1.assign(height * width, 0);

    for (int j = 1; j < height - 1; ++j) {
        for (int i = 1; i < width - 1; ++i) {
            int bestCh = 0;
            float x = dx.at<cv::Vec3f>(j, i)[0];
            float y = dy.at<cv::Vec3f>(j, i)[0];
            float bestMag = std::sqrt(x * x + y * y);

            for (int ch = 1; ch < numChannels; ++ch) {
                float tx = dx.at<cv::Vec3f>(j, i)[ch];
                float ty = dy.at<cv::Vec3f>(j, i)[ch];
                float mag = std::sqrt(tx * tx + ty * ty);
                if (mag > bestMag) {
                    bestMag = mag;
                    bestCh = ch;
                    x = tx;
                    y = ty;
                }
            }
            r[j * width + i] = bestMag;

            float mmax = boundary_x[0] * x + boundary_y[0] * y;
            int maxi = 0;
            for (int kk = 0; kk < NUM_SECTOR; ++kk) {
                float dotProd = boundary_x[kk] * x + boundary_y[kk] * y;
                if (dotProd > mmax) {
                    mmax = dotProd;
                    maxi = kk;
                } else if (-dotProd > mmax) {
                    mmax = -dotProd;
                    maxi = kk + NUM_SECTOR;
                }
            }
            alfa0[j * width + i] = maxi % NUM_SECTOR;
            alfa1[j * width + i] = maxi;
        }
    }
}

static void buildHistograms(const std::vector<float>& r,
                             const std::vector<int>& alfa0,
                             const std::vector<int>& alfa1,
                             int k, int height, int width,
                             int sizeX, int sizeY, int p, int stringSize,
                             std::vector<float>& mapData)
{
    int k_half = k / 2;
    std::vector<int> nearest(k);
    for (int i = 0; i < k; ++i) nearest[i] = (i < k_half) ? -1 : 1;

    std::vector<float> w0(k), w1(k);
    for (int i = 0; i < k; ++i) {
        float a_x = (i < k_half) ? (k_half - i - 0.5f) : (i - k_half + 0.5f);
        float b_x = (i < k_half) ? (k_half + i + 0.5f) : (-i + k_half - 0.5f + k);
        w0[i] = 1.0f / a_x * ((a_x * b_x) / (a_x + b_x));
        w1[i] = 1.0f / b_x * ((a_x * b_x) / (a_x + b_x));
    }

    mapData.assign(sizeX * sizeY * p, 0.0f);

    for (int i = 0; i < sizeY; ++i) {
        for (int j = 0; j < sizeX; ++j) {
            for (int ii = 0; ii < k; ++ii) {
                for (int jj = 0; jj < k; ++jj) {
                    int py = k * i + ii;
                    int px = k * j + jj;
                    if (py <= 0 || py >= height - 1 || px <= 0 || px >= width - 1)
                        continue;
                    int idx = py * width + px;
                    float rv = r[idx];
                    int a0 = alfa0[idx];
                    int a1 = alfa1[idx];
                    float ww00 = w0[ii] * w0[jj];
                    float ww10 = w1[ii] * w0[jj];
                    float ww01 = w0[ii] * w1[jj];
                    float ww11 = w1[ii] * w1[jj];

                    mapData[i * stringSize + j * p + a0] += rv * ww00;
                    mapData[i * stringSize + j * p + a1 + NUM_SECTOR] += rv * ww00;

                    int ni = i + nearest[ii];
                    int nj = j + nearest[jj];

                    if (ni >= 0 && ni <= sizeY - 1) {
                        mapData[ni * stringSize + j * p + a0] += rv * ww10;
                        mapData[ni * stringSize + j * p + a1 + NUM_SECTOR] += rv * ww10;
                    }
                    if (nj >= 0 && nj <= sizeX - 1) {
                        mapData[i * stringSize + nj * p + a0] += rv * ww01;
                        mapData[i * stringSize + nj * p + a1 + NUM_SECTOR] += rv * ww01;
                    }
                    if (ni >= 0 && ni <= sizeY - 1 && nj >= 0 && nj <= sizeX - 1) {
                        mapData[ni * stringSize + nj * p + a0] += rv * ww11;
                        mapData[ni * stringSize + nj * p + a1 + NUM_SECTOR] += rv * ww11;
                    }
                }
            }
        }
    }
}

void getFeatureMaps(const cv::Mat& image, int k, FHOGMap& mapp)
{
    CV_Assert(image.channels() == 3);
    int height = image.rows;
    int width = image.cols;
    int numChannels = 3;
    int sizeX = width / k;
    int sizeY = height / k;
    int p = 3 * NUM_SECTOR;
    int stringSize = sizeX * p;

    mapp.sizeX = sizeX;
    mapp.sizeY = sizeY;
    mapp.numFeatures = p;

    std::vector<float> r;
    std::vector<int> alfa0, alfa1;
    computeGradients(image, r, alfa0, alfa1, height, width, numChannels);
    buildHistograms(r, alfa0, alfa1, k, height, width, sizeX, sizeY, p, stringSize, mapp.map);
}

void normalizeAndTruncate(FHOGMap& mapp, float alfa)
{
    int origSizeX = mapp.sizeX;
    int origSizeY = mapp.sizeY;
    int p = NUM_SECTOR;
    int xp = NUM_SECTOR * 3;
    int pp = NUM_SECTOR * 12;

    std::vector<float> partOfNorm(origSizeX * origSizeY, 0.0f);
    for (int i = 0; i < origSizeY; ++i) {
        for (int j = 0; j < origSizeX; ++j) {
            float sum = 0.0f;
            int base = (i * origSizeX + j) * xp;
            for (int f = 0; f < p; ++f) {
                float v = mapp.map[base + f];
                sum += v * v;
            }
            partOfNorm[i * origSizeX + j] = sum;
        }
    }

    int sizeX = origSizeX - 2;
    int sizeY = origSizeY - 2;
    if (sizeX <= 0 || sizeY <= 0) {
        mapp.sizeX = 0;
        mapp.sizeY = 0;
        mapp.numFeatures = pp;
        mapp.map.clear();
        return;
    }

    std::vector<float> newData(sizeY * sizeX * pp, 0.0f);
    int padW = origSizeX;

    for (int i = 1; i <= sizeY; ++i) {
        for (int j = 1; j <= sizeX; ++j) {
            int pos1 = i * origSizeX * xp + j * xp;
            int pos2 = (i - 1) * sizeX * pp + (j - 1) * pp;

            float n1 = std::sqrt(partOfNorm[i * padW + j] + partOfNorm[i * padW + j + 1] +
                                  partOfNorm[(i + 1) * padW + j] + partOfNorm[(i + 1) * padW + j + 1]) + FLT_EPS;
            for (int f = 0; f < p; ++f)
                newData[pos2 + f] = mapp.map[pos1 + f] / n1;
            for (int f = p; f < 3 * p; ++f)
                newData[pos2 + 4 * p + (f - p)] = mapp.map[pos1 + f] / n1;

            float n2 = std::sqrt(partOfNorm[i * padW + j] + partOfNorm[i * padW + j + 1] +
                                  partOfNorm[(i - 1) * padW + j] + partOfNorm[(i - 1) * padW + j + 1]) + FLT_EPS;
            for (int f = 0; f < p; ++f)
                newData[pos2 + p + f] = mapp.map[pos1 + f] / n2;
            for (int f = p; f < 3 * p; ++f)
                newData[pos2 + 6 * p + (f - p)] = mapp.map[pos1 + f] / n2;

            float n3 = std::sqrt(partOfNorm[i * padW + j] + partOfNorm[i * padW + j - 1] +
                                  partOfNorm[(i + 1) * padW + j] + partOfNorm[(i + 1) * padW + j - 1]) + FLT_EPS;
            for (int f = 0; f < p; ++f)
                newData[pos2 + 2 * p + f] = mapp.map[pos1 + f] / n3;
            for (int f = p; f < 3 * p; ++f)
                newData[pos2 + 8 * p + (f - p)] = mapp.map[pos1 + f] / n3;

            float n4 = std::sqrt(partOfNorm[i * padW + j] + partOfNorm[i * padW + j - 1] +
                                  partOfNorm[(i - 1) * padW + j] + partOfNorm[(i - 1) * padW + j - 1]) + FLT_EPS;
            for (int f = 0; f < p; ++f)
                newData[pos2 + 3 * p + f] = mapp.map[pos1 + f] / n4;
            for (int f = p; f < 3 * p; ++f)
                newData[pos2 + 10 * p + (f - p)] = mapp.map[pos1 + f] / n4;
        }
    }

    for (auto& v : newData) {
        if (v > alfa) v = alfa;
    }

    mapp.numFeatures = pp;
    mapp.sizeX = sizeX;
    mapp.sizeY = sizeY;
    mapp.map = std::move(newData);
}

void PCAFeatureMaps(FHOGMap& mapp)
{
    int sizeX = mapp.sizeX;
    int sizeY = mapp.sizeY;
    int p = mapp.numFeatures;
    int pp = NUM_SECTOR * 3 + 4;
    int yp = 4;
    int xp = NUM_SECTOR;
    float nx = 1.0f / std::sqrt(static_cast<float>(xp * 2));
    float ny = 1.0f / std::sqrt(static_cast<float>(yp));

    std::vector<float> newData(sizeX * sizeY * pp, 0.0f);

    for (int i = 0; i < sizeY; ++i) {
        for (int j = 0; j < sizeX; ++j) {
            int pos1 = (i * sizeX + j) * p;
            int pos2 = (i * sizeX + j) * pp;

            for (int jj = 0; jj < 2 * xp; ++jj) {
                float sum = 0.0f;
                for (int idx = pos1 + yp * xp + jj; idx < pos1 + 3 * yp * xp + jj; idx += 2 * xp)
                    sum += mapp.map[idx];
                newData[pos2 + jj] = sum * ny;
            }
            for (int jj = 0; jj < xp; ++jj) {
                float sum = 0.0f;
                for (int idx = pos1 + jj; idx < pos1 + jj + yp * xp; idx += xp)
                    sum += mapp.map[idx];
                newData[pos2 + 2 * xp + jj] = sum * ny;
            }
            for (int ii = 0; ii < yp; ++ii) {
                float sum = 0.0f;
                int start = pos1 + yp * xp + ii * xp * 2;
                for (int idx = start; idx < start + 2 * xp; ++idx)
                    sum += mapp.map[idx];
                newData[pos2 + 3 * xp + ii] = sum * nx;
            }
        }
    }

    mapp.numFeatures = pp;
    mapp.map = std::move(newData);
}

} // namespace dsst

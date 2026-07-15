#pragma once

#include <opencv2/opencv.hpp>
#include <vector>
#include <cmath>
#include <algorithm>

namespace dsst {

constexpr int NUM_SECTOR = 9;
constexpr float FLT_EPS = 1e-07f;

struct FHOGMap {
    int sizeX = 0;
    int sizeY = 0;
    int numFeatures = 0;
    std::vector<float> map;
};

void getFeatureMaps(const cv::Mat& image, int k, FHOGMap& mapp);
void normalizeAndTruncate(FHOGMap& mapp, float alfa);
void PCAFeatureMaps(FHOGMap& mapp);

} // namespace dsst

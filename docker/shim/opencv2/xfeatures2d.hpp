// Replication shim: Ubuntu's opencv-contrib packages omit xfeatures2d (non-free). The only use in this
// repository is describeKeypointsBrief() in src/frontend/keypoints.cpp, which nothing calls. This stub
// lets it compile and throws if it is ever called. It is added with -isystem from the Dockerfile.
#pragma once
#include <opencv2/features2d.hpp>
#include <stdexcept>
namespace cv { namespace xfeatures2d {
struct BriefDescriptorExtractor {
  static cv::Ptr<cv::Feature2D> create(int = 32, bool = false) {
    throw std::runtime_error("xfeatures2d BRIEF not available in this build (replication shim)");
  }
};
}}

#pragma once

#include <deque>
#include <optional>
#include <utility>

#include <opencv2/core.hpp>

#include "params.hpp"
#include "rune.hpp"

namespace mv {

// 瞄准结果：云台系，yaw 右正、pitch 抬头为正，单位 rad
struct Aim {
  double yaw = 0;
  double pitch = 0;
  double dist = 0;      // 到靶距离，m
  double dyaw = 0;      // 相对当前云台角的增量
  double dpitch = 0;
  bool has_delta = false;
};

struct PoseSolution {
  cv::Vec3d rvec{0, 0, 0};
  cv::Vec3d tvec{0, 0, 0};
  double reproj = 0;
};

cv::Mat cameraMatrix(const CalibParams& c);
cv::Mat scaledCameraMatrix(const CalibParams& c, double s);
cv::Mat distCoeffs(const CalibParams& c);
cv::Matx33d camToGimbal(const AimParams& a);

// 4 条灯条（待激活靶的十字）做 PnP，返回位姿
std::optional<PoseSolution> solvePose(const Target& t, const cv::Mat& K, const cv::Mat& D,
                                      const Params& p);

// 兜底：用"灯条到靶心距离"反推深度，2 条、4 条都能用
std::optional<cv::Vec3d> poseFromBars(const Target& t, const cv::Mat& K, const Params& p);

// 像素 + 深度 -> 3D 点
cv::Vec3d rayAt(cv::Point2f px, double z, const cv::Mat& K);

// 3D 点 -> 云台角；可选传入当前云台角得到增量
Aim aimFrom(const cv::Vec3d& tvec_cam, const Params& p, const double* cur_yaw = nullptr,
            const double* cur_pitch = nullptr);

// 动靶提前量：像素速度做线性拟合（小能量机关 π/3 rad/s、大能量机关 0.8~3.1 rad/s）
class LeadFilter {
 public:
  void reset();
  void push(double t, cv::Point2f p, int max_frames);
  bool velocity(cv::Point2f& v) const;   // px/s
  cv::Point2f predict(double dt) const;
  bool ready() const { return buf_.size() >= 4; }

 private:
  std::deque<std::pair<double, cv::Point2f>> buf_;
  cv::Point2f vel_{0, 0};
};

}  // namespace mv

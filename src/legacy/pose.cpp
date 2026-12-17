#include "pose.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace mv {
namespace {
constexpr double kDeg2Rad = CV_PI / 180.0;
}

cv::Mat cameraMatrix(const CalibParams& c) {
  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  K.at<double>(0, 0) = c.fx;
  K.at<double>(1, 1) = c.fy;
  K.at<double>(0, 2) = c.cx;
  K.at<double>(1, 2) = c.cy;
  return K;
}

cv::Mat scaledCameraMatrix(const CalibParams& c, double s) {
  cv::Mat K = cameraMatrix(c);
  K.at<double>(0, 0) *= s;
  K.at<double>(1, 1) *= s;
  K.at<double>(0, 2) *= s;
  K.at<double>(1, 2) *= s;
  return K;
}

cv::Mat distCoeffs(const CalibParams& c) {
  cv::Mat D(1, 5, CV_64F);
  D.at<double>(0, 0) = c.k1;
  D.at<double>(0, 1) = c.k2;
  D.at<double>(0, 2) = c.p1;
  D.at<double>(0, 3) = c.p2;
  D.at<double>(0, 4) = c.k3;
  return D;
}

cv::Matx33d camToGimbal(const AimParams& a) {
  const double p = a.cam_pitch_deg * kDeg2Rad;   // 抬头为正
  const double y = a.cam_yaw_deg * kDeg2Rad;     // 右偏为正
  const double r = a.cam_roll_deg * kDeg2Rad;
  const cv::Matx33d Rx(1, 0, 0, 0, std::cos(p), -std::sin(p), 0, std::sin(p), std::cos(p));
  const cv::Matx33d Ry(std::cos(y), 0, std::sin(y), 0, 1, 0, -std::sin(y), 0, std::cos(y));
  const cv::Matx33d Rz(std::cos(r), -std::sin(r), 0, std::sin(r), std::cos(r), 0, 0, 0, 1);
  return Rx * Ry * Rz;
}

std::optional<PoseSolution> solvePose(const Target& t, const cv::Mat& K, const cv::Mat& D,
                                      const Params& p) {
  if (t.lit.size() < 4) return std::nullopt;   // 只有待激活靶是 4 条

  const double half = p.target.bar_span_mm / 2000.0;   // 对侧灯条中心距的一半，m
  // 十字四点：四灯条中心分别在 ±x、±y 上
  const std::vector<cv::Point3f> obj = {
      {static_cast<float>(-half), 0, 0}, {0, static_cast<float>(-half), 0},
      {static_cast<float>(half), 0, 0}, {0, static_cast<float>(half), 0}};

  // 按绕靶心角序排列后依次对应；十字对 90° 旋转自对称，起点无关
  std::vector<cv::Point2f> img;
  img.reserve(4);
  for (const auto& b : t.lit) img.push_back(b.center);
  std::sort(img.begin(), img.end(), [&](const cv::Point2f& a, const cv::Point2f& b) {
    return std::atan2(a.y - t.center.y, a.x - t.center.x) <
           std::atan2(b.y - t.center.y, b.x - t.center.x);
  });

  std::optional<PoseSolution> best;
  const int flags[] = {cv::SOLVEPNP_IPPE, cv::SOLVEPNP_ITERATIVE};
  for (int flag : flags) {
    cv::Vec3d rvec, tvec;
    bool ok = false;
    try {
      ok = cv::solvePnP(obj, img, K, D, rvec, tvec, false, flag);
    } catch (const cv::Exception&) {
      continue;
    }
    if (!ok || tvec[2] <= 0) continue;
    if (p.pose.refine >= 0.5f) {
      try {
        cv::solvePnPRefineLM(obj, img, K, D, rvec, tvec);
      } catch (const cv::Exception&) {
      }
    }
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, K, D, proj);
    double err = 0;
    for (size_t i = 0; i < proj.size(); ++i) err += cv::norm(proj[i] - img[i]);
    err /= static_cast<double>(proj.size());

    const double d = cv::norm(tvec);
    if (d < p.pose.dist_min || d > p.pose.dist_max) continue;
    if (err > p.pose.reproj_max_px) continue;
    if (!best || err < best->reproj) best = PoseSolution{rvec, tvec, err};
  }
  return best;
}

cv::Vec3d rayAt(cv::Point2f px, double z, const cv::Mat& K) {
  const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1);
  const double cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
  return cv::Vec3d((px.x - cx) / fx * z, (px.y - cy) / fy * z, z);
}

std::optional<cv::Vec3d> poseFromBars(const Target& t, const cv::Mat& K, const Params& p) {
  if (t.lit.size() < 2 || t.radius_px <= 0.5f) return std::nullopt;
  const double half = p.target.bar_span_mm / 2000.0;
  const double z = K.at<double>(0, 0) * half / t.radius_px;   // 投影半径 ≈ fx*half/Z
  if (z < p.pose.dist_min || z > p.pose.dist_max) return std::nullopt;
  return rayAt(t.center, z, K);
}

Aim aimFrom(const cv::Vec3d& tvec_cam, const Params& p, const double* cur_yaw,
            const double* cur_pitch) {
  const cv::Matx33d R = camToGimbal(p.aim);
  const cv::Vec3d vc = R * tvec_cam;
  const double x = vc[0] + p.aim.cam_x_m - p.aim.muzzle_x_m;
  const double yv = vc[1] + p.aim.cam_y_m - p.aim.muzzle_y_m;
  const double z = vc[2] + p.aim.cam_z_m - p.aim.muzzle_z_m;

  const double h = std::hypot(x, z);
  double y = yv;
  if (p.aim.bullet_speed > 0.5f) {                       // 弹道下坠补偿
    const double tf = std::sqrt(h * h + y * y) / p.aim.bullet_speed;
    y -= 0.5 * p.aim.gravity * tf * tf;
  }

  Aim a;
  a.yaw = std::atan2(x, z);
  a.pitch = -std::atan2(y, h);                           // 抬头为正
  a.dist = std::sqrt(h * h + yv * yv);
  if (cur_yaw && cur_pitch) {
    a.dyaw = std::remainder(a.yaw - *cur_yaw, 2.0 * CV_PI);
    a.dpitch = a.pitch - *cur_pitch;
    a.has_delta = true;
  }
  return a;
}

void LeadFilter::reset() {
  buf_.clear();
  vel_ = cv::Point2f(0, 0);
}

void LeadFilter::push(double t, cv::Point2f p, int max_frames) {
  if (!buf_.empty() && t <= buf_.back().first) return;
  buf_.emplace_back(t, p);
  while (static_cast<int>(buf_.size()) > std::max(3, max_frames)) buf_.pop_front();
  cv::Point2f v(0, 0);
  if (velocity(v)) vel_ = v;
}

bool LeadFilter::velocity(cv::Point2f& v) const {
  const int n = static_cast<int>(buf_.size());
  if (n < 3) return false;
  // 对时间做中心化的最小二乘：v = Σ(dt·dp)/Σ(dt²)
  double tm = 0;
  for (const auto& s : buf_) tm += s.first;
  tm /= n;
  double stt = 0;
  cv::Point2f stp(0, 0);
  for (const auto& s : buf_) {
    const double dt = s.first - tm;
    stt += dt * dt;
    stp += cv::Point2f(static_cast<float>(dt) * s.second.x, static_cast<float>(dt) * s.second.y);
  }
  if (stt < 1e-9) return false;
  v = stp * static_cast<float>(1.0 / stt);
  return true;
}

cv::Point2f LeadFilter::predict(double dt) const {
  if (buf_.empty()) return cv::Point2f(0, 0);
  return buf_.back().second + vel_ * static_cast<float>(dt);
}

}  // namespace mv

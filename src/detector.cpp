// =============================================================================
//  适配层：把 mv::（原算法）接到 ROS 节点上。
//
//  原 main.cpp 的循环逻辑搬到了 Detector::detect()：
//    缩放到 proc_width → RuneDetector::detect() → PnP/反推深度 → aimFrom()
//    → 动靶提前量 → 射界判定
//
//  ROS 一侧只管取图和发消息，算法本身一行没改。
// =============================================================================

#include "vision_node_cpp/detector.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include <opencv2/imgproc.hpp>

#include "vision_node_cpp/legacy/config.hpp"
#include "vision_node_cpp/legacy/pose.hpp"
#include "vision_node_cpp/legacy/rune.hpp"

namespace vision {

struct Detector::Impl {
  mv::Params params;
  std::unique_ptr<mv::RuneDetector> rune;

  mv::LeadFilter lead;
  cv::Point2f last_px{0.f, 0.f};
  double last_seen{0.0};

  bool ready{false};

  // 瞄准点角速度（前馈用）
  double hist_yaw{0.0}, hist_pitch{0.0}, hist_t{-1.0}, hist_rate_yaw{0.0}, hist_rate_pitch{0.0};
  bool have_hist{false};

  // 丢帧外推：记住上一帧的有效瞄准与角速度
  double prev_t{-1.0};
  double prev_yaw{0.0};
  double prev_pitch{0.0};
  double prev_dist{0.0};
  double prev_u{0.0};
  double prev_v{0.0};
  double vel_yaw{0.0};
  double vel_pitch{0.0};
  bool has_prev{false};
  double hold_s{0.35};
  double lead_latency{0.0};   // 额外前馈时间（图像处理/通信延迟补偿）

  // 上一帧结果，供 drawOverlay() 使用
  std::optional<mv::RuneResult> last_res;
  mv::Aim last_aim;
  bool has_aim{false};
};

Detector::Detector() : impl_(std::make_unique<Impl>()) {}

Detector::~Detector() = default;

bool Detector::initialize(int width, int height, const std::string & config_file)
{
  (void)width;
  (void)height;

  if (!config_file.empty()) {
    if (!mv::loadParams(config_file, impl_->params)) {
      return false;   // 指定了配置文件却读不到，明确失败
    }
  }
  // 没配置就用 config.hpp 里的默认值（已按仿真 1280x720 / 60° 调好）

  impl_->rune = std::make_unique<mv::RuneDetector>(impl_->params);  // ctor 要非 const 引用
  impl_->ready = true;
  return true;
}

void Detector::setLeadLatency(double seconds)
{
  if (seconds >= 0.0) {
    impl_->lead_latency = seconds;
  }
}

void Detector::setHoldWindow(double seconds)
{
  if (seconds >= 0.0) {
    impl_->hold_s = seconds;
  }
}

void Detector::setBulletSpeed(double mps)
{
  if (mps > 0.0) {
    impl_->params.aim.bullet_speed = static_cast<float>(mps);
  }
}

void Detector::setIntrinsics(double fx, double fy, double cx, double cy)
{
  if (fx <= 0.0 || fy <= 0.0) {
    return;
  }
  impl_->params.calib.fx = static_cast<float>(fx);
  impl_->params.calib.fy = static_cast<float>(fy);
  impl_->params.calib.cx = static_cast<float>(cx);
  impl_->params.calib.cy = static_cast<float>(cy);
}

Detection Detector::detect(const cv::Mat & bgr, double t_sec)
{
  Detection out;
  if (!impl_->ready || !impl_->rune || bgr.empty()) {
    return out;
  }

  mv::Params & p = impl_->params;

  // ---- 1. 缩放到检测分辨率（减小计算量）----
  cv::Mat img;
  const double s = static_cast<double>(p.proc_width) / static_cast<double>(bgr.cols);
  if (std::abs(s - 1.0) > 1e-3) {
    cv::resize(bgr, img, cv::Size(), s, s, cv::INTER_LINEAR);
  } else {
    img = bgr;
  }

  const cv::Mat K = mv::scaledCameraMatrix(p.calib, s);
  const cv::Mat D = mv::distCoeffs(p.calib);

  // ---- 2. 灯条检测 + 灯效判定 ----
  const auto res = impl_->rune->detect(img);
  impl_->last_res = res;
  impl_->has_aim = false;

  if (!res || res->pending < 0) {
    if (impl_->last_seen > 0.0 && t_sec - impl_->last_seen > 0.3) {
      impl_->lead.reset();
      impl_->last_seen = 0.0;
    }
    // ---- 丢帧外推：短时按角速度延长上一帧的瞄准，让输出连续 ----
    if (impl_->has_prev) {
      const double dt = t_sec - impl_->prev_t;
      if (dt >= 0.0 && dt <= impl_->hold_s) {
        out.found = true;
        out.has_aim = true;
        out.predicted = true;
        out.yaw = impl_->prev_yaw + impl_->vel_yaw * dt;
        out.pitch = impl_->prev_pitch + impl_->vel_pitch * dt;
        out.dist = impl_->prev_dist;
        out.u = impl_->prev_u;
        out.v = impl_->prev_v;
        out.safe = true;
        out.yaw_rate = impl_->hist_rate_yaw;
        out.pitch_rate = impl_->hist_rate_pitch;
        impl_->last_aim.yaw = out.yaw;
        impl_->last_aim.pitch = out.pitch;
        impl_->last_aim.dist = out.dist;
        impl_->has_aim = true;
        return out;
      }
    }
    impl_->has_prev = false;
    return out;
  }

  const mv::Target & t = res->targets[res->pending];

  // ---- 3. 位姿：PnP 优先，退化时用灯条半径反推 ----
  cv::Vec3d tvec;
  bool has_tvec = false;
  if (const auto sol = mv::solvePose(t, K, D, p)) {
    tvec = sol->tvec;
    has_tvec = true;
  } else if (const auto fb = mv::poseFromBars(t, K, p)) {
    tvec = *fb;
    has_tvec = true;
  }

  out.found = true;
  out.u = t.center.x / s;
  out.v = t.center.y / s;
  out.score = t.conf;

  if (!has_tvec) {
    return out;   // 看到靶但算不出距离，不给角度
  }

  // ---- 4. 云台角 + 弹道补偿 ----
  mv::Aim aim = mv::aimFrom(tvec, p);
  out.has_aim = true;
  out.dist = aim.dist;

  // ---- 5. 动靶提前量 ----
  const float jump = impl_->last_seen > 0.0 ? cv::norm(t.center - impl_->last_px) : 0.f;
  if (impl_->last_seen > 0.0 &&
    (t_sec - impl_->last_seen > 0.3 || jump > 3.f * t.radius_px))
  {
    impl_->lead.reset();   // 换靶或丢帧，速度作废
  }
  impl_->lead.push(t_sec, t.center, static_cast<int>(p.aim.lead_frames));
  impl_->last_px = t.center;
  impl_->last_seen = t_sec;

  if (p.aim.lead_enable >= 0.5f && impl_->lead.ready() && p.aim.bullet_speed > 0.5f) {
    cv::Point2f v_px;
    if (impl_->lead.velocity(v_px)) {
      const double fx = K.at<double>(0, 0);
      const double v_mps = cv::norm(v_px) * (aim.dist / fx);
      if (v_mps <= p.aim.lead_max_mps) {
        const double tf = aim.dist / p.aim.bullet_speed + impl_->lead_latency;
        const cv::Vec3d tv = mv::rayAt(
          t.center + v_px * static_cast<float>(tf), aim.dist, K);
        aim = mv::aimFrom(tv, p);
      } else {
        impl_->lead.reset();   // 速度突变，多半是跟踪串靶
      }
    }
  }

  // ---- 6. 射界判定（越界只报角度，safe=false）----
  bool safe = true;
  const double yaw_d = aim.yaw * 180.0 / CV_PI;
  const double pitch_d = aim.pitch * 180.0 / CV_PI;
  if (yaw_d < p.aim.yaw_min_deg || yaw_d > p.aim.yaw_max_deg ||
    pitch_d < p.aim.pitch_min_deg || pitch_d > p.aim.pitch_max_deg)
  {
    safe = false;
  }

  // 记录角速度（用于丢帧外推），做一阶低通抑制噪声
  if (impl_->has_prev && t_sec > impl_->prev_t + 1e-4) {
    const double dt = t_sec - impl_->prev_t;
    const double vy = (aim.yaw - impl_->prev_yaw) / dt;
    const double vp = (aim.pitch - impl_->prev_pitch) / dt;
    impl_->vel_yaw = 0.7 * impl_->vel_yaw + 0.3 * vy;
    impl_->vel_pitch = 0.7 * impl_->vel_pitch + 0.3 * vp;
  }
  impl_->prev_t = t_sec;
  impl_->prev_yaw = aim.yaw;
  impl_->prev_pitch = aim.pitch;
  impl_->prev_dist = aim.dist;
  impl_->prev_u = t.center.x / s;
  impl_->prev_v = t.center.y / s;
  impl_->has_prev = true;

  if (impl_->have_hist && t_sec > impl_->hist_t + 1e-4 && t_sec - impl_->hist_t < 0.25) {
    const double dt = t_sec - impl_->hist_t;
    double ry = (aim.yaw - impl_->hist_yaw) / dt;
    double rp = (aim.pitch - impl_->hist_pitch) / dt;
    ry = std::max(-4.0, std::min(4.0, ry));
    rp = std::max(-4.0, std::min(4.0, rp));
    impl_->hist_rate_yaw = 0.7 * impl_->hist_rate_yaw + 0.3 * ry;
    impl_->hist_rate_pitch = 0.7 * impl_->hist_rate_pitch + 0.3 * rp;
  } else {
    impl_->hist_rate_yaw = 0.0;
    impl_->hist_rate_pitch = 0.0;
  }
  impl_->hist_yaw = aim.yaw;
  impl_->hist_pitch = aim.pitch;
  impl_->hist_t = t_sec;
  impl_->have_hist = true;

  impl_->last_aim = aim;
  impl_->has_aim = true;

  out.yaw = aim.yaw;
  out.pitch = aim.pitch;
  out.safe = safe;
  out.yaw_rate = impl_->hist_rate_yaw;
  out.pitch_rate = impl_->hist_rate_pitch;
  return out;
}

void Detector::drawOverlay(cv::Mat & img) const
{
  if (!impl_->rune || img.empty()) {
    return;
  }
  // 算法是在 proc_width 缩略图上跑的，标注也必须画在同一尺度上，
  // 否则坐标只有一半，圈会飘到画面左上角。
  const mv::Aim * aim = impl_->has_aim ? &impl_->last_aim : nullptr;
  const double s = static_cast<double>(impl_->params.proc_width) / img.cols;
  if (std::abs(s - 1.0) > 1e-3) {
    cv::Mat small;
    cv::resize(img, small, cv::Size(), s, s, cv::INTER_LINEAR);
    impl_->rune->draw(small, impl_->last_res, aim);
    cv::resize(small, img, img.size(), 0, 0, cv::INTER_LINEAR);
  } else {
    impl_->rune->draw(img, impl_->last_res, aim);
  }
}

const cv::Mat & Detector::maskImage() const
{
  static const cv::Mat kEmpty;
  if (!impl_->rune) {
    return kEmpty;
  }
  return impl_->rune->maskImage();
}

}  // namespace vision

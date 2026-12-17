#include "rune.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

#include <opencv2/imgproc.hpp>

#include "compat.hpp"
#include "pose.hpp"

namespace mv {
namespace {

constexpr float kPi = static_cast<float>(CV_PI);

float angleDiff(float a, float b) {
  float d = std::fabs(a - b);
  while (d > kPi) d = std::fabs(d - 2.f * kPi);
  return d;
}

// 最小二乘圆（Kasa），点太少或退化返回 false
bool kasaCircle(const std::vector<cv::Point2f>& pts, cv::Point2f& c, float& r) {
  const int n = static_cast<int>(pts.size());
  if (n < 3) return false;
  cv::Mat A(n, 3, CV_64F), b(n, 1, CV_64F), sol;
  for (int i = 0; i < n; ++i) {
    A.at<double>(i, 0) = 2.0 * pts[i].x;
    A.at<double>(i, 1) = 2.0 * pts[i].y;
    A.at<double>(i, 2) = 1.0;
    b.at<double>(i, 0) = double(pts[i].x) * pts[i].x + double(pts[i].y) * pts[i].y;
  }
  if (!cv::solve(A, b, sol, cv::DECOMP_SVD)) return false;
  const double cx = sol.at<double>(0), cy = sol.at<double>(1);
  const double rr = sol.at<double>(2) + cx * cx + cy * cy;
  if (rr <= 0) return false;
  c = cv::Point2f(static_cast<float>(cx), static_cast<float>(cy));
  r = static_cast<float>(std::sqrt(rr));
  return true;
}

}  // namespace

const char* toString(TargetState s) {
  switch (s) {
    case TargetState::kPending: return "PENDING";
    case TargetState::kActivated: return "ACTIVATED";
    case TargetState::kUnselected: return "UNSELECTED";
    default: return "UNKNOWN";
  }
}

const char* toCode(TargetState s) {
  switch (s) {
    case TargetState::kPending: return "pending";
    case TargetState::kActivated: return "activated";
    case TargetState::kUnselected: return "unselected";
    default: return "unknown";
  }
}

cv::Mat RuneDetector::buildMask(const cv::Mat& bgr) {
  const ColorParams& c = p_.color;
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  if (c.blur >= 1) {
    const int k = static_cast<int>(c.blur) * 2 + 1;
    cv::GaussianBlur(hsv, hsv, cv::Size(k, k), 0);
  }
  cv::Mat mask = cv::Mat::zeros(hsv.size(), CV_8U), tmp;
  auto addRange = [&](float h_lo, float h_hi) {
    if (h_hi <= h_lo) return;
    cv::inRange(hsv, cv::Scalar(h_lo, c.s_min, c.v_min), cv::Scalar(h_hi, 255, 255), tmp);
    cv::bitwise_or(mask, tmp, mask);
  };
  if (c.mode == "red" || c.mode == "both") {
    addRange(c.red_h_lo1, c.red_h_hi1);
    addRange(c.red_h_lo2, c.red_h_hi2);
  }
  if (c.mode == "blue" || c.mode == "both") addRange(c.blue_h_lo, c.blue_h_hi);

  if (c.open_k >= 2)
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_RECT,
                                               cv::Size(int(c.open_k), int(c.open_k))));
  if (c.close_k >= 2)
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT,
                                               cv::Size(int(c.close_k), int(c.close_k))));
  mask_ = mask;
  return mask;
}

std::vector<Bar> RuneDetector::findBars(const cv::Mat& mask) const {
  const BarParams& b = p_.bar;
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<Bar> out;
  out.reserve(contours.size());
  for (const auto& cnt : contours) {
    const float area = static_cast<float>(cv::contourArea(cnt));
    if (area < b.min_area || area > b.max_area) continue;
    const cv::RotatedRect rr = cv::minAreaRect(cnt);
    const float lo = std::min(rr.size.width, rr.size.height);
    const float hi = std::max(rr.size.width, rr.size.height);
    if (lo < 1.0f || hi / lo < b.min_aspect) continue;
    if (area / (rr.size.width * rr.size.height + 1e-6f) < b.min_fill) continue;
    Bar bar;
    bar.center = rr.center;
    bar.length = hi;
    bar.angle = static_cast<float>(rr.angle * CV_PI / 180.0);
    bar.area = area;
    out.push_back(bar);
  }
  return out;
}

// 单链接聚类：连接距离由"最近邻距离中位数"自适应，避免随射距手改像素阈值
std::vector<std::vector<int>> RuneDetector::clusterBars(const std::vector<Bar>& bars) const {
  const int n = static_cast<int>(bars.size());
  std::vector<std::vector<int>> groups;
  if (n == 0) return groups;

  float link = 0;
  if (n >= 2) {
    std::vector<float> nnd;
    nnd.reserve(n);
    for (int i = 0; i < n; ++i) {
      float best = std::numeric_limits<float>::max();
      for (int j = 0; j < n; ++j)
        if (i != j)
          best = std::min(best, static_cast<float>(cv::norm(bars[i].center - bars[j].center)));
      nnd.push_back(best);
    }
    std::nth_element(nnd.begin(), nnd.begin() + nnd.size() / 2, nnd.end());
    link = p_.target.cluster_link * nnd[nnd.size() / 2];
  }
  if (link <= 0) {   // 只有一条灯条
    groups.push_back({0});
    return groups;
  }

  std::vector<char> used(n, 0);
  for (int i = 0; i < n; ++i) {
    if (used[i]) continue;
    std::vector<int> g{i};
    used[i] = 1;
    for (size_t k = 0; k < g.size(); ++k) {
      for (int j = 0; j < n; ++j) {
        if (used[j]) continue;
        if (cv::norm(bars[g[k]].center - bars[j].center) < link) {
          g.push_back(j);
          used[j] = 1;
        }
      }
    }
    groups.push_back(std::move(g));
  }
  return groups;
}

Target RuneDetector::classify(const std::vector<Bar>& bars, const std::vector<int>& idx) const {
  const TargetParams& t = p_.target;
  Target out;
  cv::Point2f c(0, 0);
  for (int i : idx) c += bars[i].center;
  c *= 1.f / static_cast<float>(idx.size());
  out.center = c;
  out.bars = static_cast<int>(idx.size());
  out.lit.reserve(idx.size());
  float rsum = 0;
  for (int i : idx) {
    out.lit.push_back(bars[i]);
    rsum += cv::norm(bars[i].center - c);
  }
  out.radius_px = rsum / static_cast<float>(idx.size());

  // 判据只数灯条：4 条 = 待激活（十字）；2 条且共线 = 已激活（两侧亮）
  if (out.bars >= static_cast<int>(t.pending_bars)) {
    out.state = TargetState::kPending;
    out.conf = 1.f;
  } else if (out.bars == static_cast<int>(t.activated_bars)) {
    const cv::Point2f v0 = out.lit[0].center - c;
    const cv::Point2f v1 = out.lit[1].center - c;
    const float a0 = std::atan2(v0.y, v0.x);
    const float a1 = std::atan2(v1.y, v1.x);
    const float dev = std::fabs(angleDiff(a0, a1) - kPi);   // 0 = 正好 180°
    const float tol = t.opposite_tol_deg * kPi / 180.f;
    if (dev <= tol) {
      out.state = TargetState::kActivated;
      out.conf = std::max(0.f, 1.f - dev / tol);
    } else {
      out.state = TargetState::kUnknown;   // 两条不共线，可能是两块拼接
      out.conf = 0.f;
    }
  } else {
    out.state = TargetState::kUnknown;     // 1 条 / 3 条：灯效不完整
    out.conf = 0.f;
  }
  if (out.conf < t.min_conf) out.state = TargetState::kUnknown;
  return out;
}

bool RuneDetector::fitWheel(const std::vector<Target>& ts, cv::Point2f& c, float& r) const {
  if (ts.size() < 3) return false;
  std::vector<cv::Point2f> pts;
  pts.reserve(ts.size());
  for (const auto& t : ts) pts.push_back(t.center);
  if (!kasaCircle(pts, c, r)) return false;
  // 残差校验：偏离圆 25% 以上认为不是同一个五靶机构
  for (const auto& t : ts)
    if (std::fabs(cv::norm(t.center - c) - r) > 0.25f * r) return false;
  return true;
}

std::optional<RuneResult> RuneDetector::detect(const cv::Mat& bgr) {
  mask_ = buildMask(bgr);
  const std::vector<Bar> bars = findBars(mask_);
  if (bars.empty()) return std::nullopt;

  RuneResult res;
  for (const auto& g : clusterBars(bars)) {
    Target t = classify(bars, g);
    if (t.state != TargetState::kUnknown) res.targets.push_back(t);
  }
  if (res.targets.empty()) return std::nullopt;

  float best_score = -1;
  for (size_t i = 0; i < res.targets.size(); ++i) {
    const Target& t = res.targets[i];
    if (t.state == TargetState::kActivated) ++res.n_activated;
    if (t.state == TargetState::kPending) {
      const float score = t.conf + 0.01f * static_cast<float>(t.bars);
      if (score > best_score) {
        best_score = score;
        res.pending = static_cast<int>(i);
      }
    }
  }
  res.has_wheel = fitWheel(res.targets, res.wheel_center, res.wheel_radius_px);
  return res;
}

void RuneDetector::draw(cv::Mat& img, const std::optional<RuneResult>& may, const Aim* aim) const {
  if (!may || may->targets.empty()) {
    cv::putText(img, "NO TARGET", cv::Point(10, 28), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                cv::Scalar(0, 0, 255), 2);
    return;
  }
  const RuneResult& r = *may;
  for (size_t i = 0; i < r.targets.size(); ++i) {
    const Target& t = r.targets[i];
    const bool is_pending = static_cast<int>(i) == r.pending;
    const cv::Scalar col = is_pending ? cv::Scalar(0, 255, 0)
                                      : cv::Scalar(0, 165, 255);   // 未激活=橙，已激活=绿
    const int rad = std::max(6, static_cast<int>(t.radius_px * 1.6f));
    cv::circle(img, t.center, rad, col, is_pending ? 2 : 1);
    for (const auto& b : t.lit) cv::circle(img, b.center, 2, col, -1);
    cv::putText(img, is_pending ? "PENDING" : "ACT", cv::Point(int(t.center.x) - 22,
                                                              int(t.center.y) - rad - 6),
                cv::FONT_HERSHEY_SIMPLEX, 0.45, col, 1);
  }
  if (r.pending >= 0) {
    const cv::Point2f c = r.targets[r.pending].center;
    cv::drawMarker(img, c, cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 18, 2);
  }
  if (r.has_wheel) cv::circle(img, r.wheel_center, static_cast<int>(r.wheel_radius_px),
                              cv::Scalar(80, 160, 80), 1);

  if (aim) {
    cv::putText(img, cv::format("yaw %+.1f pitch %+.1f d %.2fm", aim->yaw * 180.0 / CV_PI,
                                aim->pitch * 180.0 / CV_PI, aim->dist),
                cv::Point(10, img.rows - 12), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(0, 255, 255), 2);
  }
  if (p_.display.show_debug >= 1) {
    cv::putText(img, cv::format("pending %d/%d  activated %d", r.pending >= 0 ? 1 : 0,
                                static_cast<int>(r.targets.size()), r.n_activated),
                cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(200, 255, 200), 2);
  }
}

}  // namespace mv

#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "params.hpp"

namespace mv {

struct Aim;   // pose.hpp

// 三种灯效（规则 5.5.4）：
//  kPending   待激活 —— 上下左右 4 条全亮，当前唯一有效目标
//  kActivated 已激活 —— 仅两侧 2 条亮，本轮不可再计分
//  kUnselected 未选中 —— 4 条全灭（不可见，靠不出现在结果里表示）
enum class TargetState { kPending, kActivated, kUnselected, kUnknown };
const char* toString(TargetState s);
const char* toCode(TargetState s);

// 一条点亮的灯条
struct Bar {
  cv::Point2f center{0, 0};
  float length = 0;
  float angle = 0;          // 长边方向，rad
  float area = 0;
};

// 一个靶面 + 它的灯效判定
struct Target {
  cv::Point2f center{0, 0};      // 靶面中心（四灯条的中心）
  TargetState state = TargetState::kUnknown;
  int bars = 0;                  // 点亮灯条数
  float radius_px = 0;           // 灯条到中心的平均距离
  float conf = 0;
  std::vector<Bar> lit;          // 点亮灯条（≤4）
};

struct RuneResult {
  std::vector<Target> targets;     // 本帧可见的靶（未选中的看不到）
  int pending = -1;                // 待激活靶下标
  int n_activated = 0;             // 已激活靶数（阶段进度）
  cv::Point2f wheel_center{0, 0};  // 五靶轨迹圆心（≥3 靶可见才拟合）
  float wheel_radius_px = 0;
  bool has_wheel = false;
};

class RuneDetector {
 public:
  explicit RuneDetector(Params& p) : p_(p) {}

  std::optional<RuneResult> detect(const cv::Mat& bgr);
  const cv::Mat& maskImage() const { return mask_; }
  void draw(cv::Mat& img, const std::optional<RuneResult>& r, const Aim* aim) const;

 private:
  cv::Mat buildMask(const cv::Mat& bgr);
  std::vector<Bar> findBars(const cv::Mat& mask) const;
  std::vector<std::vector<int>> clusterBars(const std::vector<Bar>& bars) const;
  Target classify(const std::vector<Bar>& bars, const std::vector<int>& idx) const;
  bool fitWheel(const std::vector<Target>& ts, cv::Point2f& c, float& r) const;

  Params& p_;
  cv::Mat mask_;
};

}  // namespace mv

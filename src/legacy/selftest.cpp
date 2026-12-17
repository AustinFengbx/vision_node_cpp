// 离线自检：无相机时用合成五靶机构验证 灯效判定 / 位姿 / 瞄准 / 提前量
// 用法：./vision_selftest [--config config.yaml]   输出 selftest_*.png
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "config.hpp"
#include "pose.hpp"
#include "rune.hpp"

namespace {

constexpr int kW = 1280;
constexpr int kH = 720;
constexpr double kFx = 700.0;      // 与 config 默认内参一致
constexpr double kDist = 2.0;      // 合成场景的射距 m
constexpr double kWheelR = 350.0;  // 五靶轨迹半径 mm（规则 Ø700）
constexpr double kSpan = 110.0;    // 对侧灯条中心距 mm（config 默认）
constexpr double kBarLen = 50.0;   // 灯条长 mm
constexpr double kBarW = 12.0;     // 灯条宽 mm

// 按针孔模型换算毫米 -> 像素
double toPx(double mm) { return kFx * (mm / 1000.0) / kDist; }

// 一个靶面：4 条灯条，切向一对 = 已激活亮，四条全亮 = 待激活
void drawTarget(cv::Mat& img, cv::Point2f c, double theta, mv::TargetState st) {
  const double half = toPx(kSpan) / 2.0;
  const float hlen = static_cast<float>(toPx(kBarLen) / 2.0);
  const int thick = std::max(1, static_cast<int>(toPx(kBarW)));
  const cv::Point2f u(static_cast<float>(std::cos(theta)), static_cast<float>(std::sin(theta)));
  const cv::Point2f t(static_cast<float>(-std::sin(theta)), static_cast<float>(std::cos(theta)));
  const cv::Scalar on(0, 0, 235), off(45, 45, 45);
  cv::circle(img, c, static_cast<int>(toPx(2 * 97.5) / 2), cv::Scalar(40, 40, 40), -1);

  for (int k = 0; k < 4; ++k) {
    const bool radial = (k % 2) == 0;                     // 0/2 径向，1/3 切向
    const cv::Point2f dir = radial ? u : t;
    const float sign = (k < 2) ? 1.f : -1.f;
    const bool lit = st == mv::TargetState::kPending ||
                     (!radial && st == mv::TargetState::kActivated);
    const cv::Point2f p = c + dir * (static_cast<float>(half) * sign);
    cv::line(img, p - dir * hlen, p + dir * hlen, lit ? on : off, thick);
  }
}

// 五靶机构：states[i] 对应第 i 个靶位；rot 为整体旋转角
cv::Mat makeWheel(const std::array<mv::TargetState, 5>& states, double rot,
                  cv::Point2f c = {640.f, 360.f}) {
  cv::Mat img(kH, kW, CV_8UC3, cv::Scalar(18, 18, 18));
  const double r = toPx(2 * kWheelR) / 2.0;
  for (int i = 0; i < 5; ++i) {
    const double th = -CV_PI / 2 + i * 2 * CV_PI / 5 + rot;
    drawTarget(img, c + cv::Point2f(static_cast<float>(r * std::cos(th)),
                                    static_cast<float>(r * std::sin(th))),
               th, states[i]);
  }
  return img;
}

void run(const char* tag, const cv::Mat& img, mv::Params& p, mv::RuneDetector& det,
         const char* expect, mv::LeadFilter* lead = nullptr) {
  const double s = p.proc_width / kW;
  cv::Mat small;
  cv::resize(img, small, cv::Size(), s, s, cv::INTER_LINEAR);
  const cv::Mat K = mv::scaledCameraMatrix(p.calib, s);
  const cv::Mat D = mv::distCoeffs(p.calib);

  const auto res = det.detect(small);
  if (!res || res->pending < 0) {
    std::printf("[%-14s] 无待激活靶 (activated=%d, targets=%d)", tag, res ? res->n_activated : 0,
                res ? int(res->targets.size()) : 0);
  } else {
    const mv::Target& t = res->targets[res->pending];
    double dist = 0, yaw = 0, pitch = 0;
    const char* src = "pix";
    if (const auto sol = mv::solvePose(t, K, D, p)) {
      const mv::Aim a = mv::aimFrom(sol->tvec, p);
      dist = a.dist;
      yaw = a.yaw * 180 / CV_PI;
      pitch = a.pitch * 180 / CV_PI;
      src = "PnP";
    } else if (const auto fb = mv::poseFromBars(t, K, p)) {
      const mv::Aim a = mv::aimFrom(*fb, p);
      dist = a.dist;
      yaw = a.yaw * 180 / CV_PI;
      pitch = a.pitch * 180 / CV_PI;
    }
    std::printf("[%-14s] %-8s bars=%d act=%d d=%.2fm yaw=%+5.1f pitch=%+5.1f %s", tag,
                mv::toString(t.state), t.bars, res->n_activated, dist, yaw, pitch, src);
    if (lead) {
      lead->push(1.0, t.center, 8);
      cv::Point2f v;
      if (lead->velocity(v)) std::printf(" v=%.1fpx/f", cv::norm(v));
    }
    det.draw(small, res, nullptr);
    cv::imwrite(std::string("selftest_") + tag + ".png", small);
  }
  std::printf("   (期望 %s)\n", expect);
}

}  // namespace

int main(int argc, char** argv) {
  std::string cfg_path = "config.yaml";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
  }
  mv::Params p;
  if (!mv::loadParams(cfg_path, p)) {
    mv::saveParams(cfg_path, p);
    std::printf("[config] 已生成默认配置 %s\n", cfg_path.c_str());
  }
  using S = mv::TargetState;
  const S P = S::kPending, A = S::kActivated, N = S::kUnselected;

  std::printf("--- 1) 阶段开始：1 待激活 + 4 未选中 → 应只报 1 个待激活靶，距离约 %.1f m\n", kDist);
  mv::RuneDetector det(p);
  run("start", makeWheel({N, N, P, N, N}, 0), p, det, "pending, d≈2.0");

  std::printf("--- 2) 命中 2 个后：2 已激活 + 1 待激活\n");
  run("progress", makeWheel({N, N, P, A, A}, 0.20), p, det, "pending, act=2");

  std::printf("--- 3) 五靶全激活：应无待激活靶\n");
  run("done", makeWheel({A, A, A, A, A}, 0.40), p, det, "无待激活");

  std::printf("--- 4) 机关旋转 36°：灯效判定不受朝向影响\n");
  run("rotated", makeWheel({N, P, N, N, N}, 0.63), p, det, "pending");

  std::printf("--- 5) 待激活靶在右侧：yaw 应为正\n");
  run("right", makeWheel({N, N, P, N, N}, 0), p, det, "yaw>0");

  std::printf("--- 6) 连续旋转 6 帧，速度应明显非零（提前量依据）\n");
  {
    mv::RuneDetector d2(p);
    mv::LeadFilter lead;
    for (int i = 0; i < 6; ++i) {
      cv::Mat f = makeWheel({N, N, P, N, N}, 0.03 * i);
      run("lead", f, p, d2, "v>0", &lead);
    }
  }

  std::printf("--- 7) 灯条粘连（模糊帧）：应能降级而不是报错\n");
  {
    mv::RuneDetector d3(p);
    cv::Mat f = makeWheel({N, N, P, N, N}, 0);
    cv::GaussianBlur(f, f, cv::Size(9, 9), 0);
    run("blurred", f, p, d3, "pending 或 无（降级）");
  }
  std::printf("done -> selftest_*.png\n");
  return 0;
}

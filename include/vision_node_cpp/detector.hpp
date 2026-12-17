// 算法接口：vision_node.cpp 只认这个头文件，内部用的是 mv:: 命名空间下的原算法。
#pragma once

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace vision {

/// 一次检测结果（像素坐标 + 云台角）。
struct Detection {
  bool found{false};      // 是否检测到待激活靶
  double u{0.0};          // 目标像素坐标（原图尺度）
  double v{0.0};
  double score{0.0};      // 灯效判定置信度

  bool has_aim{false};    // 是否解算出有效瞄准角（PnP 成功）
  double yaw{0.0};        // rad，右偏为正（含提前量）
  double pitch{0.0};      // rad，抬头为正（含弹道补偿）
  double dist{0.0};       // m

  bool safe{false};       // 是否在射界内（false 时上位机不应开火）
  bool predicted{false};  // true = 本帧是丢帧外推，不允许开火
  double yaw_rate{0.0};   // 瞄准点的角速度（rad/s，相机系右正）
  double pitch_rate{0.0}; // 瞄准点的角速度（rad/s，相机系上正）
};

class Detector {
 public:
  Detector();
  ~Detector();

  Detector(const Detector &) = delete;
  Detector & operator=(const Detector &) = delete;

  /// 首帧调用。config_file 为空则用内置默认参数。
  bool initialize(int width, int height, const std::string & config_file);

  /// 用相机内参覆盖配置里的 calib（仿真里以 /camera/camera_info 为准）。
  void setIntrinsics(double fx, double fy, double cx, double cy);

  /// 用实测弹速覆盖配置里的 aim.bullet_speed（仿真里以 /gimbal_to_vision 为准）。
  void setBulletSpeed(double mps);

  /// 每帧调用。t_sec 是图像时间戳（秒），用于动靶提前量和丢帧外推。
  Detection detect(const cv::Mat & bgr, double t_sec);

  /// 丢帧外推窗口（秒）：连续丢失不超过它就按角速度外推，保持瞄准连续。
  void setHoldWindow(double seconds);

  /// 提前量额外时间补偿（秒）：图像采集/处理/下发延迟。
  void setLeadLatency(double seconds);

  /// 调试图用的掩膜（失败时为空 Mat）。
  const cv::Mat & maskImage() const;

  /// 把算法自己的标注画到图上（PENDING / ACT / 五靶圆盘）。
  /// 用的是上一帧的检测结果，必须在 detect() 之后调用。
  void drawOverlay(cv::Mat & img) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace vision

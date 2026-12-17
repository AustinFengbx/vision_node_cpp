// =============================================================================
//  ROS 管线（不需要改）。
//
//  职责：
//    1. 订阅 /camera/image_raw 和 /camera/camera_info
//    2. 把每一帧交给 vision::Detector（内部是原 mv:: 算法）
//    3. 发布 /vision_to_gimbal：mode 0=不控制 1=只瞄 2=瞄+开火
//    4. 发布 /vision/debug_image，用 rqt_image_view 看识别效果
//
//  你的算法在 src/detector.cpp + src/legacy/ 下。
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <opencv2/imgproc.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "robomini_interfaces/msg/gimbal_to_vision.hpp"
#include "robomini_interfaces/msg/vision_to_gimbal.hpp"
#include "vision_node_cpp/detector.hpp"

class VisionNode : public rclcpp::Node
{
public:
  VisionNode()
  : Node("vision_node_cpp")
  {
    mode_ = static_cast<int>(declare_parameter<int64_t>("mode", 0));
    publish_debug_ = declare_parameter<bool>("publish_debug_image", true);
    config_file_ = declare_parameter<std::string>("config_file", "");
    yaw_sign_ = declare_parameter<double>("yaw_sign", -1.0);
    fire_enable_ = declare_parameter<bool>("fire_enable", false);
    fire_stable_frames_ =
      static_cast<int>(declare_parameter<int64_t>("fire_stable_frames", 5));
    // 回搜索位：丢目标时把云台拉回已知能看到机关的姿态，避免"看不到→不动作→永远看不到"
    // 死区：误差小于它就保持云台不动，避免在零点附近来回抖（limit cycle）
    deadband_ = declare_parameter<double>("deadband", 0.015);
    // 环路增益：cmd = base + gain * 误差。1.0 在高帧率下会振荡，0.5 稳定
    gain_ = declare_parameter<double>("gain", 0.5);
    // 短时保持：连续丢帧但没超过 hold_ms 时，沿用上次角度继续瞄（不开火）
    hold_ms_ = declare_parameter<double>("hold_ms", 200.0);
    home_enable_ = declare_parameter<bool>("home_enable", true);
    home_yaw_ = declare_parameter<double>("home_yaw", 0.174);
    home_pitch_ = declare_parameter<double>("home_pitch", 0.297);
    lost_before_home_ =
      static_cast<int>(declare_parameter<int64_t>("lost_before_home", 10));
    pitch_sign_ = declare_parameter<double>("pitch_sign", 1.0);

    // 单发模式：每次只打一发，等冷却后再打。命中后裁判会换靶，
    // 连续 3 发/秒开火会有大量球落在旧靶上被判无效，浪费弹丸额度。
    single_shot_ = declare_parameter<bool>("single_shot", true);
    shot_interval_ms_ = declare_parameter<double>("shot_interval_ms", 900.0);
    aim_tolerance_deg_ = declare_parameter<double>("aim_tolerance_deg", 1.5);
    lead_latency_ms_ = declare_parameter<double>("lead_latency_ms", 0.0);

    detector_.setLeadLatency(lead_latency_ms_ * 1e-3);   // 延迟补偿，默认 0

    auto sensor_qos = rclcpp::SensorDataQoS();

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", sensor_qos,
      std::bind(&VisionNode::onImage, this, std::placeholders::_1));
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/camera_info", sensor_qos,
      std::bind(&VisionNode::onInfo, this, std::placeholders::_1));
    gimbal_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
      "/gimbal_to_vision", 10,
      std::bind(&VisionNode::onGimbal, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>(
      "/vision_to_gimbal", 10);
    // 调试图用 reliable：rqt_image_view / rviz2 默认订阅是 reliable，
    // best-effort 的发布端会被判为 QoS 不兼容，表现为"话题在、但没画面"。
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/vision/debug_image", rclcpp::QoS(1).reliable());

    t_last_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(
      get_logger(), "vision_node_cpp 就绪: mode=%d debug=%s config='%s'",
      mode_, publish_debug_ ? "on" : "off", config_file_.c_str());
  }

private:
  // ------------------------------------------------------------------ 输入
  void onInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    if (msg->k[0] > 0.0) {
      detector_.setIntrinsics(msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
      if (!intrinsics_logged_) {
        RCLCPP_INFO(
          get_logger(), "相机内参: fx=%.2f fy=%.2f cx=%.2f cy=%.2f (%ux%u)",
          msg->k[0], msg->k[4], msg->k[2], msg->k[5], msg->width, msg->height);
        intrinsics_logged_ = true;
      }
    }
  }

  void onGimbal(const robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg)
  {
    cur_yaw_ = msg->yaw;
    cur_pitch_ = msg->pitch;
    cur_yaw_vel_ = msg->yaw_vel;
    cur_pitch_vel_ = msg->pitch_vel;
    // 低通后的云台角速度，用作动靶提前量的目标角速度估计
    filt_yaw_vel_ = 0.95 * filt_yaw_vel_ + 0.05 * cur_yaw_vel_;
    filt_pitch_vel_ = 0.95 * filt_pitch_vel_ + 0.05 * cur_pitch_vel_;
    have_gimbal_state_ = true;
    if (msg->bullet_speed > 0.0) {
      bullet_speed_ = msg->bullet_speed;
      detector_.setBulletSpeed(msg->bullet_speed);   // 弹道补偿跟着实际弹速走
    }
  }

  // ------------------------------------------------------------------ 主循环
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败: %s", e.what());
      return;
    }

    if (!initialized_) {
      if (!detector_.initialize(cv_ptr->image.cols, cv_ptr->image.rows, config_file_)) {
        RCLCPP_ERROR(get_logger(), "Detector 初始化失败，检查 config_file");
        return;
      }
      initialized_ = true;
      RCLCPP_INFO(
        get_logger(), "Detector 初始化完成: %dx%d",
        cv_ptr->image.cols, cv_ptr->image.rows);
    }

    const double t_sec = rclcpp::Time(msg->header.stamp).seconds();
    const vision::Detection det = detector_.detect(cv_ptr->image, t_sec);

    robomini_interfaces::msg::VisionToGimbal cmd;
    if (det.has_aim && det.safe) {
      // 算法给的是"相对光轴"的角度；仿真/电控要的是绝对关节角，按当前云台角做闭环。
      const double base_yaw = have_gimbal_state_ ? cur_yaw_ : 0.0;
      const double base_pitch = have_gimbal_state_ ? cur_pitch_ : 0.0;
      // 开火门控：连续稳定 fire_stable_frames 帧、且显式允许开火，才发 mode=2。
      // 稳定 = 角度残差在 aim_tolerance 内、且不是外推帧。
      lost_frames_ = 0;
      const double residual = std::max(std::fabs(det.yaw), std::fabs(det.pitch));
      const double tol_rad = aim_tolerance_deg_ * CV_PI / 180.0;
      if (!det.predicted && residual <= tol_rad) {
        ++stable_frames_;
      } else {
        stable_frames_ = 0;
      }

      uint8_t m = (mode_ >= 1) ? 1 : 0;
      if (mode_ >= 2 && fire_enable_ && stable_frames_ >= fire_stable_frames_) {
        bool allow = true;
        if (single_shot_) {
          // 单发：距上一发不足冷却时间就不打，避免命中换靶后仍在打旧靶
          const double since_s = have_shot_t_ ? (t_sec - last_shot_t_) : 1e9;
          allow = since_s >= shot_interval_ms_ * 1e-3;
        }
        if (allow) {
          m = 2;
          if (single_shot_) {
            last_shot_t_ = t_sec;
            have_shot_t_ = true;
            stable_frames_ = 0;   // 打完后重新稳定才允许下一发
          }
        }
      }
      if (det.predicted) {
        m = (mode_ >= 1) ? 1 : 0;
      }
      cmd.mode = m;
      const double dyaw = std::fabs(det.yaw) < deadband_ ? 0.0 : gain_ * yaw_sign_ * det.yaw;
      const double dpitch = std::fabs(det.pitch) < deadband_ ? 0.0 : gain_ * pitch_sign_ * det.pitch;
      // 动靶提前量：用低通后的云台角速度（≈目标视线角速度）把瞄准点提前
      double lead_joint_yaw = 0.0, lead_joint_pitch = 0.0;
      if (!det.predicted &&
          std::fabs(det.yaw) < 6.0 * CV_PI / 180.0 &&
          std::fabs(det.pitch) < 6.0 * CV_PI / 180.0)
      {
        const double lag_time = 1.0 / (12.0 * std::max(0.05, gain_));
        const double tf = det.dist / std::max(0.5, bullet_speed_) + lag_time +
          lead_latency_ms_ * 1e-3;
        lead_joint_yaw = filt_yaw_vel_ * tf;
        lead_joint_pitch = filt_pitch_vel_ * tf;
      }
      cmd.yaw = base_yaw + yaw_sign_ * det.yaw + lead_joint_yaw;
      cmd.pitch = base_pitch + pitch_sign_ * det.pitch + lead_joint_pitch;
      cmd.yaw_vel = 0.0;
      cmd.pitch_vel = 0.0;

      last_dyaw_ = det.yaw;
      last_dpitch_ = det.pitch;
      last_yaw_rate_ = det.yaw_rate;
      last_pitch_rate_ = det.pitch_rate;
      last_yaw_ = cmd.yaw;
      last_pitch_ = cmd.pitch;
      last_tp_ = std::chrono::steady_clock::now();
      has_last_ = true;
      ++aim_ok_;
    } else {
      stable_frames_ = 0;
      cmd.mode = 0;   // 没目标 / 射界外：不控制

      // 短时保持：刚丢 1~2 帧不算丢，沿用上次角度继续瞄（只瞄不开火）
      const double since_ms = has_last_
        ? 1000.0 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_tp_).count()
        : 1e9;
      const bool holding = mode_ >= 1 && has_last_ && since_ms < hold_ms_;
      if (holding) {
        cmd.mode = 1;
        cmd.yaw = last_yaw_;
        cmd.pitch = last_pitch_;
        ++aim_ok_;
        ++lost_frames_;
      } else if (mode_ >= 1 && home_enable_) {
        ++lost_frames_;
        if (lost_frames_ >= lost_before_home_) {
          // 连续丢帧 → 回搜索位重新捕获（只控云台，不开火）
          cmd.mode = 1;
          cmd.yaw = home_yaw_;
          cmd.pitch = home_pitch_;
        }
      }
    }
    cmd_pub_->publish(cmd);

    if (publish_debug_) {
      publishDebug(*cv_ptr, det);
    }

    ++frames_;
    if (det.found) {
      ++found_;
    }
    reportStats();
  }

  // ------------------------------------------------------------------ 调试图
  void publishDebug(const cv_bridge::CvImage & src, const vision::Detection & det)
  {
    cv::Mat dbg = src.image.clone();

    // 算法自带的标注：PENDING（绿）/ ACT（橙）/ 五靶圆盘 / NO TARGET
    detector_.drawOverlay(dbg);

    if (det.found) {
      // 底部：所需转角（相对当前朝向）+ 距离
      cv::putText(
        dbg, cv::format("dYaw%+.1f dPitch%+.1f  d%.2fm  abs(%+.1f,%+.1f)",
                        det.yaw * 180.0 / CV_PI, det.pitch * 180.0 / CV_PI, det.dist,
                        (cur_yaw_ + yaw_sign_ * det.yaw) * 180.0 / CV_PI,
                        (cur_pitch_ + pitch_sign_ * det.pitch) * 180.0 / CV_PI),
        cv::Point(10, dbg.rows - 45), cv::FONT_HERSHEY_SIMPLEX, 0.55,
        cv::Scalar(0, 255, 255), 2);
      if (!det.safe) {
        cv::putText(
          dbg, "OUT OF FIRE LIMIT", cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 0.8,
          cv::Scalar(0, 0, 255), 2);
      }
    }

    cv_bridge::CvImage out(src.header, "bgr8", dbg);
    debug_pub_->publish(*out.toImageMsg());
  }

  // ------------------------------------------------------------------ 统计
  void reportStats()
  {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - t_last_).count();
    if (dt < 1.0) {
      return;
    }
    RCLCPP_INFO(
      get_logger(),
      "fps=%5.1f  found=%4.1f%%  aim=%4.1f%%  dYaw=%+.1f dPitch=%+.1f deg  "
      "imgRate=%+.1f qdot=%+.1f deg/s  frames=%ld",
      frames_ / dt, 100.0 * static_cast<double>(found_) / std::max(1L, frames_),
      100.0 * static_cast<double>(aim_ok_) / std::max(1L, frames_),
      last_dyaw_ * 180.0 / CV_PI, last_dpitch_ * 180.0 / CV_PI,
      last_yaw_rate_ * 180.0 / CV_PI, cur_yaw_vel_ * 180.0 / CV_PI, frames_);
    frames_ = 0;
    found_ = 0;
    aim_ok_ = 0;
    t_last_ = now;
  }

  // ------------------------------------------------------------------ 成员
  vision::Detector detector_;
  bool initialized_{false};
  bool intrinsics_logged_{false};

  double bullet_speed_{12.0};
  double cur_yaw_{0.0};
  double cur_pitch_{0.0};
  double cur_yaw_vel_{0.0};
  double cur_pitch_vel_{0.0};
  double filt_yaw_vel_{0.0};
  double filt_pitch_vel_{0.0};
  bool have_gimbal_state_{false};
  double yaw_sign_{1.0};
  double pitch_sign_{1.0};

  int mode_{0};
  bool publish_debug_{true};
  std::string config_file_;

  long frames_{0};
  long found_{0};
  long aim_ok_{0};
  int stable_frames_{0};
  bool fire_enable_{false};
  bool single_shot_{true};
  double shot_interval_ms_{900.0};
  double aim_tolerance_deg_{1.5};
  double lead_latency_ms_{0.0};
  double last_shot_t_{0.0};
  bool have_shot_t_{false};
  double deadband_{0.015};
  double gain_{0.5};
  double hold_ms_{200.0};
  double last_dyaw_{0.0};
  double last_dpitch_{0.0};
  double last_yaw_rate_{0.0};
  double last_pitch_rate_{0.0};
  double last_yaw_{0.0};
  double last_pitch_{0.0};
  bool has_last_{false};
  std::chrono::steady_clock::time_point last_tp_{};
  bool home_enable_{true};
  double home_yaw_{0.174};
  double home_pitch_{0.297};
  int lost_before_home_{10};
  int lost_frames_{0};
  int fire_stable_frames_{5};
  std::chrono::steady_clock::time_point t_last_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisionNode>());
  rclcpp::shutdown();
  return 0;
}

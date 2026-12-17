// snap —— 从 ROS 2 图像话题抓一帧存成 PNG（C++ 版，替代 rqt_image_view / save_frame.py）
//
// 用法：
//   ros2 run vision_node_cpp snap --ros-args -p topic:=/vision/debug_image -p out:=snap.png
//   ros2 run vision_node_cpp snap --ros-args -p topic:=/camera/image_raw -p out:=raw.png
//
// 参数：
//   topic   图像话题，默认 /vision/debug_image
//   out     输出文件名，默认 snap.png
//   every   每 N 帧存一张（1=只存第一张就退出），默认 1
//   timeout 等多久没图就放弃（秒），默认 10

#include <chrono>
#include <memory>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class Snap : public rclcpp::Node
{
public:
  Snap()
  : Node("snap")
  {
    topic_ = declare_parameter<std::string>("topic", "/vision/debug_image");
    out_ = declare_parameter<std::string>("out", "snap.png");
    every_ = static_cast<int>(declare_parameter<int64_t>("every", 1));
    timeout_ = declare_parameter<double>("timeout", 10.0);

    // 用 best effort 订阅：可靠/尽力两种发布端都能收
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    sub_ = create_subscription<sensor_msgs::msg::Image>(
      topic_, qos,
      std::bind(&Snap::onImage, this, std::placeholders::_1));

    deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() {
        if (std::chrono::steady_clock::now() > deadline_) {
          RCLCPP_ERROR(
            get_logger(), "%s 在 %.0f 秒内没有收到图像", topic_.c_str(), timeout_);
          rclcpp::shutdown();
        }
      });

    RCLCPP_INFO(get_logger(), "等待 %s …", topic_.c_str());
  }

private:
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    ++frames_;
    if (every_ > 1 && (frames_ % every_) != 0) {
      return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge: %s", e.what());
      return;
    }

    if (!cv::imwrite(out_, cv_ptr->image)) {
      RCLCPP_ERROR(get_logger(), "写文件失败: %s", out_.c_str());
      return;
    }

    RCLCPP_INFO(
      get_logger(), "已保存 %s  (%dx%d, 第 %ld 帧)",
      out_.c_str(), cv_ptr->image.cols, cv_ptr->image.rows, frames_);

    if (every_ <= 1) {
      rclcpp::shutdown();
    }
  }

  std::string topic_;
  std::string out_;
  int every_{1};
  double timeout_{10.0};
  long frames_{0};
  std::chrono::steady_clock::time_point deadline_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Snap>());
  rclcpp::shutdown();
  return 0;
}

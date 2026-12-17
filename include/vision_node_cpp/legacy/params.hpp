// 参数总表：字段名即配置键的末段（键 = 分组名 + "." + 字段名）。
// 取值依据《ROBOMINI 2027 机甲杯规则手册 V1.0》4.5 / 5.5.4 / 5.5.2。
#pragma once

#include <string>

namespace mv {

// ---------------- 相机 ----------------
struct CamParams {
  float index = 0;        // /dev/videoN 的 N
  float width = 1280;     // 采集分辨率
  float height = 720;
  float fps = 120;
  float exposure = -6;    // V4L2 手动曝光：越小越暗
  float gain = 0;
};

// ---------------- 颜色阈值 ----------------
struct ColorParams {
  std::string mode = "both";   // red | blue | both
  float red_h_lo1 = 0, red_h_hi1 = 10;
  float red_h_lo2 = 170, red_h_hi2 = 180;
  float s_min = 120, v_min = 100;   // 饱和度/亮度下限，压掉未点亮的暗灯条
  float blue_h_lo = 100, blue_h_hi = 140;
  float blur = 0;         // 高斯核，0=不糊（糊了会把 4 条灯条粘成一块）
  float open_k = 1;       // 开运算，1=不做（灯条只有 1~2 px 厚，开了会被吃掉）
  float close_k = 1;      // 闭运算，1=不做（避免把相邻灯条连起来）
};

// ---------------- 灯条候选（4 条灯条各自一个亮块） ----------------
struct BarParams {
  float min_area = 8;      // 像素面积下限（检测分辨率下）
  float max_area = 3000;   // 上限；4 条粘一起时会超，靠它报错而不是误判
  float min_aspect = 1.4f; // 长宽比，灯条是小的细长条
  float min_fill = 0.35f;  // 面积/外接矩形
};

// ---------------- 靶面与机构 ----------------
struct TargetParams {
  float cluster_link = 2.5f;      // 聚类连接距离 = k × 灯条最近邻距离中位数
  float pending_bars = 4;         // 待激活：上下左右 4 条全亮
  float activated_bars = 2;       // 已激活：仅两侧 2 条亮
  float opposite_tol_deg = 35;    // 判"两侧亮"的共线容差
  float disc_radius_mm = 97.5f;   // 靶面圆盘 Ø195（规则图 4-9）
  float wheel_radius_mm = 350;    // 五靶中心轨迹 Ø700（规则 4.5）
  float bar_span_mm = 110;        // 对侧灯条中心距，测距标定用
  float min_conf = 0.5f;          // 低于它判 unknown
};

// ---------------- 位姿 ----------------
struct PoseParams {
  float dist_min = 0.8f;     // 合理距离下限(m)，超出丢解
  float dist_max = 6.0f;     // 射距约 1.95 m（规则 4.5）
  float reproj_max_px = 10;  // 重投影误差上限
  float refine = 1;          // 1=LM 精修
};

// ---------------- 瞄准 ----------------
struct AimParams {
  float cam_pitch_deg = 0;   // 相机相对云台抬头角（正=抬头）
  float cam_yaw_deg = 0;     // 相机相对云台右偏角
  float cam_roll_deg = 0;
  float cam_x_m = 0;         // 相机相对云台原点平移(m)
  float cam_y_m = 0;
  float cam_z_m = 0;
  float muzzle_x_m = 0;      // 枪口相对云台原点平移(m)
  float muzzle_y_m = 0.075;
  float muzzle_z_m = 0.059;
  float bullet_speed = 22;   // 乒乓球实测弹速 m/s，0=不做补偿
  float gravity = 9.8f;
  float lead_enable = 0;     // 1=算法内部图像位移提前量；动靶提前量由节点用云台角速度计算
  float lead_frames = 8;     // 速度拟合窗口帧数
  float lead_max_mps = 2.5f; // 提前量速度门限，超了认为跟踪串靶，置零
  // 射界限制（制作规范 5：不得向人员/观众区/裁判区/场外发射）
  float yaw_min_deg = -30;   // 左限，相对云台零位
  float yaw_max_deg = 30;    // 右限
  float pitch_min_deg = -20; // 下限
  float pitch_max_deg = 28;  // 上限
};

// ---------------- 内参 ----------------
struct CalibParams {
  float fx = 700, fy = 700, cx = 640, cy = 360;
  float k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
};

// ---------------- 输出 ----------------
struct BridgeParams {
  std::string mode = "print";       // print | udp | none
  std::string udp_host = "127.0.0.1";
  float udp_port = 9000;
  float watchdog_ms = 500;          // 无新帧超过它即报 stale（制作规范 5：失控 0.5 s 内断电）
};

struct DisplayParams {
  float show_mask = 0;
  float show_debug = 1;
  float win_w = 960;
};

struct Params {
  float proc_width = 640;   // 检测分辨率，位姿同一尺度（内参自动缩放）
  CamParams cam;
  ColorParams color;
  BarParams bar;
  TargetParams target;
  PoseParams pose;
  AimParams aim;
  CalibParams calib;
  BridgeParams bridge;
  DisplayParams display;
};

}  // namespace mv

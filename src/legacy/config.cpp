#include "config.hpp"

#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

namespace mv {
namespace {

std::string trim(std::string s) {
  const char* ws = " \t\r\n";
  const auto b = s.find_first_not_of(ws);
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(ws);
  return s.substr(b, e - b + 1);
}

}  // namespace

std::vector<ParamSpec> paramSpecs(Params& p) {
  return {
      // ---- proc ----
      {"proc.width", &p.proc_width, "检测分辨率宽度，越小越快", 320, 1280, 32},

      // ---- 相机 ----
      {"cam.index", &p.cam.index, "相机编号 /dev/videoN", 0, 8, 1},
      {"cam.width", &p.cam.width, "采集宽度", 320, 1920, 32},
      {"cam.height", &p.cam.height, "采集高度", 240, 1080, 32},
      {"cam.fps", &p.cam.fps, "目标帧率", 30, 240, 5},
      {"cam.exposure", &p.cam.exposure, "曝光，越小越暗（-1 自动）", -13, 100, 1},
      {"cam.gain", &p.cam.gain, "模拟增益", 0, 100, 1},

      // ---- 颜色 ----
      {"color.red_h_lo1", &p.color.red_h_lo1, "红方灯色低段 H 下界", 0, 180, 1},
      {"color.red_h_hi1", &p.color.red_h_hi1, "红方灯色低段 H 上界", 0, 180, 1},
      {"color.red_h_lo2", &p.color.red_h_lo2, "红方灯色高段 H 下界", 0, 180, 1},
      {"color.red_h_hi2", &p.color.red_h_hi2, "红方灯色高段 H 上界", 0, 180, 1},
      {"color.s_min", &p.color.s_min, "饱和下限，压灰白背景", 0, 255, 1},
      {"color.v_min", &p.color.v_min, "亮度下限；别太低，否则暗灯条也算亮", 0, 255, 1},
      {"color.blue_h_lo", &p.color.blue_h_lo, "蓝方灯色 H 下界", 0, 180, 1},
      {"color.blue_h_hi", &p.color.blue_h_hi, "蓝方灯色 H 上界", 0, 180, 1},
      {"color.blur", &p.color.blur, "高斯半径，0=不糊", 0, 6, 1},
      {"color.open_k", &p.color.open_k, "开运算核，去噪点", 1, 9, 2},
      {"color.close_k", &p.color.close_k, "闭运算核，1=不做（防连条）", 1, 9, 2},

      // ---- 灯条 ----
      {"bar.min_area", &p.bar.min_area, "灯条最小面积", 5, 800, 5},
      {"bar.max_area", &p.bar.max_area, "灯条最大面积（防多灯条粘连）", 200, 12000, 200},
      {"bar.min_aspect", &p.bar.min_aspect, "长宽比下限", 1.0f, 6.0f, 0.1f},
      {"bar.min_fill", &p.bar.min_fill, "填充度下限", 0.1f, 1.0f, 0.02f},

      // ---- 靶面 ----
      {"target.cluster_link", &p.target.cluster_link, "聚类连接系数×最近邻距离中位数", 1.05f, 3.0f, 0.05f},
      {"target.pending_bars", &p.target.pending_bars, "待激活灯条数（4 条全亮）", 3, 6, 1},
      {"target.activated_bars", &p.target.activated_bars, "已激活灯条数（仅两侧 2 条）", 1, 3, 1},
      {"target.opposite_tol_deg", &p.target.opposite_tol_deg, "两侧亮共线容差(deg)", 5, 90, 5},
      {"target.disc_radius_mm", &p.target.disc_radius_mm, "靶面半径 Ø195/2", 20, 300, 2.5f},
      {"target.wheel_radius_mm", &p.target.wheel_radius_mm, "五靶轨迹半径 Ø700/2", 100, 800, 5},
      {"target.bar_span_mm", &p.target.bar_span_mm, "对侧灯条中心距，测距标定用", 20, 400, 2},
      {"target.min_conf", &p.target.min_conf, "灯效判定置信下限", 0, 1, 0.05f},

      // ---- 位姿 ----
      {"pose.dist_min", &p.pose.dist_min, "距离下限(m)", 0.3f, 5.0f, 0.1f},
      {"pose.dist_max", &p.pose.dist_max, "距离上限(m)", 1.0f, 20.0f, 0.5f},
      {"pose.reproj_max_px", &p.pose.reproj_max_px, "重投影误差上限(px)", 1, 40, 1},
      {"pose.refine", &p.pose.refine, "1=LM 精修", 0, 1, 1},

      // ---- 瞄准 ----
      {"aim.cam_pitch_deg", &p.aim.cam_pitch_deg, "相机相对云台抬头角", -45, 45, 1},
      {"aim.cam_yaw_deg", &p.aim.cam_yaw_deg, "相机相对云台右偏角", -45, 45, 1},
      {"aim.cam_roll_deg", &p.aim.cam_roll_deg, "相机滚转", -30, 30, 1},
      {"aim.cam_x_m", &p.aim.cam_x_m, "相机平移 X(m)", -0.5f, 0.5f, 0.01f},
      {"aim.cam_y_m", &p.aim.cam_y_m, "相机平移 Y(m)", -0.5f, 0.5f, 0.01f},
      {"aim.cam_z_m", &p.aim.cam_z_m, "相机平移 Z(m)", -0.5f, 0.5f, 0.01f},
      {"aim.muzzle_x_m", &p.aim.muzzle_x_m, "枪口平移 X(m)", -0.5f, 0.5f, 0.01f},
      {"aim.muzzle_y_m", &p.aim.muzzle_y_m, "枪口平移 Y(m)，枪口低于相机取负", -0.5f, 0.5f, 0.01f},
      {"aim.muzzle_z_m", &p.aim.muzzle_z_m, "枪口平移 Z(m)", -0.5f, 0.5f, 0.01f},
      {"aim.bullet_speed", &p.aim.bullet_speed, "实测弹速(m/s)，0=不补偿", 0, 60, 1},
      {"aim.gravity", &p.aim.gravity, "重力加速度", 0, 20, 0.1f},
      {"aim.lead_enable", &p.aim.lead_enable, "1=动靶提前量", 0, 1, 1},
      {"aim.lead_frames", &p.aim.lead_frames, "速度拟合窗口帧数", 3, 20, 1},
      {"aim.lead_max_mps", &p.aim.lead_max_mps, "提前量速度门限(m/s)", 0.2f, 6.0f, 0.1f},
      {"aim.yaw_min_deg", &p.aim.yaw_min_deg, "射界左限(deg)", -90, 0, 2},
      {"aim.yaw_max_deg", &p.aim.yaw_max_deg, "射界右限(deg)", 0, 90, 2},
      {"aim.pitch_min_deg", &p.aim.pitch_min_deg, "射界下限(deg)", -45, 10, 1},
      {"aim.pitch_max_deg", &p.aim.pitch_max_deg, "射界上限(deg)", 0, 60, 1},

      // ---- 内参 ----
      {"calib.fx", &p.calib.fx, "内参 fx", 100, 4000, 1},
      {"calib.fy", &p.calib.fy, "内参 fy", 100, 4000, 1},
      {"calib.cx", &p.calib.cx, "主点 cx", 0, 4000, 1},
      {"calib.cy", &p.calib.cy, "主点 cy", 0, 4000, 1},
      {"calib.k1", &p.calib.k1, "径向畸变 k1", -1, 1, 0.01f},
      {"calib.k2", &p.calib.k2, "径向畸变 k2", -1, 1, 0.01f},
      {"calib.p1", &p.calib.p1, "切向畸变 p1", -1, 1, 0.01f},
      {"calib.p2", &p.calib.p2, "切向畸变 p2", -1, 1, 0.01f},
      {"calib.k3", &p.calib.k3, "径向畸变 k3", -1, 1, 0.01f},

      // ---- 输出 ----
      {"bridge.udp_port", &p.bridge.udp_port, "UDP 目标端口", 1000, 65535, 1},
      {"bridge.watchdog_ms", &p.bridge.watchdog_ms, "无新帧多久报 stale(ms)", 100, 2000, 50},

      // ---- 显示 ----
      {"display.show_mask", &p.display.show_mask, "1=显示掩膜窗", 0, 1, 1},
      {"display.show_debug", &p.display.show_debug, "1=显示判据数值", 0, 1, 1},
      {"display.win_w", &p.display.win_w, "显示窗宽度", 320, 1920, 32},
  };
}

bool loadParams(const std::string& path, Params& p) {
  std::ifstream in(path);
  if (!in) return false;

  std::map<std::string, std::string> kv;
  std::string line;
  while (std::getline(in, line)) {
    const auto h = line.find('#');
    if (h != std::string::npos) line.resize(h);
    line = trim(line);
    if (line.empty()) continue;
    const auto c = line.find(':');
    if (c == std::string::npos) continue;
    kv[trim(line.substr(0, c))] = trim(line.substr(c + 1));
  }

  for (auto& s : paramSpecs(p)) {
    auto it = kv.find(s.key);
    if (it == kv.end()) continue;
    try {
      *s.value = std::stof(it->second);
    } catch (...) {
      std::cerr << "[config] 数值非法，忽略 " << s.key << " = " << it->second << "\n";
    }
    kv.erase(it);
  }

  auto takeStr = [&kv](const char* key, std::string& dst) {
    auto it = kv.find(key);
    if (it != kv.end()) {
      dst = it->second;
      kv.erase(it);
    }
  };
  takeStr("color.mode", p.color.mode);
  takeStr("bridge.mode", p.bridge.mode);
  takeStr("bridge.udp_host", p.bridge.udp_host);

  for (const auto& left : kv)
    std::cerr << "[config] 未知键，已忽略: " << left.first << "\n";
  return true;
}

void saveParams(const std::string& path, Params& p) {
  std::ofstream out(path);
  if (!out) {
    std::cerr << "[config] 无法写入 " << path << "\n";
    return;
  }
  out << "# 机甲杯视觉参数表：由 vision_tune / vision_main 生成，注释随代码同步升级。\n"
      << "# 手工改也生效：重新运行程序即读取本文件。\n";
  std::string group;
  for (const auto& s : paramSpecs(p)) {
    std::string key(s.key);
    const std::string g = key.substr(0, key.find('.'));
    if (g != group) {
      group = g;
      out << "\n# ---------- " << g << " ----------\n";
    }
    std::ostringstream v;
    v << *s.value;
    out << key << ": " << v.str() << "  # " << s.help << "\n";
  }
  out << "\n# ---------- 字符串项 ----------\n"
      << "color.mode: " << p.color.mode << "  # red | blue | both\n"
      << "bridge.mode: " << p.bridge.mode << "  # print | udp | none\n"
      << "bridge.udp_host: " << p.bridge.udp_host << "  # 目标 IP\n";
}

}  // namespace mv

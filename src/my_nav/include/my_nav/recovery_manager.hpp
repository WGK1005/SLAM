#pragma once

#include <cstddef>
#include <deque>

#include "my_nav/grid_map.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// 四级自救脱困阶段（按动作代价由轻到重依次升级）
enum class RecoveryLevel : uint8_t {
  NONE = 0,            ///< 正常导航，未在脱困
  CLEAR_AND_WAIT = 1,  ///< Level 1：清除局部鬼影残余 + 原地静止积帧重扫
  ESDF_ESCAPE = 2,     ///< Level 2：沿 Signed ESDF 正梯度低速挪回自由区
  BACKTRACK = 3,       ///< Level 3：沿刚才走过的安全面包屑原路直退
  SPIN_RESCAN = 4      ///< Level 4：小幅原地旋转重扫盲区（窄桥/轮胎禁止）
};

/// 自救脱困配置（可由 StageManager 按关卡安全白名单动态切换）
struct RecoveryConfig {
  bool enabled = true;

  // --- 分关卡动作白名单（保命红线）---
  bool allow_esdf_escape = true;      ///< 是否允许侧向/法向 ESDF 推离（单木桥关）
  bool allow_backtrack = true;        ///< 是否允许沿安全面包屑直退
  bool allow_spin = false;            ///< 是否允许原地转圈重扫（单木桥/轮胎阵关）
  bool enable_stuck_detector = true;  ///< 是否开启物理卡腿停滞检测（跳跃期间关）

  // --- 物理卡腿（进度停滞）判定参数 ---
  double stuck_timeout_s = 2.0;       ///< 持续发速度但几乎无进展的触发时长（秒）
  double stuck_min_cmd_speed = 0.12;  ///< 触发计时的最小指令线速度（m/s）
  double stuck_min_progress_m = 0.05; ///< 判定“有前进”的最小位移（米）
  double stuck_min_yaw_rad = 0.10;    ///< 判定“有转向”的最小转角（弧度）

  // --- 各级脱困执行参数 ---
  double wait_rescan_s = 0.30;            ///< Level 1 静止积帧等待时长（秒）
  double escape_speed = 0.18;             ///< Level 2/3 脱困低速（m/s）
  double escape_clearance_margin = 0.05;  ///< ESDF 推离超出 robot_radius 的安全余量
  double escape_timeout_s = 2.5;          ///< Level 2 单次最长推离时间（秒）
  double backtrack_dist = 0.35;           ///< Level 3 面包屑单次回溯目标距离（米）
  double spin_speed = 0.50;               ///< Level 4 旋转重扫角速度（rad/s）
  double spin_duration_s = 1.5;           ///< Level 4 旋转持续时间（秒）

  // --- 安全面包屑与重试上限 ---
  double breadcrumb_step = 0.10;     ///< 记录历史安全点的最小间隔（米）
  std::size_t max_breadcrumbs = 20;  ///< 最多保留约 2.0m 历史安全轨迹
  int max_retries = 3;               ///< 最多升级重试轮数，耗尽后报 FAILED
};

/// 单周期脱困动作输出（交给 NavEngine 与下游运控执行）
struct RecoveryAction {
  VelocityCmd cmd{};                    ///< 本周期输出给底盘的脱困速度
  bool request_clear_prior = false;     ///< 请求还原静态先验底图（清局部噪点）
  bool request_replan = false;          ///< 请求立刻重新全局规划
  bool request_high_step_gait = false;  ///< 提示运控抬高步态脱钩（物理卡腿时置 true）
  bool exhausted = false;               ///< 所有可用级别已耗尽，应转入 FAILED
};

/**
 * @brief 轻量级四级自救脱困管理器（纯 C++17）
 *
 * 融合四类自救长处：
 *   1. 物理卡腿进度停滞检测（足式本体/里程计）；
 *   2. 清先验鬼影 + 静止积帧（Nav2 轻量分级思想）；
 *   3. Signed ESDF 梯度挪出膨胀区（零额外算力）；
 *   4. 安全历史面包屑原路直退（单木桥/轮胎阵保命核心）。
 */
class RecoveryManager {
 public:
  explicit RecoveryManager(const RecoveryConfig& cfg = RecoveryConfig{})
      : cfg_(cfg) {}

  void setConfig(const RecoveryConfig& cfg) { cfg_ = cfg; }
  const RecoveryConfig& config() const { return cfg_; }

  /// 重置脱困状态与停滞计时（可选择是否清空历史安全面包屑）
  void reset(bool clear_breadcrumbs = false);

  /// 正常行驶期间调用：若当前位姿绝对安全且移动足够距离，记录安全面包屑
  void recordSafePose(const Pose2D& pose, const GridMap& map,
                      double robot_radius);

  /// 正常行驶期间调用：检测“持续发了速度但几乎原地不动”的物理卡腿现象
  bool checkProgressStuck(const Pose2D& pose, const VelocityCmd& cmd,
                          double dt);

  /// 启动自救流程：按当前关卡白名单挑选最轻的可用脱困级别
  void start(const Pose2D& pose, const GridMap& map, double robot_radius,
             bool physical_stuck);

  /// 脱困状态每周期步进，返回速度指令与清图/重规划请求
  RecoveryAction step(const Pose2D& pose, const GridMap& map,
                      double robot_radius, double dt, bool omni_mode);

  RecoveryLevel level() const { return level_; }
  bool active() const { return level_ != RecoveryLevel::NONE; }
  bool physicalStuckFlag() const { return physical_stuck_; }
  std::size_t breadcrumbCount() const { return breadcrumbs_.size(); }

 private:
  /// 将世界坐标系逃逸速度矢量转换为机器人本体坐标速度 (vx, vy, wz)
  static VelocityCmd worldVelToBodyCmd(double vx_w, double vy_w, double yaw,
                                       double speed, bool omni_mode);

  /// 切换到下一级可用脱困策略；全部耗尽返回 false
  bool advanceLevel(const Pose2D& pose, const GridMap& map,
                    double robot_radius);

  /// 选取距离当前位姿约 backtrack_dist 处的历史安全锚点
  bool pickBacktrackTarget(const Pose2D& pose, Pose2D& target_out) const;

  RecoveryConfig cfg_;
  RecoveryLevel level_ = RecoveryLevel::NONE;
  int retry_count_ = 0;
  double level_elapsed_s_ = 0.0;
  bool clear_sent_ = false;
  bool physical_stuck_ = false;

  // 物理卡腿停滞滑窗状态
  bool has_progress_anchor_ = false;
  Pose2D progress_anchor_{};
  double stuck_timer_s_ = 0.0;

  // 历史安全位姿面包屑（队列尾部为最近经过的安全点）
  std::deque<Pose2D> breadcrumbs_;
  Pose2D backtrack_target_{};
};

}  // namespace my_nav

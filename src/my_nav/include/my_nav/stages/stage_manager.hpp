#pragma once

#include <vector>

#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

/**
 * @brief 分关卡模式调度器：根据场地坐标区域或手动指定模式，统一切换 NavEngine 参数并输出运控步态提示
 */
class StageManager {
 public:
  explicit StageManager(const NavConfig& base_cfg = NavConfig{},
                        StageMode default_mode = StageMode::FLAT_TRANSIT);

  void setBaseConfig(const NavConfig& base_cfg);
  const NavConfig& baseConfig() const { return base_cfg_; }

  void clearZones();
  void addZone(const StageZone& zone);
  const std::vector<StageZone>& zones() const { return zones_; }

  /// 查询机器人当前坐标所属关卡模式（不在任何已注册区域内时返回 default_mode_）
  StageMode detectModeAt(const Pose2D& pose) const;

  /// 手动切换并下发指定模式到 NavEngine；发生切换（或首次应用）返回 true
  bool applyMode(StageMode mode, NavEngine& engine);

  /// 根据当前位姿自动检测并切换关卡模式；可选输出 mode_changed 标志
  const StageProfile& updateForPose(const Pose2D& pose, NavEngine& engine,
                                    bool* mode_changed = nullptr);

  /// 在矩形关卡区域的两条长边外侧写入虚拟占据挡墙，强制规划器从短边进出（轮胎阵/砖木坑/单木桥）
  static void applyZoneSideWalls(const StageZone& zone, GridMap& map,
                                 double wall_thickness = 0.06,
                                 bool recompute_esdf = true);

  StageMode currentMode() const { return current_mode_; }
  const StageProfile& currentProfile() const { return current_profile_; }

 private:
  NavConfig base_cfg_;
  StageMode default_mode_ = StageMode::FLAT_TRANSIT;
  StageMode current_mode_ = StageMode::FLAT_TRANSIT;
  StageProfile current_profile_;
  bool initialized_ = false;
  std::vector<StageZone> zones_;
};

}  // namespace my_nav

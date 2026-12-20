#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

StageProfile makeLowFrameProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::LOW_FRAME;
  p.name = "LowFrame";
  p.nav_config = base;
  // 规则：限高框架内高 290mm、内宽 800mm；通知运控切蹲姿低速穿过
  p.nav_config.planner.robot_radius = 0.22f;
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.22;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.12;
  p.nav_config.mppi.max_vx = 0.40;
  p.nav_config.mppi.max_vy = 0.12;
  p.gait_hint = LocomotionGaitHint::CROUCH;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.35;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeHighWallProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::HIGH_WALL;
  p.name = "HighWall";
  p.nav_config = base;
  // 规则：高墙 300mm；保持高墙为致命边界用于起跳前正对对齐，到达前缘后触发攀爬/跃过技能
  p.nav_config.planner.robot_radius = 0.22f;
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_max = 0.20f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.22;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.12;
  p.nav_config.mppi.max_vx = 0.35;
  // 起跳前对准停顿不误判为物理卡腿
  p.nav_config.recovery.enable_stuck_detector = false;
  p.gait_hint = LocomotionGaitHint::CLIMB_WALL;
  p.requires_special_skill = true;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.30;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeGapJumpProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::GAP_JUMP;
  p.name = "GapJump";
  p.nav_config = base;
  // 规则：沟壑宽度 360mm（两 360mm 高平台间断崖）；保持断崖边界用于对齐，随后切跳跃技能
  p.nav_config.planner.robot_radius = 0.20f;
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_max = 0.22f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.20;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.12;
  p.nav_config.mppi.max_vx = 0.35;
  p.nav_config.recovery.enable_stuck_detector = false;
  p.gait_hint = LocomotionGaitHint::JUMP_GAP;
  p.requires_special_skill = true;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.30;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

}  // namespace my_nav

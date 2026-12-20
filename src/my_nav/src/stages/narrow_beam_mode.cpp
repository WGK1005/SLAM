#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

StageProfile makeSingleBridgeProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::SINGLE_BRIDGE;
  p.name = "SingleBridge";
  p.nav_config = base;
  // 规则：单木桥长 3000mm、宽 400mm、高 100mm，收缩半径至 10cm 避免把 400mm 桥面挤死
  p.nav_config.planner.robot_radius = 0.10f;
  p.nav_config.planner.los_margin = 0.02f;
  p.nav_config.planner.pf_weight = 1.20f;
  p.nav_config.elevation_costmap.allow_rough_traversable = true;
  p.nav_config.elevation_costmap.h_max = 0.16f;
  p.nav_config.elevation_costmap.rough_max_height = 0.14f;
  p.nav_config.elevation_costmap.rough_traversable_cost = 0.45f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.10;
  p.nav_config.mppi.footprint = makeRectFootprint(0.26, 0.10);
  p.nav_config.mppi.esdf_safe_distance = 0.05;
  p.nav_config.mppi.lateral_error_weight = 32.0;
  p.nav_config.mppi.max_vx = 0.35;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.mppi.stair_max_vx = 0.25;
  p.nav_config.mppi.stair_max_vy = 0.05;
  // 单木桥保命红线：严禁侧向 ESDF 推离与原地转圈，仅允许沿桥面中轴面包屑直线微退
  p.nav_config.recovery.allow_esdf_escape = false;
  p.nav_config.recovery.allow_spin = false;
  p.nav_config.recovery.allow_backtrack = true;
  p.gait_hint = LocomotionGaitHint::NARROW_BEAM;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = true;
  p.preferred_speed = 0.25;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

}  // namespace my_nav

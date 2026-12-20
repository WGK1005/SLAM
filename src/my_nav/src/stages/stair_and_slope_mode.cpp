#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

StageProfile makeStairSlopeProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::STAIR_SLOPE;
  p.name = "StairSlope";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.22f;
  p.nav_config.planner.los_margin = 0.04f;
  // 规则（沟壑组合）：台阶 120mm×320mm，斜坡 20°；开启不误杀台阶判据，关闭乱石放行
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_flat = 0.05f;
  p.nav_config.elevation_costmap.h_max = 0.22f;
  p.nav_config.elevation_costmap.max_stair_macro_slope_rad = 0.70f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.22;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.12;
  p.nav_config.mppi.max_vx = 0.65;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.mppi.stair_max_vx = 0.35;
  p.nav_config.mppi.stair_max_vy = 0.12;
  p.gait_hint = LocomotionGaitHint::STAIR;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.35;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

}  // namespace my_nav

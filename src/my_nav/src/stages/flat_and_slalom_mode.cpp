#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

StageProfile makeFlatTransitProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::FLAT_TRANSIT;
  p.name = "FlatTransit";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.25f;
  p.nav_config.planner.los_margin = 0.05f;
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_max = 0.22f;
  p.nav_config.mppi.robot_radius = 0.25;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.14;
  p.nav_config.mppi.max_vx = 1.00;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.recovery.allow_spin = true;
  p.gait_hint = LocomotionGaitHint::NORMAL;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 1.00;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeSlalomProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::SLALOM;
  p.name = "Slalom";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.26f;
  p.nav_config.planner.los_margin = 0.08f;
  p.nav_config.planner.pf_weight = 1.00f;
  // 规则：φ100mm×h100mm 竖桩不允许从上方跨过，严格判为致命障碍
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_max = 0.07f;
  p.nav_config.elevation_costmap.enable_despike_lethal = false;
  p.nav_config.mppi.robot_radius = 0.26;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.15;
  p.nav_config.mppi.max_vx = 0.75;
  p.nav_config.recovery.allow_spin = true;
  p.gait_hint = LocomotionGaitHint::NORMAL;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.75;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeTaskArenaProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::TASK_ARENA;
  p.name = "TaskArena";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.24f;
  p.nav_config.planner.los_margin = 0.05f;
  // 任务赛：200mm 物资箱与 200mm 挡车杆均按障碍避让（若需跨挡车杆由动作技能接管）
  p.nav_config.elevation_costmap.allow_rough_traversable = false;
  p.nav_config.elevation_costmap.h_max = 0.12f;
  p.nav_config.mppi.omni_mode = true;
  p.nav_config.mppi.robot_radius = 0.24;
  p.nav_config.mppi.footprint = makeRectFootprint(0.36, 0.17);
  p.nav_config.mppi.esdf_safe_distance = 0.12;
  p.nav_config.mppi.max_vx = 0.85;
  p.nav_config.mppi.max_vy = 0.50;
  p.nav_config.recovery.allow_spin = true;
  p.gait_hint = LocomotionGaitHint::NORMAL;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = false;
  p.preferred_speed = 0.85;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

}  // namespace my_nav

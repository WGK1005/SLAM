#include "my_nav/stages/stage_profiles.hpp"

namespace my_nav {

StageProfile makeTiresProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::TIRES;
  p.name = "Tires";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.20f;
  p.nav_config.planner.los_margin = 0.03f;
  // 规则：165/70R13 外胎（高约 165mm），放行 <= 21cm 不规则凸起交由 187 点运控落脚
  p.nav_config.elevation_costmap.allow_rough_traversable = true;
  p.nav_config.elevation_costmap.h_max = 0.24f;
  p.nav_config.elevation_costmap.rough_max_height = 0.21f;
  p.nav_config.elevation_costmap.rough_traversable_cost = 0.80f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.20;
  p.nav_config.mppi.footprint = makeRectFootprint(0.35, 0.16);
  p.nav_config.mppi.esdf_safe_distance = 0.10;
  p.nav_config.mppi.max_vx = 0.45;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.mppi.stair_max_vx = 0.22;
  p.nav_config.mppi.stair_max_vy = 0.08;
  p.nav_config.recovery.allow_spin = false;
  p.nav_config.recovery.enable_stuck_detector = true;
  p.gait_hint = LocomotionGaitHint::ROUGH;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = true;
  p.preferred_speed = 0.22;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeBrickBarkPitProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::BRICK_BARK_PIT;
  p.name = "BrickBarkPit";
  p.nav_config = base;
  p.nav_config.planner.robot_radius = 0.20f;
  p.nav_config.planner.los_margin = 0.03f;
  // 规则：L 形护栏高 150mm，内填碎砖与松树皮，必须短边进出
  p.nav_config.elevation_costmap.allow_rough_traversable = true;
  p.nav_config.elevation_costmap.h_max = 0.22f;
  p.nav_config.elevation_costmap.rough_max_height = 0.20f;
  p.nav_config.elevation_costmap.rough_traversable_cost = 0.75f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.20;
  p.nav_config.mppi.footprint = makeRectFootprint(0.35, 0.16);
  p.nav_config.mppi.esdf_safe_distance = 0.10;
  p.nav_config.mppi.max_vx = 0.45;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.mppi.stair_max_vx = 0.25;
  p.nav_config.mppi.stair_max_vy = 0.10;
  p.nav_config.recovery.allow_spin = false;
  p.nav_config.recovery.enable_stuck_detector = true;
  p.gait_hint = LocomotionGaitHint::ROUGH;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = true;
  p.preferred_speed = 0.25;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

StageProfile makeSteppingStonesProfile(const NavConfig& base) {
  StageProfile p;
  p.mode = StageMode::STEPPING_STONES;
  p.name = "SteppingStones";
  p.nav_config = base;
  // 规则：200×200×100mm 梅花桩交错，缩小虚拟膨胀半径防止缝隙将通道堵死
  p.nav_config.planner.robot_radius = 0.12f;
  p.nav_config.planner.los_margin = 0.02f;
  p.nav_config.elevation_costmap.allow_rough_traversable = true;
  p.nav_config.elevation_costmap.h_max = 0.18f;
  p.nav_config.elevation_costmap.rough_max_height = 0.15f;
  p.nav_config.elevation_costmap.rough_traversable_cost = 0.78f;
  p.nav_config.tracker_type = TrackerType::MPPI;
  p.nav_config.mppi.robot_radius = 0.12;
  p.nav_config.mppi.footprint = makeRectFootprint(0.28, 0.12);
  p.nav_config.mppi.esdf_safe_distance = 0.06;
  p.nav_config.mppi.max_vx = 0.35;
  p.nav_config.mppi.enable_terrain_speed_limit = true;
  p.nav_config.mppi.stair_max_vx = 0.20;
  p.nav_config.mppi.stair_max_vy = 0.08;
  p.nav_config.recovery.allow_spin = false;
  p.nav_config.recovery.enable_stuck_detector = true;
  p.gait_hint = LocomotionGaitHint::ROUGH;
  p.requires_special_skill = false;
  p.enforce_short_edge_entry = true;
  p.preferred_speed = 0.20;
  p.nav_config.tracker.max_vx = p.preferred_speed;
  return p;
}

}  // namespace my_nav

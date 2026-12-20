#include "my_nav/stages/stage_manager.hpp"

#include <algorithm>

namespace my_nav {

StageProfile makeStageProfile(StageMode mode, const NavConfig& base) {
  switch (mode) {
    case StageMode::FLAT_TRANSIT:
      return makeFlatTransitProfile(base);
    case StageMode::SLALOM:
      return makeSlalomProfile(base);
    case StageMode::TASK_ARENA:
      return makeTaskArenaProfile(base);
    case StageMode::STAIR_SLOPE:
      return makeStairSlopeProfile(base);
    case StageMode::TIRES:
      return makeTiresProfile(base);
    case StageMode::BRICK_BARK_PIT:
      return makeBrickBarkPitProfile(base);
    case StageMode::STEPPING_STONES:
      return makeSteppingStonesProfile(base);
    case StageMode::SINGLE_BRIDGE:
      return makeSingleBridgeProfile(base);
    case StageMode::LOW_FRAME:
      return makeLowFrameProfile(base);
    case StageMode::HIGH_WALL:
      return makeHighWallProfile(base);
    case StageMode::GAP_JUMP:
      return makeGapJumpProfile(base);
  }
  return makeFlatTransitProfile(base);
}

StageManager::StageManager(const NavConfig& base_cfg, StageMode default_mode)
    : base_cfg_(base_cfg),
      default_mode_(default_mode),
      current_mode_(default_mode),
      current_profile_(makeStageProfile(default_mode, base_cfg)) {}

void StageManager::setBaseConfig(const NavConfig& base_cfg) {
  base_cfg_ = base_cfg;
  current_profile_ = makeStageProfile(current_mode_, base_cfg_);
}

void StageManager::clearZones() { zones_.clear(); }

void StageManager::addZone(const StageZone& zone) { zones_.push_back(zone); }

StageMode StageManager::detectModeAt(const Pose2D& pose) const {
  for (const auto& zone : zones_) {
    if (zone.contains(pose.x, pose.y)) {
      return zone.mode;
    }
  }
  return default_mode_;
}

bool StageManager::applyMode(StageMode mode, NavEngine& engine) {
  const bool changed = (!initialized_) || (mode != current_mode_);
  if (changed) {
    current_mode_ = mode;
    current_profile_ = makeStageProfile(mode, base_cfg_);
    engine.setConfig(current_profile_.nav_config);
    initialized_ = true;
  }
  return changed;
}

const StageProfile& StageManager::updateForPose(const Pose2D& pose,
                                                NavEngine& engine,
                                                bool* mode_changed) {
  const StageMode target = detectModeAt(pose);
  const bool changed = applyMode(target, engine);
  if (mode_changed != nullptr) {
    *mode_changed = changed;
  }
  return current_profile_;
}

void StageManager::applyZoneSideWalls(const StageZone& zone, GridMap& map,
                                      double wall_thickness,
                                      bool recompute_esdf) {
  const double thick = std::max(0.02, wall_thickness);
  constexpr double kEps = 1.0e-4;
  if (zone.long_axis_is_x) {
    map.setRectOccupied(zone.x_min, zone.y_min - thick, zone.x_max,
                        zone.y_min - kEps, true);
    map.setRectOccupied(zone.x_min, zone.y_max + kEps, zone.x_max,
                        zone.y_max + thick, true);
  } else {
    map.setRectOccupied(zone.x_min - thick, zone.y_min, zone.x_min - kEps,
                        zone.y_max, true);
    map.setRectOccupied(zone.x_max + kEps, zone.y_min, zone.x_max + thick,
                        zone.y_max, true);
  }
  if (recompute_esdf) {
    map.computeESDF();
  }
}

}  // namespace my_nav

#include "my_nav/astar_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

namespace my_nav {

namespace {

struct PQNode {
  int idx = 0;
  float f = 0.0f;

  bool operator>(const PQNode& other) const noexcept { return f > other.f; }
};

/// 8 邻域 Octile 启发函数（可采纳且一致，比单纯欧氏距离更贴合栅格步长）
inline float octileHeuristic(int dx, int dy, float res) {
  const int min_d = std::min(dx, dy);
  const int max_d = std::max(dx, dy);
  constexpr float kSqrt2Minus1 = 0.41421356f;
  return (static_cast<float>(max_d) + kSqrt2Minus1 * static_cast<float>(min_d)) *
         res;
}

}  // namespace

PlanResult AStarPlanner::plan(const GridMap& map, const Point2D& start,
                              const Point2D& goal) const {
  const auto t0 = std::chrono::steady_clock::now();
  PlanResult result;

  int sx = 0, sy = 0;
  int gx = 0, gy = 0;
  if (!map.worldToGrid(start.x, start.y, sx, sy) ||
      !map.worldToGrid(goal.x, goal.y, gx, gy)) {
    return result;
  }

  if (!map.isFreeForRobot(sx, sy, cfg_.robot_radius) ||
      !map.isFreeForRobot(gx, gy, cfg_.robot_radius)) {
    return result;
  }

  const int w = map.width();
  const int h = map.height();
  const int total = w * h;
  const float res = static_cast<float>(map.resolution());

  const int start_idx = sy * w + sx;
  const int goal_idx = gy * w + gx;

  // 若起终点在同一栅格，直接返回起终点
  if (start_idx == goal_idx) {
    result.success = true;
    result.raw_path = {start, goal};
    result.simplified_path = {start, goal};
    const auto t1 = std::chrono::steady_clock::now();
    result.plan_time_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
  }

  constexpr float kInf = std::numeric_limits<float>::infinity();
  std::vector<float> g_score(static_cast<std::size_t>(total), kInf);
  std::vector<int> parent(static_cast<std::size_t>(total), -1);
  std::vector<uint8_t> closed(static_cast<std::size_t>(total), 0);

  std::priority_queue<PQNode, std::vector<PQNode>, std::greater<PQNode>> open;

  g_score[start_idx] = 0.0f;
  open.push(PQNode{start_idx,
                   octileHeuristic(std::abs(gx - sx), std::abs(gy - sy), res)});

  // 8 邻域方向表：前 4 个为正交，后 4 个为对角
  constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  constexpr float kStepScale[8] = {1.0f, 1.0f, 1.0f, 1.0f,
                                   1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

  bool found = false;
  while (!open.empty()) {
    const PQNode cur = open.top();
    open.pop();

    if (closed[cur.idx]) {
      continue;
    }
    closed[cur.idx] = 1;

    if (cur.idx == goal_idx) {
      found = true;
      break;
    }

    const int cx = cur.idx % w;
    const int cy = cur.idx / w;
    const float cur_g = g_score[cur.idx];

    for (int dir = 0; dir < 8; ++dir) {
      const int nx = cx + kDx[dir];
      const int ny = cy + kDy[dir];
      if (!map.inBounds(nx, ny)) {
        continue;
      }

      const int n_idx = ny * w + nx;
      if (closed[n_idx]) {
        continue;
      }
      if (!map.isFreeForRobot(nx, ny, cfg_.robot_radius)) {
        continue;
      }

      // 防止对角线穿墙角（两个正交相邻格至少要可通行）
      if (dir >= 4) {
        if (!map.isFreeForRobot(cx + kDx[dir], cy, cfg_.robot_radius) ||
            !map.isFreeForRobot(cx, cy + kDy[dir], cfg_.robot_radius)) {
          continue;
        }
      }

      // 势场代价值：离障碍越近代价越高，诱导路径走宽阔通道中心
      const float esdf = map.getESDF(nx, ny);
      float pf_cost = 0.0f;
      if (esdf < cfg_.pf_cutoff) {
        const float clearance = std::max(0.01f, esdf - cfg_.robot_radius);
        pf_cost = cfg_.pf_weight / (cfg_.pf_offset + clearance);
      }

      // 预留的 2.5D 可通行性代价（里程碑 2 接入坡度/阶差后立即生效）
      const float trav_cost = cfg_.trav_weight * map.getTraversability(nx, ny);

      const float step_dist = kStepScale[dir] * res;
      const float tentative_g =
          cur_g + step_dist * (1.0f + pf_cost + trav_cost);

      if (tentative_g < g_score[n_idx]) {
        g_score[n_idx] = tentative_g;
        parent[n_idx] = cur.idx;
        const float h_val =
            octileHeuristic(std::abs(gx - nx), std::abs(gy - ny), res);
        open.push(PQNode{n_idx, tentative_g + h_val});
      }
    }
  }

  if (!found) {
    const auto t1 = std::chrono::steady_clock::now();
    result.plan_time_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
  }

  // 回溯栅格路径
  std::vector<GridIndex> raw_cells;
  for (int idx = goal_idx; idx != -1; idx = parent[idx]) {
    raw_cells.push_back(GridIndex{idx % w, idx / w});
  }
  std::reverse(raw_cells.begin(), raw_cells.end());

  result.raw_path.reserve(raw_cells.size());
  for (std::size_t i = 0; i < raw_cells.size(); ++i) {
    if (i == 0) {
      result.raw_path.push_back(start);
    } else if (i + 1 == raw_cells.size()) {
      result.raw_path.push_back(goal);
    } else {
      result.raw_path.push_back(
          map.gridToWorld(raw_cells[i].x, raw_cells[i].y));
    }
  }

  // 视线抽稀：保留安全余量（robot_radius + los_margin），避免紧擦墙角
  const float los_clearance = cfg_.robot_radius + std::max(0.0f, cfg_.los_margin);
  result.simplified_path = simplifyPathLOS(map, raw_cells, los_clearance);
  if (!result.simplified_path.empty()) {
    result.simplified_path.front() = start;
    result.simplified_path.back() = goal;
  }

  result.success = true;
  const auto t1 = std::chrono::steady_clock::now();
  result.plan_time_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  return result;
}

bool AStarPlanner::hasLineOfSight(const GridMap& map, const GridIndex& a,
                                  const GridIndex& b,
                                  float required_clearance,
                                  float max_allowed_trav) const {
  int x0 = a.x;
  int y0 = a.y;
  const int x1 = b.x;
  const int y1 = b.y;

  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;

  while (true) {
    if (!map.isFreeForRobot(x0, y0, required_clearance) ||
        map.getTraversability(x0, y0) > max_allowed_trav) {
      return false;
    }
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
  return true;
}

std::vector<Point2D> AStarPlanner::simplifyPathLOS(
    const GridMap& map, const std::vector<GridIndex>& raw_cells,
    float required_clearance) const {
  std::vector<Point2D> out;
  if (raw_cells.empty()) {
    return out;
  }
  if (raw_cells.size() <= 2) {
    for (const auto& c : raw_cells) {
      out.push_back(map.gridToWorld(c.x, c.y));
    }
    return out;
  }

  std::size_t anchor = 0;
  out.push_back(map.gridToWorld(raw_cells[anchor].x, raw_cells[anchor].y));

  while (anchor + 1 < raw_cells.size()) {
    // 贪心从终点往回找能与当前锚点直连且不抄近道闯入高代价区的最远点
    std::size_t furthest = anchor + 1;
    for (std::size_t cand = raw_cells.size() - 1; cand > anchor + 1; --cand) {
      float seg_max_trav = 0.0f;
      for (std::size_t k = anchor; k <= cand; ++k) {
        seg_max_trav = std::max(
            seg_max_trav, map.getTraversability(raw_cells[k].x, raw_cells[k].y));
      }
      const float max_allowed_trav =
          seg_max_trav + std::max(0.0f, cfg_.los_max_trav_increase);
      if (hasLineOfSight(map, raw_cells[anchor], raw_cells[cand],
                         required_clearance, max_allowed_trav)) {
        furthest = cand;
        break;
      }
    }
    anchor = furthest;
    out.push_back(map.gridToWorld(raw_cells[anchor].x, raw_cells[anchor].y));
  }
  return out;
}

}  // namespace my_nav

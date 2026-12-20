#include "my_nav/bspline_optimizer.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

#include "my_nav/third_party/lbfgs.hpp"

namespace my_nav {
namespace {

constexpr double kOutOfBoundsCost = 1.0e12;

struct CubicBasis {
  Eigen::Vector4d pos;
  Eigen::Vector4d vel;
  Eigen::Vector4d acc;
};

CubicBasis evaluateCubicBasis(double s) {
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double oms = 1.0 - s;

  CubicBasis b;
  b.pos << oms * oms * oms / 6.0, (3.0 * s3 - 6.0 * s2 + 4.0) / 6.0,
      (-3.0 * s3 + 3.0 * s2 + 3.0 * s + 1.0) / 6.0, s3 / 6.0;
  b.vel << -0.5 * oms * oms, 1.5 * s2 - 2.0 * s, -1.5 * s2 + s + 0.5, 0.5 * s2;
  b.acc << oms, 3.0 * s - 2.0, 1.0 - 3.0 * s, s;
  return b;
}

std::vector<Point2D> resamplePolyline(const std::vector<Point2D>& path,
                                      double step) {
  if (path.size() < 2 || step <= 1.0e-6) {
    return path;
  }

  std::vector<Point2D> out;
  out.push_back(path.front());

  double accum = 0.0;
  Point2D prev = path.front();

  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point2D curr = path[i];
    double dx = curr.x - prev.x;
    double dy = curr.y - prev.y;
    double seg_len = std::hypot(dx, dy);

    while (accum + seg_len >= step && seg_len > 1.0e-9) {
      const double remain = step - accum;
      const double ratio = remain / seg_len;
      const Point2D pt{prev.x + ratio * dx, prev.y + ratio * dy};
      out.push_back(pt);
      prev = pt;
      dx = curr.x - prev.x;
      dy = curr.y - prev.y;
      seg_len = std::hypot(dx, dy);
      accum = 0.0;
    }

    accum += seg_len;
    prev = curr;
  }

  if (std::hypot(path.back().x - out.back().x,
                 path.back().y - out.back().y) > 1.0e-3) {
    out.push_back(path.back());
  } else {
    out.back() = path.back();
  }
  return out;
}

bool parameterizeUniformCubicBspline(
    double ts, const std::vector<Point2D>& points,
    const Eigen::Vector2d& start_vel, const Eigen::Vector2d& end_vel,
    Eigen::MatrixXd& ctrl_pts) {
  const int K = static_cast<int>(points.size());
  if (ts <= 0.0 || K < 4) {
    return false;
  }

  Eigen::RowVector3d prow(1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0);
  Eigen::RowVector3d vrow(-0.5 / ts, 0.0, 0.5 / ts);

  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(K + 2, K + 2);
  for (int i = 0; i < K; ++i) {
    A.block(i, i, 1, 3) = prow;
  }
  A.block(K, 0, 1, 3) = vrow;
  A.block(K + 1, K - 1, 1, 3) = vrow;

  Eigen::VectorXd bx = Eigen::VectorXd::Zero(K + 2);
  Eigen::VectorXd by = Eigen::VectorXd::Zero(K + 2);
  for (int i = 0; i < K; ++i) {
    bx(i) = points[static_cast<std::size_t>(i)].x;
    by(i) = points[static_cast<std::size_t>(i)].y;
  }
  bx(K) = start_vel.x();
  by(K) = start_vel.y();
  bx(K + 1) = end_vel.x();
  by(K + 1) = end_vel.y();

  const auto qr = A.colPivHouseholderQr();
  ctrl_pts.resize(2, K + 2);
  ctrl_pts.row(0) = qr.solve(bx).transpose();
  ctrl_pts.row(1) = qr.solve(by).transpose();
  return ctrl_pts.allFinite();
}

std::vector<Point2D> sampleCubicBSpline(const Eigen::MatrixXd& ctrl_pts,
                                        double param_step,
                                        double output_step) {
  const int num_ctrl = static_cast<int>(ctrl_pts.cols());
  const int span_count = num_ctrl - 3;
  if (span_count <= 0) {
    return {};
  }

  const double p_step = std::clamp(param_step, 0.01, 0.5);
  std::vector<Point2D> dense;
  dense.reserve(static_cast<std::size_t>(span_count / p_step) + 2);

  for (int span = 0; span < span_count; ++span) {
    const Eigen::Matrix<double, 2, 4> local = ctrl_pts.middleCols(span, 4);
    for (double s = 0.0; s < 1.0 - 1.0e-9; s += p_step) {
      const CubicBasis b = evaluateCubicBasis(s);
      const Eigen::Vector2d p = local * b.pos;
      dense.push_back(Point2D{p.x(), p.y()});
    }
  }
  const CubicBasis end_b = evaluateCubicBasis(1.0);
  const Eigen::Vector2d p_end = ctrl_pts.middleCols(span_count - 1, 4) * end_b.pos;
  dense.push_back(Point2D{p_end.x(), p_end.y()});

  if (output_step <= 1.0e-6 || dense.size() < 2) {
    return dense;
  }

  // 按目标弧长重采样，确保输出点间距均匀
  std::vector<Point2D> uniform;
  uniform.push_back(dense.front());
  double accum = 0.0;
  for (std::size_t i = 1; i + 1 < dense.size(); ++i) {
    accum += std::hypot(dense[i].x - uniform.back().x,
                        dense[i].y - uniform.back().y);
    if (accum >= output_step) {
      uniform.push_back(dense[i]);
      accum = 0.0;
    }
  }
  if (std::hypot(dense.back().x - uniform.back().x,
                 dense.back().y - uniform.back().y) > 1.0e-4) {
    uniform.push_back(dense.back());
  }
  return uniform;
}

struct OptimizationContext {
  const BSplineOptimizerConfig* cfg = nullptr;
  const GridMap* map = nullptr;

  Eigen::MatrixXd ref_ctrl_pts;
  Eigen::MatrixXd working_ctrl_pts;
  Eigen::MatrixXd best_ctrl_pts;

  int start_idx = 0;
  int end_idx = 0;
  int var_num = 0;

  double init_cost = std::numeric_limits<double>::infinity();
  double best_cost = std::numeric_limits<double>::infinity();
  bool trial_out_of_bounds = false;
};

double computeSmoothnessCost(const Eigen::MatrixXd& ctrl,
                             Eigen::MatrixXd& grad) {
  double cost = 0.0;
  for (int i = 0; i < ctrl.cols() - 2; ++i) {
    const Eigen::Vector2d acc =
        ctrl.col(i + 2) - 2.0 * ctrl.col(i + 1) + ctrl.col(i);
    cost += acc.squaredNorm();
    const Eigen::Vector2d g = 2.0 * acc;
    grad.col(i) += g;
    grad.col(i + 1) += -2.0 * g;
    grad.col(i + 2) += g;
  }
  return cost;
}

double computeDistanceCost(OptimizationContext& ctx,
                           const Eigen::MatrixXd& ctrl,
                           Eigen::MatrixXd& grad) {
  const int span_count = static_cast<int>(ctrl.cols()) - 3;
  const int n_samples = std::max(1, ctx.cfg->samples_per_span);
  if (span_count <= 0) {
    return 0.0;
  }
  const double sample_w = 1.0 / static_cast<double>(n_samples);
  double cost = 0.0;

  for (int span = 0; span < span_count; ++span) {
    const Eigen::Matrix<double, 2, 4> local = ctrl.middleCols(span, 4);
    for (int sample = 0; sample < n_samples; ++sample) {
      const double s =
          (static_cast<double>(sample) + 0.5) / static_cast<double>(n_samples);
      const CubicBasis b = evaluateCubicBasis(s);
      const Eigen::Vector2d pt = local * b.pos;

      float dist = 0.0f;
      float gx = 0.0f;
      float gy = 0.0f;
      if (!ctx.map->getESDFWithGrad(pt.x(), pt.y(), dist, gx, gy)) {
        ctx.trial_out_of_bounds = true;
        grad.setZero();
        return kOutOfBoundsCost;
      }

      const double d = static_cast<double>(dist);
      if (d >= ctx.cfg->obstacle_dist) {
        continue;
      }

      const double err = ctx.cfg->obstacle_dist - d;
      cost += sample_w * err * err;

      const Eigen::Vector2d d_grad(static_cast<double>(gx),
                                   static_cast<double>(gy));
      const Eigen::Vector2d pt_grad = -2.0 * sample_w * err * d_grad;
      for (int l = 0; l < 4; ++l) {
        grad.col(span + l) += b.pos(l) * pt_grad;
      }
    }
  }
  return cost;
}

double computeReferenceCost(const OptimizationContext& ctx,
                            const Eigen::MatrixXd& ctrl,
                            Eigen::MatrixXd& grad) {
  if (ctx.cfg->lambda_reference <= 0.0) {
    return 0.0;
  }
  const int span_count = static_cast<int>(ctrl.cols()) - 3;
  const int n_samples = std::max(1, ctx.cfg->samples_per_span);
  if (span_count <= 0) {
    return 0.0;
  }
  const double sample_w = 1.0 / static_cast<double>(n_samples);
  double cost = 0.0;

  for (int span = 0; span < span_count; ++span) {
    for (int sample = 0; sample < n_samples; ++sample) {
      const double s =
          (static_cast<double>(sample) + 0.5) / static_cast<double>(n_samples);
      const CubicBasis b = evaluateCubicBasis(s);
      const Eigen::Vector2d p = ctrl.middleCols(span, 4) * b.pos;
      const Eigen::Vector2d pref =
          ctx.ref_ctrl_pts.middleCols(span, 4) * b.pos;
      const Eigen::Vector2d err = p - pref;
      const double dist = err.norm();
      const double excess = dist - ctx.cfg->reference_tolerance;
      if (excess <= 0.0 || dist <= 1.0e-8) {
        continue;
      }
      cost += sample_w * excess * excess;
      const Eigen::Vector2d pt_grad =
          (2.0 * sample_w * excess / dist) * err;
      for (int l = 0; l < 4; ++l) {
        grad.col(span + l) += b.pos(l) * pt_grad;
      }
    }
  }
  return cost;
}

double computeCurvatureCost(const OptimizationContext& ctx,
                            const Eigen::MatrixXd& ctrl,
                            Eigen::MatrixXd& grad) {
  if (ctx.cfg->lambda_curvature <= 0.0) {
    return 0.0;
  }
  const int span_count = static_cast<int>(ctrl.cols()) - 3;
  const int n_samples = std::max(1, ctx.cfg->samples_per_span);
  if (span_count <= 0) {
    return 0.0;
  }
  const double sample_w = 1.0 / static_cast<double>(n_samples);
  const double eps2 = ctx.cfg->tangent_epsilon * ctx.cfg->tangent_epsilon;
  double cost = 0.0;

  for (int span = 0; span < span_count; ++span) {
    const Eigen::Matrix<double, 2, 4> local = ctrl.middleCols(span, 4);
    for (int sample = 0; sample < n_samples; ++sample) {
      const double s =
          (static_cast<double>(sample) + 0.5) / static_cast<double>(n_samples);
      const CubicBasis b = evaluateCubicBasis(s);
      const Eigen::Vector2d vel = local * b.vel;
      const Eigen::Vector2d acc = local * b.acc;
      const double v2 = vel.squaredNorm();
      if (v2 < eps2) {
        continue;
      }

      const double reg_v2 = v2 + eps2;
      const double inv_v = 1.0 / std::sqrt(reg_v2);
      const double inv_v3 = inv_v / reg_v2;
      const double inv_v5 = inv_v3 / reg_v2;

      const double cross = vel.x() * acc.y() - vel.y() * acc.x();
      const double kappa = cross * inv_v3;
      const double excess = std::abs(kappa) - ctx.cfg->max_curvature;
      if (excess <= 0.0) {
        continue;
      }

      cost += sample_w * excess * excess;
      const double sign_k = (kappa >= 0.0) ? 1.0 : -1.0;
      const double dJ_dk = 2.0 * sample_w * excess * sign_k;

      const Eigen::Vector2d dk_dv =
          Eigen::Vector2d(acc.y(), -acc.x()) * inv_v3 -
          3.0 * cross * vel * inv_v5;
      const Eigen::Vector2d dk_da =
          Eigen::Vector2d(-vel.y(), vel.x()) * inv_v3;

      const Eigen::Vector2d g_vel = dJ_dk * dk_dv;
      const Eigen::Vector2d g_acc = dJ_dk * dk_da;
      for (int l = 0; l < 4; ++l) {
        grad.col(span + l) += b.vel(l) * g_vel + b.acc(l) * g_acc;
      }
    }
  }
  return cost;
}

double computeTraversabilityCost(const OptimizationContext& ctx,
                                 const Eigen::MatrixXd& ctrl,
                                 Eigen::MatrixXd& grad) {
  if (ctx.cfg->lambda_traversability <= 0.0) {
    return 0.0;
  }
  const int span_count = static_cast<int>(ctrl.cols()) - 3;
  const int n_samples = std::max(1, ctx.cfg->samples_per_span);
  if (span_count <= 0) {
    return 0.0;
  }
  const double sample_w = 1.0 / static_cast<double>(n_samples);
  double cost = 0.0;

  for (int span = 0; span < span_count; ++span) {
    const Eigen::Matrix<double, 2, 4> local = ctrl.middleCols(span, 4);
    for (int sample = 0; sample < n_samples; ++sample) {
      const double s =
          (static_cast<double>(sample) + 0.5) / static_cast<double>(n_samples);
      const CubicBasis b = evaluateCubicBasis(s);
      const Eigen::Vector2d pt = local * b.pos;

      float trav = 0.0f;
      float gx = 0.0f;
      float gy = 0.0f;
      if (!ctx.map->getTraversabilityWithGrad(pt.x(), pt.y(), trav, gx, gy) ||
          trav <= 1.0e-4f) {
        continue;
      }

      const double t = static_cast<double>(trav);
      cost += sample_w * t * t;
      const Eigen::Vector2d pt_grad(
          2.0 * sample_w * t * static_cast<double>(gx),
          2.0 * sample_w * t * static_cast<double>(gy));
      for (int l = 0; l < 4; ++l) {
        grad.col(span + l) += b.pos(l) * pt_grad;
      }
    }
  }
  return cost;
}

void unpackInnerCtrl(const Eigen::VectorXd& x, int start_idx, int end_idx,
                     Eigen::MatrixXd& ctrl) {
  int k = 0;
  for (int i = start_idx; i < end_idx; ++i) {
    ctrl(0, i) = x(k++);
    ctrl(1, i) = x(k++);
  }
}

double evalObjective(void* instance, const Eigen::VectorXd& x,
                     Eigen::VectorXd& g) {
  auto* ctx = static_cast<OptimizationContext*>(instance);
  ctx->trial_out_of_bounds = false;

  unpackInnerCtrl(x, ctx->start_idx, ctx->end_idx, ctx->working_ctrl_pts);

  const int cols = static_cast<int>(ctx->working_ctrl_pts.cols());
  Eigen::MatrixXd g_smooth = Eigen::MatrixXd::Zero(2, cols);
  Eigen::MatrixXd g_dist = Eigen::MatrixXd::Zero(2, cols);
  Eigen::MatrixXd g_ref = Eigen::MatrixXd::Zero(2, cols);
  Eigen::MatrixXd g_cur = Eigen::MatrixXd::Zero(2, cols);
  Eigen::MatrixXd g_trav = Eigen::MatrixXd::Zero(2, cols);

  const double c_smooth =
      computeSmoothnessCost(ctx->working_ctrl_pts, g_smooth);
  const double c_dist =
      computeDistanceCost(*ctx, ctx->working_ctrl_pts, g_dist);

  if (ctx->trial_out_of_bounds) {
    g.setZero(ctx->var_num);
    return kOutOfBoundsCost;
  }

  const double c_ref =
      computeReferenceCost(*ctx, ctx->working_ctrl_pts, g_ref);
  const double c_cur =
      computeCurvatureCost(*ctx, ctx->working_ctrl_pts, g_cur);
  const double c_trav =
      computeTraversabilityCost(*ctx, ctx->working_ctrl_pts, g_trav);

  const auto& cfg = *ctx->cfg;
  const Eigen::MatrixXd total_grad =
      cfg.lambda_smooth * g_smooth + cfg.lambda_distance * g_dist +
      cfg.lambda_reference * g_ref + cfg.lambda_curvature * g_cur +
      cfg.lambda_traversability * g_trav;

  g.resize(ctx->var_num);
  int k = 0;
  for (int i = ctx->start_idx; i < ctx->end_idx; ++i) {
    g(k++) = total_grad(0, i);
    g(k++) = total_grad(1, i);
  }

  const double total_cost =
      cfg.lambda_smooth * c_smooth + cfg.lambda_distance * c_dist +
      cfg.lambda_reference * c_ref + cfg.lambda_curvature * c_cur +
      cfg.lambda_traversability * c_trav;

  if (std::isfinite(total_cost) && total_cost < ctx->best_cost) {
    ctx->best_cost = total_cost;
    ctx->best_ctrl_pts = ctx->working_ctrl_pts;
  }
  return total_cost;
}

}  // namespace

OptimizePathResult BSplineOptimizer::optimize(
    const GridMap& map, const std::vector<Point2D>& raw_path) const {
  OptimizePathResult res;
  if (raw_path.size() < 2) {
    res.message = "Input path has fewer than 2 points.";
    return res;
  }

  const std::vector<Point2D> dense_input =
      resamplePolyline(raw_path, cfg_.input_path_step);

  if (!cfg_.enabled || dense_input.size() < 4) {
    res.success = true;
    res.used_fallback = true;
    res.path = resamplePolyline(dense_input, cfg_.output_path_step);
    res.message = "Short or disabled path; returned resampled input.";
    return res;
  }

  // 根据输入步长估算出入口速度切向
  const double ts = std::max(0.05, cfg_.input_path_step);
  const Eigen::Vector2d v_start(
      (dense_input[1].x - dense_input[0].x) / ts,
      (dense_input[1].y - dense_input[0].y) / ts);
  const std::size_t n = dense_input.size();
  const Eigen::Vector2d v_end(
      (dense_input[n - 1].x - dense_input[n - 2].x) / ts,
      (dense_input[n - 1].y - dense_input[n - 2].y) / ts);

  Eigen::MatrixXd ctrl_pts;
  if (!parameterizeUniformCubicBspline(ts, dense_input, v_start, v_end,
                                       ctrl_pts)) {
    res.success = true;
    res.used_fallback = true;
    res.path = resamplePolyline(dense_input, cfg_.output_path_step);
    res.message = "B-spline parameterization failed; fallback to polyline.";
    return res;
  }

  const int total_ctrl = static_cast<int>(ctrl_pts.cols());
  const int boundary = std::max(1, cfg_.fixed_boundary_points);
  if (total_ctrl - 2 * boundary <= 0) {
    res.success = true;
    res.used_fallback = true;
    res.path = sampleCubicBSpline(ctrl_pts, cfg_.output_param_step,
                                  cfg_.output_path_step);
    res.message = "Too few inner control points; returned initial B-spline.";
    return res;
  }

  OptimizationContext ctx;
  ctx.cfg = &cfg_;
  ctx.map = &map;
  ctx.ref_ctrl_pts = ctrl_pts;
  ctx.working_ctrl_pts = ctrl_pts;
  ctx.best_ctrl_pts = ctrl_pts;
  ctx.start_idx = boundary;
  ctx.end_idx = total_ctrl - boundary;
  ctx.var_num = 2 * (ctx.end_idx - ctx.start_idx);

  Eigen::VectorXd x(ctx.var_num);
  int k = 0;
  for (int i = ctx.start_idx; i < ctx.end_idx; ++i) {
    x(k++) = ctrl_pts(0, i);
    x(k++) = ctrl_pts(1, i);
  }
  Eigen::VectorXd g_init(ctx.var_num);
  ctx.init_cost = evalObjective(&ctx, x, g_init);
  if (ctx.trial_out_of_bounds || !std::isfinite(ctx.init_cost)) {
    res.success = true;
    res.used_fallback = true;
    res.path = resamplePolyline(dense_input, cfg_.output_path_step);
    res.message = "Initial path out of ESDF bounds; fallback to polyline.";
    return res;
  }

  lbfgs::lbfgs_parameter_t params;
  params.mem_size = cfg_.memory_size;
  params.max_iterations = cfg_.max_iterations;
  params.g_epsilon = cfg_.g_epsilon;
  params.past = cfg_.lbfgs_past;
  params.delta = cfg_.lbfgs_delta;
  params.max_linesearch = cfg_.max_linesearch;

  double final_cost = 0.0;
  const int ret = lbfgs::lbfgs_optimize(x, final_cost, &evalObjective, nullptr,
                                        nullptr, &ctx, params);

  const Eigen::MatrixXd* chosen_ctrl = &ctx.best_ctrl_pts;
  if (ret == lbfgs::LBFGS_CONVERGENCE || ret == lbfgs::LBFGS_STOP) {
    unpackInnerCtrl(x, ctx.start_idx, ctx.end_idx, ctx.working_ctrl_pts);
    chosen_ctrl = &ctx.working_ctrl_pts;
  } else {
    res.used_fallback = true;
  }

  res.path = sampleCubicBSpline(*chosen_ctrl, cfg_.output_param_step,
                                cfg_.output_path_step);
  if (res.path.size() < 2) {
    res.path = resamplePolyline(dense_input, cfg_.output_path_step);
    res.used_fallback = true;
  }

  // 严格保证首尾端点贴合输入起终点
  res.path.front() = raw_path.front();
  res.path.back() = raw_path.back();
  res.success = true;
  res.message = lbfgs::lbfgs_strerror(ret);
  return res;
}

}  // namespace my_nav

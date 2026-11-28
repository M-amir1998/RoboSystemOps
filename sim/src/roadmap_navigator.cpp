#include "rso_sim/roadmap_navigator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace rso::sim {

using rso::host::NavStatus;
using rso::host::Pose2D;
using rso::host::SteadyTime;
using rso::host::to_seconds;
using rso::host::Twist2D;
using rso::host::wrap_angle;

RoadmapNavigator::RoadmapNavigator(std::vector<RoadmapNode> nodes, std::vector<RoadmapEdge> edges,
                                   RoadmapConfig cfg)
    : nodes_(std::move(nodes)),
      edges_(std::move(edges)),
      blocked_until_s_(edges_.size(), -1.0),
      cfg_(cfg) {}

std::size_t RoadmapNavigator::blocked_edges() const noexcept {
  return static_cast<std::size_t>(std::count_if(blocked_until_s_.begin(), blocked_until_s_.end(),
                                                [](double t) { return t > 0.0; }));
}

void RoadmapNavigator::start(const Pose2D& goal, SteadyTime now) {
  goal_ = goal;
  active_ = true;
  need_plan_ = true;
  aligning_ = false;
  replans_ = 0;
  progress_since_s_ = to_seconds(now);
  best_remaining_ = 1e18;
}

void RoadmapNavigator::cancel() {
  active_ = false;
  path_.clear();
  path_nodes_.clear();
}

bool RoadmapNavigator::plan(const Pose2D& from, double now_s, long forced_start,
                            long excluded_start) {
  auto nearest = [&](double x, double y, long exclude) -> long {
    long best = -1;
    double bd = cfg_.attach_radius_m;
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      if (static_cast<long>(i) == exclude) continue;
      const double d = std::hypot(nodes_[i].x - x, nodes_[i].y - y);
      if (d <= bd) {
        bd = d;
        best = static_cast<long>(i);
      }
    }
    return best;
  };
  path_.clear();
  path_nodes_.clear();
  seg_ = 0;
  const long g = nearest(goal_.x, goal_.y, -1);
  if (g < 0) return false;

  // Start candidates (multi-source Dijkstra, each seeded with its true cost from the pose):
  //  - after a blockage: only the node *behind* the robot (it backs out the way it came);
  //  - otherwise: the nearest node within the attach radius, plus both endpoints of the nearest
  //    unblocked edge, reached through the robot's projection onto that edge. This lets a robot
  //    that stopped mid-edge (e.g. after a safety stop) plan again.
  const std::size_t n = nodes_.size();
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<long> prev(n, -1);
  std::vector<char> via_proj(n, 0);
  Vec2 proj{};
  using Item = std::pair<double, std::size_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<>> pq;
  auto seed = [&](long node, double cost, bool through_proj) {
    if (node < 0 || node == excluded_start) return;
    const auto u = static_cast<std::size_t>(node);
    if (cost < dist[u]) {
      dist[u] = cost;
      via_proj[u] = through_proj ? 1 : 0;
      pq.push({cost, u});
    }
  };
  if (forced_start >= 0) {
    seed(forced_start, 0.0, false);
  } else {
    const long s = nearest(from.x, from.y, excluded_start);
    if (s >= 0) {
      const auto& sn = nodes_[static_cast<std::size_t>(s)];
      seed(s, std::hypot(sn.x - from.x, sn.y - from.y), false);
    }
    double best_d = cfg_.attach_radius_m;
    long best_e = -1;
    for (std::size_t e = 0; e < edges_.size(); ++e) {
      if (blocked_until_s_[e] > now_s) continue;
      const auto& a = nodes_[edges_[e].a];
      const auto& b = nodes_[edges_[e].b];
      const double ex = b.x - a.x, ey = b.y - a.y;
      const double len2 = ex * ex + ey * ey;
      const double u =
          len2 > 0.0 ? std::clamp(((from.x - a.x) * ex + (from.y - a.y) * ey) / len2, 0.0, 1.0)
                     : 0.0;
      const Vec2 p{a.x + u * ex, a.y + u * ey};
      const double d = std::hypot(p.x - from.x, p.y - from.y);
      if (d < best_d) {
        best_d = d;
        best_e = static_cast<long>(e);
        proj = p;
      }
    }
    if (best_e >= 0) {
      for (std::size_t end : {edges_[static_cast<std::size_t>(best_e)].a,
                              edges_[static_cast<std::size_t>(best_e)].b}) {
        const auto& nd = nodes_[end];
        seed(static_cast<long>(end), best_d + std::hypot(nd.x - proj.x, nd.y - proj.y), true);
      }
    }
  }
  if (pq.empty()) return false;

  while (!pq.empty()) {
    const auto [d, u] = pq.top();
    pq.pop();
    if (d > dist[u]) continue;
    for (std::size_t e = 0; e < edges_.size(); ++e) {
      if (blocked_until_s_[e] > now_s) continue;
      const auto& ed = edges_[e];
      std::size_t v;
      if (ed.a == u)
        v = ed.b;
      else if (ed.b == u)
        v = ed.a;
      else
        continue;
      const double nd = d + std::hypot(nodes_[u].x - nodes_[v].x, nodes_[u].y - nodes_[v].y);
      if (nd < dist[v]) {
        dist[v] = nd;
        prev[v] = static_cast<long>(u);
        via_proj[v] = 0;
        pq.push({nd, v});
      }
    }
  }
  if (!std::isfinite(dist[static_cast<std::size_t>(g)])) return false;
  std::vector<long> chain;
  for (long v = g; v >= 0; v = prev[static_cast<std::size_t>(v)]) chain.push_back(v);
  std::reverse(chain.begin(), chain.end());
  path_.push_back({from.x, from.y});
  path_nodes_.push_back(-1);
  if (via_proj[static_cast<std::size_t>(chain.front())]) {
    path_.push_back(proj);
    path_nodes_.push_back(-1);
  }
  for (long v : chain) {
    path_.push_back({nodes_[static_cast<std::size_t>(v)].x, nodes_[static_cast<std::size_t>(v)].y});
    path_nodes_.push_back(v);
  }
  path_.push_back({goal_.x, goal_.y});
  path_nodes_.push_back(-1);
  return true;
}

double RoadmapNavigator::remaining(const Pose2D& pose) const {
  if (path_.empty()) return 0.0;
  const std::size_t next = std::min(seg_ + 1, path_.size() - 1);
  double r = std::hypot(path_[next].x - pose.x, path_[next].y - pose.y);
  for (std::size_t i = next; i + 1 < path_.size(); ++i) {
    r += std::hypot(path_[i + 1].x - path_[i].x, path_[i + 1].y - path_[i].y);
  }
  return r;
}

NavStatus RoadmapNavigator::update(SteadyTime now, const Pose2D& pose, Twist2D& cmd) {
  cmd = {};
  if (!active_) return NavStatus::kIdle;
  const double t = to_seconds(now);
  for (auto& b : blocked_until_s_) {
    if (b > 0.0 && b <= t) b = -1.0;  // blockage expired
  }
  if (need_plan_) {
    need_plan_ = false;
    if (!plan(pose, t)) {
      active_ = false;
      return NavStatus::kFailedNoPath;
    }
    best_remaining_ = remaining(pose);
    progress_since_s_ = t;
  }

  const double dgoal = std::hypot(goal_.x - pose.x, goal_.y - pose.y);
  if (aligning_ || dgoal < cfg_.goal_tolerance_m) {
    aligning_ = true;
    const double eyaw = wrap_angle(goal_.yaw - pose.yaw);
    if (std::abs(eyaw) < cfg_.yaw_tolerance_rad) {
      active_ = false;
      return NavStatus::kSucceeded;
    }
    cmd.w = std::clamp(2.0 * eyaw, -cfg_.max_w_rad_s, cfg_.max_w_rad_s);
    return NavStatus::kRunning;
  }

  // Advance the segment while the next vertex is within the lookahead (never past the goal).
  while (seg_ + 2 < path_.size() &&
         std::hypot(path_[seg_ + 1].x - pose.x, path_[seg_ + 1].y - pose.y) < cfg_.lookahead_m) {
    ++seg_;
  }
  const Vec2 a = path_[seg_];
  const Vec2 b = path_[seg_ + 1];
  // Lookahead point: furthest intersection of the lookahead circle with segment a-b, else b.
  Vec2 target = b;
  {
    const Vec2 d{b.x - a.x, b.y - a.y};
    const Vec2 f{a.x - pose.x, a.y - pose.y};
    const double A = d.x * d.x + d.y * d.y;
    const double B = 2.0 * (f.x * d.x + f.y * d.y);
    const double C = f.x * f.x + f.y * f.y - cfg_.lookahead_m * cfg_.lookahead_m;
    const double disc = B * B - 4.0 * A * C;
    if (A > 1e-12 && disc >= 0.0) {
      const double u = (-B + std::sqrt(disc)) / (2.0 * A);
      if (u >= 0.0 && u <= 1.0) target = {a.x + u * d.x, a.y + u * d.y};
    }
  }
  const double alpha = wrap_angle(std::atan2(target.y - pose.y, target.x - pose.x) - pose.yaw);
  if (std::abs(alpha) > cfg_.rotate_in_place_rad) {
    cmd.w = std::copysign(cfg_.max_w_rad_s * 0.8, alpha);
  } else {
    const double ld = std::max(std::hypot(target.x - pose.x, target.y - pose.y), 1e-3);
    double v = cfg_.max_v_m_s;
    if (dgoal < cfg_.slow_radius_m) v *= std::max(0.25, dgoal / cfg_.slow_radius_m);
    v *= std::max(0.3, std::cos(alpha));
    cmd.v = v;
    cmd.w = std::clamp(2.0 * v * std::sin(alpha) / ld, -cfg_.max_w_rad_s, cfg_.max_w_rad_s);
  }

  // Progress monitor: no improvement for a window means blocked -> block edge, replan.
  const double rem = remaining(pose);
  if (rem < best_remaining_ - cfg_.progress_min_m) {
    best_remaining_ = rem;
    progress_since_s_ = t;
  } else if (t - progress_since_s_ > cfg_.progress_window_s) {
    const long u = path_nodes_[seg_];
    const long v = path_nodes_[seg_ + 1];
    long forced_start = -1;
    long excluded_start = -1;
    if (u >= 0 && v >= 0) {
      for (std::size_t e = 0; e < edges_.size(); ++e) {
        const auto& ed = edges_[e];
        if ((static_cast<long>(ed.a) == u && static_cast<long>(ed.b) == v) ||
            (static_cast<long>(ed.a) == v && static_cast<long>(ed.b) == u)) {
          blocked_until_s_[e] = t + cfg_.blocked_edge_ttl_s;
        }
      }
      forced_start = u;  // back out to the node we came from
    } else if (u < 0 && v >= 0) {
      excluded_start = v;  // blocked before reaching the first node: attach elsewhere
    }
    ++total_replans_;
    if (++replans_ > cfg_.max_replans) {
      active_ = false;
      cmd = {};
      return NavStatus::kFailedBlocked;
    }
    if (!plan(pose, t, forced_start, excluded_start)) {
      active_ = false;
      cmd = {};
      return NavStatus::kFailedNoPath;
    }
    best_remaining_ = remaining(pose);
    progress_since_s_ = t;
    cmd = {};
  }
  return NavStatus::kRunning;
}

}  // namespace rso::sim

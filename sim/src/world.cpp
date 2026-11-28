#include "rso_sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rso::sim {

std::array<Vec2, 4> Box::corners() const noexcept {
  const double c = std::cos(yaw), s = std::sin(yaw);
  const std::array<Vec2, 4> local{
      {{half_x, half_y}, {-half_x, half_y}, {-half_x, -half_y}, {half_x, -half_y}}};
  std::array<Vec2, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) {
    out[i] = {cx + c * local[i].x - s * local[i].y, cy + s * local[i].x + c * local[i].y};
  }
  return out;
}

void World::set_time(double t_s) {
  for (auto& d : dynamic_) {
    if (d.path.empty()) continue;
    if (t_s <= d.path.front().t_s) {
      d.box.cx = d.path.front().x;
      d.box.cy = d.path.front().y;
      continue;
    }
    if (t_s >= d.path.back().t_s) {
      d.box.cx = d.path.back().x;
      d.box.cy = d.path.back().y;
      continue;
    }
    for (std::size_t i = 1; i < d.path.size(); ++i) {
      const auto& a = d.path[i - 1];
      const auto& b = d.path[i];
      if (t_s <= b.t_s) {
        const double u = (b.t_s > a.t_s) ? (t_s - a.t_s) / (b.t_s - a.t_s) : 1.0;
        d.box.cx = a.x + u * (b.x - a.x);
        d.box.cy = a.y + u * (b.y - a.y);
        break;
      }
    }
  }
}

std::vector<Box> World::dynamic_boxes() const {
  std::vector<Box> out;
  out.reserve(dynamic_.size());
  for (const auto& d : dynamic_) out.push_back(d.box);
  return out;
}

const Station* World::station(const std::string& name) const noexcept {
  for (const auto& s : stations_) {
    if (s.name == name) return &s;
  }
  return nullptr;
}

namespace {

// Ray (o + t*d, t >= 0) against segment [a, b]; returns t or +inf.
double ray_segment(Vec2 o, Vec2 d, Vec2 a, Vec2 b) noexcept {
  const Vec2 e{b.x - a.x, b.y - a.y};
  const double denom = d.x * e.y - d.y * e.x;
  if (std::abs(denom) < 1e-12) return std::numeric_limits<double>::infinity();
  const Vec2 ao{a.x - o.x, a.y - o.y};
  const double t = (ao.x * e.y - ao.y * e.x) / denom;
  const double u = (ao.x * d.y - ao.y * d.x) / denom;
  if (t < 0.0 || u < 0.0 || u > 1.0) return std::numeric_limits<double>::infinity();
  return t;
}

double box_raycast(const Box& b, Vec2 o, Vec2 d) noexcept {
  const auto c = b.corners();
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < 4; ++i)
    best = std::min(best, ray_segment(o, d, c[i], c[(i + 1) % 4]));
  return best;
}

template <typename A, typename B>
bool separated_on_axes(const A& p, const B& q, const A& axes_src) noexcept {
  const std::size_t n = axes_src.size();
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 e{axes_src[(i + 1) % n].x - axes_src[i].x, axes_src[(i + 1) % n].y - axes_src[i].y};
    const Vec2 axis{-e.y, e.x};
    double pmin = 1e300, pmax = -1e300, qmin = 1e300, qmax = -1e300;
    for (const auto& v : p) {
      const double s = v.x * axis.x + v.y * axis.y;
      pmin = std::min(pmin, s);
      pmax = std::max(pmax, s);
    }
    for (const auto& v : q) {
      const double s = v.x * axis.x + v.y * axis.y;
      qmin = std::min(qmin, s);
      qmax = std::max(qmax, s);
    }
    if (pmax < qmin || qmax < pmin) return true;
  }
  return false;
}

bool convex_overlap(const std::vector<Vec2>& poly, const std::array<Vec2, 4>& box) noexcept {
  // No copy of the box: an allocation here could throw from a noexcept function.
  return !separated_on_axes(poly, box, poly) && !separated_on_axes(box, poly, box);
}

double point_segment_distance(Vec2 p, Vec2 a, Vec2 b) noexcept {
  const Vec2 ab{b.x - a.x, b.y - a.y};
  const double len2 = ab.x * ab.x + ab.y * ab.y;
  const double u =
      len2 > 0.0 ? std::clamp(((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / len2, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - (a.x + u * ab.x), p.y - (a.y + u * ab.y));
}

}  // namespace

double World::raycast(Vec2 origin, double angle, double max_range) const noexcept {
  const Vec2 d{std::cos(angle), std::sin(angle)};
  double best = std::numeric_limits<double>::infinity();
  for (const auto& b : boxes_) best = std::min(best, box_raycast(b, origin, d));
  for (const auto& dyn : dynamic_) best = std::min(best, box_raycast(dyn.box, origin, d));
  return best <= max_range ? best : std::numeric_limits<double>::infinity();
}

bool World::collides(const std::vector<Vec2>& polygon) const noexcept {
  for (const auto& b : boxes_) {
    if (convex_overlap(polygon, b.corners())) return true;
  }
  for (const auto& d : dynamic_) {
    if (convex_overlap(polygon, d.box.corners())) return true;
  }
  return false;
}

double World::clearance(Vec2 p) const noexcept {
  double best = std::numeric_limits<double>::infinity();
  auto visit = [&](const Box& b) {
    const auto c = b.corners();
    for (std::size_t i = 0; i < 4; ++i)
      best = std::min(best, point_segment_distance(p, c[i], c[(i + 1) % 4]));
  };
  for (const auto& b : boxes_) visit(b);
  for (const auto& d : dynamic_) visit(d.box);
  return best;
}

}  // namespace rso::sim

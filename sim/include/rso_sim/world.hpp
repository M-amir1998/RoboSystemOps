// 2D warehouse world for the host SIL: oriented boxes (walls, shelves, stations) and dynamic box
// obstacles moving along time-keyed waypoints. Provides LiDAR ray casting and footprint collision
// checks (separating-axis test). Collision is used only for *evaluation*, never fed to control.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace rso::sim {

struct Vec2 {
  double x{0.0};
  double y{0.0};
};

struct Box {
  std::string name;
  double cx{0.0}, cy{0.0};
  double half_x{0.5}, half_y{0.5};
  double yaw{0.0};
  [[nodiscard]] std::array<Vec2, 4> corners() const noexcept;
};

struct Keyframe {
  double t_s{0.0};
  double x{0.0};
  double y{0.0};
};

struct DynamicObstacle {
  Box box;                       // cx/cy overwritten from the keyframes
  std::vector<Keyframe> path{};  // linear interpolation, clamped at both ends
};

struct Station {
  std::string name;
  double x{0.0}, y{0.0}, yaw{0.0};
};

class World {
 public:
  void add_box(Box b) { boxes_.push_back(std::move(b)); }
  void add_dynamic(DynamicObstacle d) { dynamic_.push_back(std::move(d)); }
  void add_station(Station s) { stations_.push_back(std::move(s)); }
  void set_bounds(double min_x, double min_y, double max_x, double max_y) noexcept {
    bounds_ = {min_x, min_y, max_x, max_y};
  }

  /// Move dynamic obstacles to their positions at simulation time `t_s`.
  void set_time(double t_s);

  /// Distance along the ray to the first surface, or +inf when nothing within max_range.
  [[nodiscard]] double raycast(Vec2 origin, double angle, double max_range) const noexcept;
  /// True when the convex polygon (e.g. the robot footprint in world frame) overlaps any box.
  [[nodiscard]] bool collides(const std::vector<Vec2>& polygon) const noexcept;
  /// Minimum distance from point to any obstacle surface (for clearance metrics).
  [[nodiscard]] double clearance(Vec2 p) const noexcept;

  [[nodiscard]] const std::vector<Box>& boxes() const noexcept { return boxes_; }
  [[nodiscard]] std::vector<Box> dynamic_boxes() const;
  [[nodiscard]] const std::vector<Station>& stations() const noexcept { return stations_; }
  [[nodiscard]] const Station* station(const std::string& name) const noexcept;
  [[nodiscard]] const std::array<double, 4>& bounds() const noexcept { return bounds_; }

 private:
  std::vector<Box> boxes_{};
  std::vector<DynamicObstacle> dynamic_{};
  std::vector<Station> stations_{};
  std::array<double, 4> bounds_{0.0, 0.0, 20.0, 12.0};
};

}  // namespace rso::sim

// SIL navigation STAND-IN (not Nav2, not a general planner): Dijkstra over a hand-authored
// warehouse roadmap plus pure-pursuit tracking. Exists only to drive the real command path
// (mission -> arbiter -> supervisor -> transport -> firmware) in the host SIL. With ROS 2 the
// Navigator interface is implemented by a Nav2 NavigateToPose client instead.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rso_host/mission.hpp"
#include "rso_sim/world.hpp"

namespace rso::sim {

struct RoadmapNode {
  std::string name;
  double x{0.0}, y{0.0};
};

struct RoadmapEdge {
  std::size_t a{0}, b{0};
};

struct RoadmapConfig {
  double lookahead_m{0.45};
  double max_v_m_s{0.5};
  double max_w_rad_s{1.2};
  double goal_tolerance_m{0.10};
  double yaw_tolerance_rad{0.08};
  double attach_radius_m{1.6};
  double slow_radius_m{0.7};
  double rotate_in_place_rad{0.9};
  double progress_window_s{4.0};
  double progress_min_m{0.05};
  double blocked_edge_ttl_s{40.0};
  std::uint32_t max_replans{3};
};

class RoadmapNavigator final : public rso::host::Navigator {
 public:
  RoadmapNavigator(std::vector<RoadmapNode> nodes, std::vector<RoadmapEdge> edges,
                   RoadmapConfig cfg = {});

  void start(const rso::host::Pose2D& goal, rso::host::SteadyTime now) override;
  rso::host::NavStatus update(rso::host::SteadyTime now, const rso::host::Pose2D& pose,
                              rso::host::Twist2D& cmd) override;
  void cancel() override;

  [[nodiscard]] const std::vector<Vec2>& path() const noexcept { return path_; }
  [[nodiscard]] std::uint32_t replans() const noexcept { return replans_; }
  [[nodiscard]] std::uint32_t total_replans() const noexcept { return total_replans_; }
  [[nodiscard]] std::size_t blocked_edges() const noexcept;
  [[nodiscard]] const std::vector<RoadmapNode>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<RoadmapEdge>& edges() const noexcept { return edges_; }

 private:
  bool plan(const rso::host::Pose2D& from, double now_s, long forced_start = -1,
            long excluded_start = -1);
  double remaining(const rso::host::Pose2D& pose) const;

  std::vector<RoadmapNode> nodes_;
  std::vector<RoadmapEdge> edges_;
  std::vector<double> blocked_until_s_;  // per edge
  RoadmapConfig cfg_;
  bool active_{false};
  bool need_plan_{false};
  bool aligning_{false};
  rso::host::Pose2D goal_{};
  std::vector<Vec2> path_{};
  std::vector<long> path_nodes_{};  // node index per path vertex, -1 for start/goal poses
  std::size_t seg_{0};
  double best_remaining_{1e18};
  double progress_since_s_{0.0};
  std::uint32_t replans_{0};
  std::uint32_t total_replans_{0};  // never reset (evaluation)
};

}  // namespace rso::sim

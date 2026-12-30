// Top-down map around the vehicle: each 0.5 m cell keeps the lowest and highest height of the points in it.
// Coordinates are in the PX4 local frame (north, east, metres), heights relative to the PX4 height estimate.
// The LiDAR does not see below 45 degrees, so the vehicle cannot see right under itself. The landing spot is
// therefore chosen from this map, built up while the vehicle approaches, and not from the current scan.
//
// Ground and obstacles are separated relative to the ground level of the search area, not at a fixed height
// (29.12.2026). The PX4 height estimate was off by 0.4 m with GNSS and by up to 0.9 m after GNSS loss. With a
// fixed 0.3 m limit flat ground was taken for obstacles and the vehicle could not find a landing spot and landed
// in a tree (Sorunlar_Gunlugu.md). Ground segmentation relative to the local lowest points is a common approach
// (e.g. ACZ-GSeg, GHySSeg). The map is unbounded: only observed cells are stored (the earlier fixed array covered
// 150 m around the take-off point).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <ostream>
#include <unordered_map>
#include <vector>

struct Point2 {
  double north, east;
};

class GroundMap {
public:
  // cell: edge length [m]
  explicit GroundMap(double cell) : cell_(cell) {}

  void add(double north, double east, double height) {
    auto &c   = cells_[key(north, east)];
    c.lowest  = std::min(c.lowest, static_cast<float>(height));
    c.highest = std::max(c.highest, static_cast<float>(height));
  }

  // Observed ground cell closest to target, within searchRadius, with no obstacle within clearance metres.
  std::optional<Point2> nearestFreeSpot(Point2 target, double searchRadius, double clearance) const {
    const auto ref = groundLevel(target, searchRadius + clearance);
    if (!ref) {
      return std::nullopt;
    }
    const int r = static_cast<int>(std::ceil(searchRadius / cell_));
    const int a = static_cast<int>(std::ceil(clearance / cell_));
    std::optional<Point2> best;
    double shortest = searchRadius;
    for (int di = -r; di <= r; ++di) {
      for (int dj = -r; dj <= r; ++dj) {
        const Point2 p{target.north + di * cell_, target.east + dj * cell_};
        const double d = std::hypot(p.north - target.north, p.east - target.east);
        if (d > shortest || !free(p, a, *ref)) {
          continue;
        }
        shortest = d;
        best     = centre(p);
      }
    }
    return best;
  }

  // Fallback: if no cell meets the clearance, the observed ground cell within searchRadius that is farthest from
  // the nearest obstacle. Ties go to the cell closer to target. The distance is capped at maxClearance. This is
  // the "if no spot meets the threshold, choose the lowest-risk one" approach of the emergency landing literature
  // (22.12.2026, Sorunlar_Gunlugu.md).
  struct OpenSpot {
    Point2 point;
    double clearance;  // [m] distance to the nearest obstacle cell
  };
  std::optional<OpenSpot> mostOpenSpot(Point2 target, double searchRadius, double maxClearance) const {
    const auto ref = groundLevel(target, searchRadius + maxClearance);
    if (!ref) {
      return std::nullopt;
    }
    const int r = static_cast<int>(std::ceil(searchRadius / cell_));
    const int a = static_cast<int>(std::ceil(maxClearance / cell_));
    std::optional<OpenSpot> best;
    double best_distance = 0.0;
    for (int di = -r; di <= r; ++di) {
      for (int dj = -r; dj <= r; ++dj) {
        const Point2 p{target.north + di * cell_, target.east + dj * cell_};
        const double d = std::hypot(p.north - target.north, p.east - target.east);
        if (d > searchRadius || !ground(p, *ref)) {
          continue;
        }
        const double cl = distanceToObstacle(p, a, *ref);
        if (!best || cl > best->clearance || (cl == best->clearance && d < best_distance)) {
          best          = OpenSpot{centre(p), cl};
          best_distance = d;
        }
      }
    }
    return best;
  }

  // Ground level of the area: a low percentile of the lowest points of the cells within radius. The minimum is not
  // used so that a few wrong low points do not pull the level down. If the level is farther than kAbsoluteLimit
  // from the PX4 zero (only branches and trunks seen), the ground counts as not observed.
  std::optional<double> groundLevel(Point2 centre, double radius) const {
    const int r = static_cast<int>(std::ceil(radius / cell_));
    std::vector<float> low;
    for (int di = -r; di <= r; ++di) {
      for (int dj = -r; dj <= r; ++dj) {
        if ((di * di + dj * dj) * cell_ * cell_ > radius * radius) {
          continue;
        }
        if (const auto *c = find({centre.north + di * cell_, centre.east + dj * cell_})) {
          low.push_back(c->lowest);
        }
      }
    }
    if (low.size() < kMinCells) {
      return std::nullopt;
    }
    const auto k = low.begin() + static_cast<std::ptrdiff_t>(kLowPercentile * static_cast<double>(low.size() - 1));
    std::nth_element(low.begin(), k, low.end());
    if (std::fabs(*k) > kAbsoluteLimit) {
      return std::nullopt;
    }
    return *k;
  }

  // For checking: one line per filled cell, "north,east,lowest,highest".
  void write(std::ostream &o) const {
    for (const auto &[k, v] : cells_) {
      const int64_t i = (k >> 32) - kOffset, j = (k & 0xffffffff) - kOffset;
      o << (i + 0.5) * cell_ << ',' << (j + 0.5) * cell_ << ',' << v.lowest << ',' << v.highest << '\n';
    }
  }

  // For tests: relative to the ground level within radius of p.
  bool hasObstacle(Point2 p, double radius = 5.0) const {
    const auto ref = groundLevel(p, radius);
    return ref && obstacle(p, *ref);
  }
  bool groundObserved(Point2 p, double radius = 5.0) const {
    const auto ref = groundLevel(p, radius);
    return ref && ground(p, *ref);
  }

private:
  static constexpr double kObstacle      = 0.6;   // [m] a point this much above the ground level is an obstacle
  static constexpr double kGround        = 0.3;   // [m] a cell whose lowest point is this close to the level is ground
  static constexpr double kLowPercentile = 0.05;  // low percentile for the ground level
  static constexpr size_t kMinCells      = 20;    // minimum filled cells for a ground level
  static constexpr double kAbsoluteLimit = 2.0;   // [m] level farther than this from the PX4 zero is not trusted

  struct Cell {
    float lowest  = std::numeric_limits<float>::infinity();
    float highest = -std::numeric_limits<float>::infinity();
  };

  // Cell indices are shifted by 2^30 and written into two 32-bit halves (±500 km with 0.5 m cells), no signed
  // overflow.
  static constexpr int64_t kOffset = int64_t{1} << 30;
  int64_t key(double north, double east) const {
    const int64_t i = static_cast<int64_t>(std::floor(north / cell_)) + kOffset;
    const int64_t j = static_cast<int64_t>(std::floor(east / cell_)) + kOffset;
    return (i << 32) | j;
  }
  const Cell *find(Point2 p) const {
    const auto it = cells_.find(key(p.north, p.east));
    return it == cells_.end() ? nullptr : &it->second;
  }
  bool obstacle(Point2 p, double ref) const {
    const auto *c = find(p);
    return c && c->highest > ref + kObstacle;
  }
  bool ground(Point2 p, double ref) const {
    const auto *c = find(p);
    return c && c->lowest < ref + kGround;
  }
  Point2 centre(Point2 p) const {
    return {(std::floor(p.north / cell_) + 0.5) * cell_, (std::floor(p.east / cell_) + 0.5) * cell_};
  }
  // The cell's ground must be observed and there must be no obstacle within a cells around it.
  bool free(Point2 p, int a, double ref) const {
    if (!ground(p, ref)) {
      return false;
    }
    for (int di = -a; di <= a; ++di) {
      for (int dj = -a; dj <= a; ++dj) {
        if (di * di + dj * dj <= a * a && obstacle({p.north + di * cell_, p.east + dj * cell_}, ref)) {
          return false;
        }
      }
    }
    return true;
  }

  // Distance to the nearest obstacle cell within a cells [m]. (a + 1) cells if there is none.
  double distanceToObstacle(Point2 p, int a, double ref) const {
    int shortest2 = (a + 1) * (a + 1);
    for (int di = -a; di <= a; ++di) {
      for (int dj = -a; dj <= a; ++dj) {
        const int k2 = di * di + dj * dj;
        if (k2 < shortest2 && obstacle({p.north + di * cell_, p.east + dj * cell_}, ref)) {
          shortest2 = k2;
        }
      }
    }
    return std::sqrt(static_cast<double>(shortest2)) * cell_;
  }

  double                            cell_;
  std::unordered_map<int64_t, Cell> cells_;
};

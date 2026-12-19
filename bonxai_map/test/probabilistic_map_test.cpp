#include "bonxai_map/probabilistic_map.hpp"

#include <gtest/gtest.h>

#include <unordered_map>
#include <unordered_set>
#include <vector>

using Bonxai::CoordT;
using Bonxai::ProbabilisticMap;

namespace {

const ProbabilisticMap::Options kDefaults{};
const int32_t kHitLog = kDefaults.prob_hit_log;
const int32_t kMissLog = kDefaults.prob_miss_log;

int32_t cellLog(ProbabilisticMap& map, int32_t x, int32_t y, int32_t z) {
  auto accessor = map.grid().createAccessor();
  const auto* cell = accessor.value({x, y, z}, false);
  return cell ? int32_t(cell->probability_log) : ProbabilisticMap::UnknownProbability;
}

using CellSet = std::unordered_set<CoordT>;

// every cell whose probability equals exactly one miss update
CellSet carvedCells(ProbabilisticMap& map) {
  CellSet out;
  map.grid().forEachCell([&](ProbabilisticMap::CellT& cell, const CoordT& coord) {
    if (cell.probability_log == kMissLog) {
      out.insert(coord);
    }
  });
  return out;
}

}  // namespace

// Regression: cells used to store a 4-bit update tag compared against a counter
// cycling 1,2,3. A cell whose last update was exactly 3 scans earlier aliased with
// the current counter and silently lost the new update - and, for hit endpoints,
// the whole carving ray of that endpoint.
TEST(ProbabilisticMap, UpdatesSurviveGapOfThreeScans) {
  ProbabilisticMap map(1.0);
  const Eigen::Vector3d origin(0.5, 0.5, 0.5);
  const std::vector<Eigen::Vector3d> scan = {{5.5, 0.5, 0.5}};
  // unrelated scan, far away from the first one
  const Eigen::Vector3d far_origin(100.5, 0.5, 0.5);
  const std::vector<Eigen::Vector3d> far_scan = {{100.5, 10.5, 0.5}};

  map.insertPointCloud(scan, origin, 999.0);          // scan 1: hit on (5,0,0)
  map.insertPointCloud(far_scan, far_origin, 999.0);  // scan 2
  map.insertPointCloud(far_scan, far_origin, 999.0);  // scan 3
  map.insertPointCloud(scan, origin, 999.0);          // scan 4: (5,0,0) again, gap of 3

  // the endpoint must accumulate both hits ...
  EXPECT_EQ(cellLog(map, 5, 0, 0), 2 * kHitLog);
  // ... and a cell along the carving ray both misses
  EXPECT_EQ(cellLog(map, 2, 0, 0), 2 * kMissLog);
}

// Within one scan a cell that is both a hit endpoint and a miss endpoint must end
// up occupied ("prefer occupied cells over free ones", like octomap), no matter in
// which order the points were added.
TEST(ProbabilisticMap, HitWinsOverMissRegardlessOfOrder) {
  const Eigen::Vector3d origin(0.5, 0.5, 0.5);
  const Eigen::Vector3d point(5.5, 0.5, 0.5);

  ProbabilisticMap miss_first(1.0);
  miss_first.addMissPoint(point);
  miss_first.addHitPoint(point);
  miss_first.updateFreeCells(origin);

  ProbabilisticMap hit_first(1.0);
  hit_first.addHitPoint(point);
  hit_first.addMissPoint(point);
  hit_first.updateFreeCells(origin);

  EXPECT_EQ(cellLog(miss_first, 5, 0, 0), kHitLog);
  EXPECT_EQ(cellLog(hit_first, 5, 0, 0), kHitLog);
}

// Free-space carving must visit EVERY voxel crossed by the segment from the sensor
// origin to the center of the endpoint voxel (endpoint excluded) - not the
// direction-dependent subset visited by an integer Bresenham line.
TEST(ProbabilisticMap, ExactRayVisitsEveryCrossedVoxel) {
  ProbabilisticMap map(1.0);
  const Eigen::Vector3d origin(0.5, 0.5, 0.5);
  const std::vector<Eigen::Vector3d> scan = {{10.5, 5.3, 0.5}};
  map.insertPointCloud(scan, origin, 999.0);

  // brute-force reference: dense sampling of the segment origin -> center of (10,5,0)
  const Eigen::Vector3d target(10.5, 5.5, 0.5);
  CellSet expected;
  const int steps = 200000;
  for (int i = 0; i <= steps; i++) {
    const Eigen::Vector3d p = origin + (target - origin) * (double(i) / steps);
    expected.insert(map.grid().posToCoord(p.x(), p.y(), p.z()));
  }
  expected.erase({10, 5, 0});  // the endpoint gets the hit, not a ray miss

  EXPECT_EQ(carvedCells(map), expected);
  // the legacy Bresenham visited only max(|dx|,|dy|,|dz|) = 10 cells
  EXPECT_GT(expected.size(), 10u);

  // the public helper exposes the same traversal
  std::vector<CoordT> ray;
  Bonxai::ComputeExactRay(origin, {0, 0, 0}, {10, 5, 0}, 1.0, ray);
  EXPECT_EQ(CellSet(ray.begin(), ray.end()), expected);
}

// The legacy integer Bresenham stays available as an explicit opt-in.
TEST(ProbabilisticMap, ApproximateModeUsesLegacyBresenham) {
  ProbabilisticMap map(1.0);
  auto options = map.options();
  options.ray_mode = ProbabilisticMap::Options::RayMode::Approximate;
  map.setOptions(options);

  const Eigen::Vector3d origin(0.5, 0.5, 0.5);
  const std::vector<Eigen::Vector3d> scan = {{10.5, 5.3, 0.5}};
  map.insertPointCloud(scan, origin, 999.0);

  std::vector<CoordT> ray;
  Bonxai::ComputeRay({0, 0, 0}, {10, 5, 0}, ray);
  EXPECT_EQ(carvedCells(map), CellSet(ray.begin(), ray.end()));
}

// Points beyond max_range carve free space up to the clamped endpoint, which gets a
// miss (not a hit); the original endpoint stays untouched.
TEST(ProbabilisticMap, MaxRangePointsCarveWithoutHit) {
  ProbabilisticMap map(1.0);
  const Eigen::Vector3d origin(0.5, 0.5, 0.5);
  const std::vector<Eigen::Vector3d> scan = {{20.5, 0.5, 0.5}};
  map.insertPointCloud(scan, origin, 10.0);

  EXPECT_EQ(cellLog(map, 10, 0, 0), kMissLog);  // clamped endpoint: one miss
  EXPECT_EQ(cellLog(map, 5, 0, 0), kMissLog);   // along the ray
  EXPECT_EQ(cellLog(map, 20, 0, 0), ProbabilisticMap::UnknownProbability);
}

// A moved map used to keep an accessor on the grid it was moved from: its hits went there.
TEST(ProbabilisticMap, MovedMapWritesToItsOwnGrid) {
  ProbabilisticMap a(0.1);
  ProbabilisticMap b(std::move(a));
  std::vector<Bonxai::Point3D> points = {{1.05, 1.05, 1.05}, {2.05, 2.05, 2.05}};
  b.insertPointCloud(points, Bonxai::Point3D{0.05, 0.05, 0.05}, 50.0);

  std::vector<CoordT> occupied;
  b.getOccupiedVoxels(occupied);
  EXPECT_EQ(occupied.size(), 2u);
  EXPECT_TRUE(b.isOccupied(b.grid().posToCoord(1.05, 1.05, 1.05)));
  std::vector<CoordT> old;
  a.getOccupiedVoxels(old);
  EXPECT_TRUE(old.empty());
}

// getOccupiedVoxels returned the corner of each voxel, which posToCoord maps to the
// neighbouring voxel for some resolutions; the ROS topic that carries them is called "centers".
TEST(ProbabilisticMap, OccupiedVoxelPointsAreTheVoxelCentres) {
  for (double resolution : {0.05, 0.1, 0.2}) {
    ProbabilisticMap map(resolution);
    std::vector<Bonxai::Point3D> hits;
    for (int i = -300; i < 300; ++i) {
      hits.push_back({i * 0.0731, -i * 0.0517, i * 0.0113});
    }
    for (int scan = 0; scan < 3; ++scan) {
      map.insertPointCloud(hits, Bonxai::Point3D{0.0, 0.0, 0.0}, 100.0);
    }
    std::vector<CoordT> coords;
    map.getOccupiedVoxels(coords);
    std::vector<Bonxai::Point3D> points;
    map.getOccupiedVoxels(points);
    ASSERT_EQ(coords.size(), points.size());
    ASSERT_FALSE(coords.empty());
    for (size_t i = 0; i < coords.size(); ++i) {
      EXPECT_EQ(map.grid().posToCoord(points[i]), coords[i]);
      EXPECT_NEAR(points[i].x, (coords[i].x + 0.5) * resolution, 1e-9);
      EXPECT_NEAR(points[i].y, (coords[i].y + 0.5) * resolution, 1e-9);
      EXPECT_NEAR(points[i].z, (coords[i].z + 0.5) * resolution, 1e-9);
    }
  }
}

// The rays are marked in a scratch mask and applied afterwards: compare with the definition,
// one update per scan and touched cell, a hit before a miss.
TEST(ProbabilisticMap, EveryTouchedCellGetsOneUpdatePerScan) {
  using Mode = ProbabilisticMap::Options::RayMode;
  uint32_t seed = 1;
  auto random = [&seed](double range) {
    seed = seed * 1664525u + 1013904223u;
    return (double(seed >> 8) / double(1 << 24) * 2.0 - 1.0) * range;
  };
  for (Mode mode : {Mode::Exact, Mode::Approximate}) {
    const double resolution = 0.1;
    const double max_range = 6.0;
    ProbabilisticMap map(resolution);
    auto options = map.options();
    options.ray_mode = mode;
    map.setOptions(options);
    std::unordered_map<CoordT, int32_t> expected;

    for (int scan = 0; scan < 12; ++scan) {
      const Eigen::Vector3d origin(random(3.0), random(3.0), random(1.0));
      std::vector<Eigen::Vector3d> points;
      for (int i = 0; i < 300; ++i) {
        points.emplace_back(random(7.0), random(7.0), random(2.0));  // some beyond max_range
      }
      map.insertPointCloud(points, origin, max_range);

      CellSet hits, misses;
      for (const auto& p : points) {
        const Eigen::Vector3d ray = p - origin;
        const bool hit = ray.squaredNorm() < max_range * max_range;
        const Eigen::Vector3d end = hit ? p : origin + ray / ray.norm() * max_range;
        (hit ? hits : misses).insert(map.grid().posToCoord(end));
      }
      const CoordT from = map.grid().posToCoord(origin);
      CellSet ends = hits;
      ends.insert(misses.begin(), misses.end());
      auto visit = [&misses](const CoordT& coord) {
        misses.insert(coord);
        return true;
      };
      for (const auto& end : ends) {
        if (mode == Mode::Exact) {
          Bonxai::ExactRayIterator(origin, from, end, resolution, visit);
        } else {
          Bonxai::RayIterator(from, end, visit);
        }
      }
      for (const auto& coord : hits) {
        misses.erase(coord);
        auto& log = expected.try_emplace(coord, map.UnknownProbability).first->second;
        log = std::min(log + kHitLog, kDefaults.clamp_max_log);
      }
      for (const auto& coord : misses) {
        auto& log = expected.try_emplace(coord, map.UnknownProbability).first->second;
        log = std::max(log + kMissLog, kDefaults.clamp_min_log);
      }
    }

    size_t cells = 0;
    map.grid().forEachCell([&](ProbabilisticMap::CellT& cell, const CoordT& coord) {
      ++cells;
      EXPECT_EQ(cell.flags, ProbabilisticMap::CellT::kUnseen);
      const auto it = expected.find(coord);
      ASSERT_NE(it, expected.end());
      EXPECT_EQ(cell.probability_log, it->second);
    });
    EXPECT_EQ(cells, expected.size());
  }
}

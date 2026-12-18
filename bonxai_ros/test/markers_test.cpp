#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdio>
#include <map>
#include <random>
#include <set>

#include "bonxai_map/probabilistic_map.hpp"
#include "bonxai_markers.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"

using bonxai_server::MakeVoxelMarkers;
using visualization_msgs::msg::Marker;

namespace {
std_msgs::msg::ColorRGBA Color() {
  std_msgs::msg::ColorRGBA c;
  c.r = 1;
  c.a = 1;
  return c;
}

builtin_interfaces::msg::Time Stamp() {
  builtin_interfaces::msg::Time t;
  t.sec = 12;
  t.nanosec = 345;
  return t;
}

std::vector<geometry_msgs::msg::Point> ToPoints(const std::vector<Bonxai::Point3D>& v) {
  std::vector<geometry_msgs::msg::Point> out;
  for (const auto& p : v) {
    geometry_msgs::msg::Point q;
    q.x = p.x;
    q.y = p.y;
    q.z = p.z;
    out.push_back(q);
  }
  return out;
}
}  // namespace

// Every occupied voxel of a map built from a random scan appears in exactly one CUBE_LIST marker,
// at its exact centre, with the voxel size as edge: negative coordinates and chunking included.
TEST(Markers, EveryOccupiedVoxelAppearsOnceAtItsCentre) {
  for (double res : {0.05, 0.1, 0.25}) {
    for (size_t max_points : {size_t(1), size_t(7), size_t(1000), size_t(100000)}) {
      Bonxai::ProbabilisticMap map(res);
      std::mt19937 rng(42);
      std::uniform_real_distribution<double> u(-15.0, 15.0);
      std::vector<Bonxai::Point3D> hits;
      for (int i = 0; i < 1500; ++i) {
        hits.push_back({u(rng), u(rng), u(rng) / 3});
      }
      for (int i = 0; i < 3; ++i) {
        map.insertPointCloud(hits, Bonxai::Point3D{0.5, -0.5, 1.0}, 40.0);
      }
      std::vector<Bonxai::CoordT> coords;
      map.getOccupiedVoxels(coords);
      std::vector<Bonxai::Point3D> centres;
      map.getOccupiedVoxels(centres);
      ASSERT_GT(coords.size(), 100u);

      const auto array =
          MakeVoxelMarkers(ToPoints(centres), res, "map", Stamp(), Color(), max_points);

      ASSERT_FALSE(array.markers.empty());
      EXPECT_EQ(array.markers[0].action, Marker::DELETEALL);
      const size_t expected_markers = (coords.size() + max_points - 1) / max_points;
      ASSERT_EQ(array.markers.size(), 1 + expected_markers);

      std::map<std::array<int, 3>, int> seen;
      std::set<int> ids;
      for (size_t i = 1; i < array.markers.size(); ++i) {
        const Marker& m = array.markers[i];
        EXPECT_EQ(m.type, Marker::CUBE_LIST);
        EXPECT_EQ(m.action, Marker::ADD);
        EXPECT_EQ(m.header.frame_id, "map");
        EXPECT_EQ(m.header.stamp.sec, 12);
        EXPECT_EQ(m.header.stamp.nanosec, 345u);
        EXPECT_DOUBLE_EQ(m.scale.x, res);
        EXPECT_DOUBLE_EQ(m.scale.y, res);
        EXPECT_DOUBLE_EQ(m.scale.z, res);
        EXPECT_LE(m.points.size(), max_points);
        EXPECT_TRUE(ids.insert(m.id).second) << "duplicate id " << m.id;
        for (const auto& p : m.points) {
          const auto c = map.grid().posToCoord(p.x, p.y, p.z);
          // the point is the centre of its voxel, to rounding
          EXPECT_NEAR(p.x, (c.x + 0.5) * res, 1e-9);
          EXPECT_NEAR(p.y, (c.y + 0.5) * res, 1e-9);
          EXPECT_NEAR(p.z, (c.z + 0.5) * res, 1e-9);
          seen[{c.x, c.y, c.z}]++;
        }
      }
      // exactly the occupied voxels, once each
      ASSERT_EQ(seen.size(), coords.size());
      for (const auto& c : coords) {
        auto it = seen.find({c.x, c.y, c.z});
        ASSERT_TRUE(it != seen.end());
        EXPECT_EQ(it->second, 1);
      }
    }
  }
}

TEST(Markers, AnEmptyMapOnlyClearsTheDisplay) {
  const auto array = MakeVoxelMarkers({}, 0.1, "map", Stamp(), Color());
  ASSERT_EQ(array.markers.size(), 1u);
  EXPECT_EQ(array.markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(array.markers[0].header.frame_id, "map");
}

// The size of a marker in CDR, as it goes on the wire: 24 bytes per voxel, so 100000 voxels are
// about 2.4 MB and a marker would need 178 million voxels to reach the 2^32 bytes of a sequence.
TEST(Markers, SerializedSizeIsLinearAndFarFromTheLimit) {
  rclcpp::Serialization<visualization_msgs::msg::MarkerArray> serializer;
  size_t previous = 0;
  for (size_t n : {size_t(1000), size_t(100000), size_t(1000000)}) {
    std::vector<geometry_msgs::msg::Point> centres(n);
    const auto t0 = std::chrono::steady_clock::now();
    const auto array = MakeVoxelMarkers(centres, 0.1, "map", Stamp(), Color(), 100000);
    const auto t1 = std::chrono::steady_clock::now();
    rclcpp::SerializedMessage serialized;
    serializer.serialize_message(&array, &serialized);
    const auto t2 = std::chrono::steady_clock::now();
    const size_t bytes = serialized.size();
    printf(
        "%zu voxels, %zu markers: %zu bytes (%.1f per voxel), built in %.1f ms, serialized in %.1f "
        "ms\n",
        n, array.markers.size() - 1, bytes, double(bytes) / n,
        std::chrono::duration<double, std::milli>(t1 - t0).count(),
        std::chrono::duration<double, std::milli>(t2 - t1).count());
    EXPECT_GT(bytes, previous);
    EXPECT_LT(bytes, 24u * n + 1024u * (array.markers.size()));
    previous = bytes;
  }
}

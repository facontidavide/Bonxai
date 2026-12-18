#ifndef BONXAI_SERVER__BONXAI_MARKERS_HPP_
#define BONXAI_SERVER__BONXAI_MARKERS_HPP_

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace bonxai_server {

/**
 * The occupied voxels as markers that stock RViz2 draws as cubes, without a plugin and without
 * setting the size of a point cloud by hand.
 *
 * `centres` are the centres of the voxels (world coordinates). The array holds a DELETEALL marker,
 * so that the markers of a previous publication do not stay in the display, and then
 * CUBE_LIST markers of at most `max_points` cubes each: every voxel is in exactly one marker, as
 * a point at its centre, and every cube has the edge `voxel_size`.
 *
 * A marker is 24 bytes per voxel (three doubles) in CDR, so `max_points` = 100000 keeps each of
 * them near 2.4 MB, far from the 2^32 bytes that a sequence length can address.
 */
inline visualization_msgs::msg::MarkerArray MakeVoxelMarkers(
    const std::vector<geometry_msgs::msg::Point>& centres, double voxel_size,
    const std::string& frame_id, const builtin_interfaces::msg::Time& stamp,
    const std_msgs::msg::ColorRGBA& color, size_t max_points = 100000,
    const std::string& ns = "bonxai_occupied") {
  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray array;

  Marker clear;
  clear.header.frame_id = frame_id;
  clear.header.stamp = stamp;
  clear.ns = ns;
  clear.action = Marker::DELETEALL;
  array.markers.push_back(clear);

  max_points = std::max<size_t>(max_points, 1);
  int id = 0;
  for (size_t first = 0; first < centres.size(); first += max_points, ++id) {
    const size_t last = std::min(first + max_points, centres.size());
    Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = ns;
    marker.id = id;
    marker.type = Marker::CUBE_LIST;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = voxel_size;
    marker.color = color;
    marker.points.assign(centres.begin() + first, centres.begin() + last);
    array.markers.push_back(std::move(marker));
  }
  return array;
}

}  // namespace bonxai_server

#endif  // BONXAI_SERVER__BONXAI_MARKERS_HPP_

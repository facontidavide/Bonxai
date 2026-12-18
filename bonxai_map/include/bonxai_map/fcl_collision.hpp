/*
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

#pragma once

// Collision and distance queries between a Bonxai grid and an FCL collision object.
// Optional: nothing else in Bonxai includes this header, so FCL stays an optional dependency.
//
// An occupied cell with coordinates c is the closed cube [c*res, (c+1)*res]^3. The grid collides
// with a shape iff some occupied cube intersects the shape. The queries below are exact up to the
// tolerance of FCL's narrow phase, in two steps:
//
//  1. Candidates. The shape lies inside its world AABB (computed here from the geometry and the
//     current transform, not FCL's cached one), so a cube that does not intersect the AABB
//     cannot intersect the shape. Only the cells whose cube touches the AABB are visited (walking
//     the leaf blocks that overlap the AABB, not the whole grid). The range is widened by one cell
//     on each side, so a rounding error at a cell border can add a candidate but never drop one.
//  2. Narrow phase. fcl::collide / fcl::distance between the shape and one fcl::Box of the cell
//  size.
//
// So the pruning drops no cell that touches the shape. The narrow phase decides near-touching
// cases within its tolerance (GJK, about 1e-6 by default), in either direction. Distance: if the
// shape is at distance d from some cube, that cube touches the AABB inflated by d (each coordinate
// of a point at distance d from the shape is within d of the AABB). The search inflates the AABB by
// r, 2r, 4r ... and stops at the first radius for which the closest candidate is at distance <= r:
// no cube outside the inflated AABB can be closer.

#include <fcl/fcl.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>

#include "bonxai/bonxai.hpp"

namespace Bonxai {
namespace fcl_util {

/// Every cell is occupied (BinaryVoxelGrid, where a cell exists only when it is on).
struct AllOccupied {
  template <typename T>
  bool operator()(const T&) const {
    return true;
  }
};

/// Calls visit(coord) for every occupied cell whose cube may touch the box [lo, hi] (world
/// coordinates). The cells visited are a superset of the cells that touch it, never a subset.
/// visit returns false to stop the walk. Returns false if it was stopped.
template <typename DataT, typename Shape, typename Pred, typename Visit>
bool ForEachCandidate(
    const VoxelGrid<DataT, Shape>& grid, const Pred& occupied, const Eigen::Vector3d& lo,
    const Eigen::Vector3d& hi, const Visit& visit) {
  const double res = grid.voxelSize();
  constexpr double kLimit = 1.0e9;  // coordinates beyond this do not fit a CoordT anyway
  CoordT cmin, cmax;
  for (int i = 0; i < 3; ++i) {
    const double a = std::clamp(std::floor(lo[i] / res) - 1.0, -kLimit, kLimit);
    const double b = std::clamp(std::floor(hi[i] / res) + 1.0, -kLimit, kLimit);
    cmin[i] = static_cast<int32_t>(a);
    cmax[i] = static_cast<int32_t>(b);
  }
  const int lb = static_cast<int>(grid.leafBits());
  const int32_t lmask = (int32_t(1) << lb) - 1;
  const int64_t block = int64_t(1) << lb;

  auto in_range = [&](int32_t x, int32_t y, int32_t z) {
    return x >= cmin.x && x <= cmax.x && y >= cmin.y && y <= cmax.y && z >= cmin.z && z <= cmax.z;
  };

  // blocks to look up; if the box is larger than the occupied space, scan the grid instead
  const double nblocks = (double(cmax.x >> lb) - double(cmin.x >> lb) + 1.0) *
                         (double(cmax.y >> lb) - double(cmin.y >> lb) + 1.0) *
                         (double(cmax.z >> lb) - double(cmin.z >> lb) + 1.0);
  if (nblocks > 1.0e6) {
    bool go = true;
    grid.forEachCell([&](const DataT& cell, const CoordT& c) {
      if (go && in_range(c.x, c.y, c.z) && occupied(cell)) {
        go = visit(c);
      }
    });
    return go;
  }

  auto accessor = grid.createConstAccessor();
  for (int64_t bz = int64_t(cmin.z >> lb); bz <= int64_t(cmax.z >> lb); ++bz) {
    for (int64_t by = int64_t(cmin.y >> lb); by <= int64_t(cmax.y >> lb); ++by) {
      for (int64_t bx = int64_t(cmin.x >> lb); bx <= int64_t(cmax.x >> lb); ++bx) {
        const CoordT origin{int32_t(bx * block), int32_t(by * block), int32_t(bz * block)};
        const auto* leaf = accessor.getLeafGrid(origin);
        if (!leaf) {
          continue;
        }
        for (auto it = leaf->mask().beginOn(); it; ++it) {
          const uint32_t idx = *it;
          const int32_t x = origin.x + int32_t(idx & lmask);
          const int32_t y = origin.y + int32_t((idx >> lb) & lmask);
          const int32_t z = origin.z + int32_t((idx >> (2 * lb)) & lmask);
          if (!in_range(x, y, z)) {
            continue;
          }
          if constexpr (!std::is_same_v<DataT, EmptyVoxel>) {
            if (!occupied(leaf->cell(idx))) {
              continue;
            }
          }
          if (!visit(CoordT{x, y, z})) {
            return false;
          }
        }
      }
    }
  }
  return true;
}

/// The cube of a cell, as an FCL object: a box of the cell size at the cell centre.
template <typename S = double>
inline fcl::Transform3<S> CellTransform(const CoordT& c, double res) {
  fcl::Transform3<S> tf = fcl::Transform3<S>::Identity();
  tf.translation() << S((c.x + 0.5) * res), S((c.y + 0.5) * res), S((c.z + 0.5) * res);
  return tf;
}

/// The world AABB of the object, from its geometry and its transform now, as FCL's computeAABB()
/// does. object.getAABB() is a cache: after setTransform() without computeAABB() it is the box of
/// the old pose, and the pruning would then drop the cells the object really touches.
/// For a rotation the box is that of the bounding sphere, which holds for any rotation.
template <typename S>
inline fcl::AABB<S> WorldAABB(const fcl::CollisionObject<S>& object) {
  const fcl::CollisionGeometry<S>& geometry = *object.collisionGeometry();
  const fcl::Transform3<S>& tf = object.getTransform();
  if (tf.linear().isIdentity()) {
    return fcl::translate(geometry.aabb_local, fcl::Vector3<S>(tf.translation()));
  }
  const fcl::Vector3<S> center = tf * geometry.aabb_center;
  const fcl::Vector3<S> delta = fcl::Vector3<S>::Constant(geometry.aabb_radius);
  return fcl::AABB<S>(center - delta, center + delta);
}

/// True iff an occupied cell intersects the object. `occupied(const DataT&)` says which cells
/// count (ProbabilisticMap: probability above the threshold); omit it for a BinaryVoxelGrid.
template <typename S, typename DataT, typename Shape, typename Pred = AllOccupied>
bool Collide(
    const VoxelGrid<DataT, Shape>& grid, const fcl::CollisionObject<S>& object,
    const Pred& occupied = Pred()) {
  const double res = grid.voxelSize();
  const fcl::AABB<S> box = WorldAABB(object);
  const S edge = static_cast<S>(res);
  const fcl::Box<S> cube(edge, edge, edge);
  fcl::CollisionRequest<S> request;  // one contact is enough: the first hit stops the walk
  bool hit = false;
  ForEachCandidate(
      grid, occupied, box.min_.template cast<double>(), box.max_.template cast<double>(),
      [&](const CoordT& c) {
        fcl::CollisionResult<S> result;
        fcl::collide(
            &cube, CellTransform<S>(c, res), object.collisionGeometry().get(),
            object.getTransform(), request, result);
        hit = result.isCollision();
        return !hit;
      });
  return hit;
}

/// Distance from the object to the nearest occupied cell, 0 if they touch or overlap, and
/// max_distance if no occupied cell is within it.
template <typename S, typename DataT, typename Shape, typename Pred = AllOccupied>
S Distance(
    const VoxelGrid<DataT, Shape>& grid, const fcl::CollisionObject<S>& object, S max_distance,
    const Pred& occupied = Pred()) {
  if (Collide<S>(grid, object, occupied)) {
    return S(0);
  }
  const double res = grid.voxelSize();
  const fcl::AABB<S> box = WorldAABB(object);
  const S edge = static_cast<S>(res);
  const fcl::Box<S> cube(edge, edge, edge);
  fcl::DistanceRequest<S> request;
  for (double r = std::min<double>(2.0 * res, max_distance);; r *= 2.0) {
    r = std::min<double>(r, max_distance);
    const Eigen::Vector3d pad = Eigen::Vector3d::Constant(r);
    double best = std::numeric_limits<double>::infinity();
    ForEachCandidate(
        grid, occupied, box.min_.template cast<double>() - pad,
        box.max_.template cast<double>() + pad, [&](const CoordT& c) {
          fcl::DistanceResult<S> result;
          fcl::distance(
              &cube, CellTransform<S>(c, res), object.collisionGeometry().get(),
              object.getTransform(), request, result);
          best = std::min<double>(best, result.min_distance);
          return true;
        });
    if (best <= r) {
      return S(std::max(best, 0.0));
    }
    if (r >= max_distance) {
      return max_distance;
    }
  }
}

}  // namespace fcl_util
}  // namespace Bonxai

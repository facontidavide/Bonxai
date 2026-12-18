#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "bonxai/bonxai.hpp"

TEST(VoxelGridValueSegfaultTest, AccessWithNullPtrInitially) {
  std::unique_ptr<Bonxai::VoxelGrid<int>> grid;
  grid = std::make_unique<Bonxai::VoxelGrid<int>>(1.0);

  auto accessor = grid->createAccessor();

  Bonxai::CoordT coord{10, 10, 10};

  // Cell doesn't exist, so we expect a nullptr.
  int* ptr1 = accessor.value(coord, false);
  EXPECT_EQ(ptr1, nullptr);

  // prev_leaf_ptr_ is nullptr now.

  Bonxai::CoordT coord2{11, 11, 11};
  // Create if is missing should create the cell and return a valid pointer even if prev_leaf_ptr is
  // currently null.
  int* ptr2 = accessor.value(coord2, true);
  ASSERT_NE(ptr2, nullptr);
  *ptr2 = 555;
}

TEST(VoxelGridSetCellOnTest, SetCellOnSegfaultWithNullPtrInitially) {
  std::unique_ptr<Bonxai::VoxelGrid<int>> grid;
  grid = std::make_unique<Bonxai::VoxelGrid<int>>(1.0);
  auto accessor = grid->createAccessor();

  // Define two coordinates that share the same inner_key.
  Bonxai::CoordT coord1{10, 10, 10};
  Bonxai::CoordT coord2{11, 11, 11};

  // Trigger a cache miss.
  int* ptr1 = accessor.value(coord1, false);
  EXPECT_EQ(ptr1, nullptr);

  // Attempt to set a cell ON in the same inner grid.
  int default_value = 777;
  bool was_on = accessor.setCellOn(coord2, default_value);

  // 5. Verify the state is now correct
  EXPECT_FALSE(was_on);

  int* ptr2 = accessor.value(coord2, false);
  ASSERT_NE(ptr2, nullptr);
  EXPECT_EQ(*ptr2, default_value);
}

// leaf_bits >= 4 puts Mask::words_ on the heap, where destroying the leaf twice
// was a double free. Meaningful under -fsanitize=address.
TEST(VoxelGridAllocatorTest, LargeLeafIsDestroyedExactlyOnce) {
  for (uint8_t leaf_bits : {3, 4, 5}) {
    Bonxai::VoxelGrid<int, Bonxai::DynamicShape> grid(1.0, 2, leaf_bits);
    auto accessor = grid.createAccessor();
    for (int i = 0; i < 128; ++i) {
      accessor.setValue({i, i * 2, i * 3}, i);
    }
    EXPECT_EQ(grid.activeCellsCount(), 128u);
    grid.clear(Bonxai::CLEAR_MEMORY);
    EXPECT_EQ(grid.activeCellsCount(), 0u);
  }
}

TEST(VoxelGridShapeTest, StaticAndDynamicShapesAgree) {
  Bonxai::VoxelGrid<int> with_static(1.0);
  Bonxai::VoxelGrid<int, Bonxai::DynamicShape> with_dynamic(1.0);

  auto static_accessor = with_static.createAccessor();
  auto dynamic_accessor = with_dynamic.createAccessor();
  for (int i = -20; i < 20; ++i) {
    for (int j = -20; j < 20; ++j) {
      static_accessor.setValue({i, j, i + j}, i * 31 + j);
      dynamic_accessor.setValue({i, j, i + j}, i * 31 + j);
    }
  }
  EXPECT_EQ(with_static.activeCellsCount(), with_dynamic.activeCellsCount());

  auto static_reader = with_static.createConstAccessor();
  auto dynamic_reader = with_dynamic.createConstAccessor();
  for (int i = -20; i < 20; ++i) {
    for (int j = -20; j < 20; ++j) {
      const int* a = static_reader.value({i, j, i + j});
      const int* b = dynamic_reader.value({i, j, i + j});
      ASSERT_NE(a, nullptr);
      ASSERT_NE(b, nullptr);
      EXPECT_EQ(*a, *b);
    }
  }

  EXPECT_THROW((Bonxai::VoxelGrid<int>(1.0, 3, 4)), std::runtime_error);
  EXPECT_NO_THROW((Bonxai::VoxelGrid<int, Bonxai::DynamicShape>(1.0, 3, 4)));
}

// Negative coordinates exercise the sign bits of the key masking, which is easy
// to get wrong and which nothing else here covers.
TEST(VoxelGrid, NegativeAndFarCoordinates) {
  Bonxai::VoxelGrid<int> grid(0.1);
  auto accessor = grid.createAccessor();

  std::vector<Bonxai::CoordT> coords;
  for (int x : {-1000, -33, -32, -31, -1, 0, 1, 31, 32, 33, 1000}) {
    for (int y : {-33, -1, 0, 1, 33}) {
      coords.push_back({x, y, -x});
    }
  }
  coords.push_back({-2000000, 2000000, -2000000});

  int value = 0;
  for (const auto& coord : coords) {
    accessor.setValue(coord, value++);
  }
  EXPECT_EQ(grid.activeCellsCount(), coords.size());

  auto reader = grid.createConstAccessor();
  value = 0;
  for (const auto& coord : coords) {
    const int* found = reader.value(coord);
    ASSERT_NE(found, nullptr) << coord.x << " " << coord.y << " " << coord.z;
    EXPECT_EQ(*found, value++);
  }
}

// forEachCell rebuilds each coordinate from the root key and the two indices.
TEST(VoxelGrid, ForEachCellReportsTheOriginalCoordinates) {
  Bonxai::VoxelGrid<int> grid(0.1);
  std::map<std::tuple<int, int, int>, int> written;
  {
    auto accessor = grid.createAccessor();
    int value = 0;
    for (int x = -20; x <= 20; x += 3) {
      for (int y = -20; y <= 20; y += 5) {
        for (int z = -20; z <= 20; z += 7) {
          accessor.setValue({x, y, z}, value);
          written[{x, y, z}] = value++;
        }
      }
    }
  }

  std::map<std::tuple<int, int, int>, int> visited;
  grid.forEachCell([&](int& value, const Bonxai::CoordT& coord) {
    visited[{coord.x, coord.y, coord.z}] = value;
  });
  EXPECT_EQ(visited, written);
}

TEST(VoxelGrid, SetCellOffKeepsTheValueButHidesTheCell) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto accessor = grid.createAccessor();
  const Bonxai::CoordT coord{4, 5, 6};

  accessor.setValue(coord, 42);
  EXPECT_TRUE(accessor.setCellOff(coord));
  EXPECT_FALSE(accessor.setCellOff(coord));
  EXPECT_EQ(accessor.value(coord), nullptr);
  EXPECT_EQ(grid.activeCellsCount(), 0u);

  // turning it back on counts as creating it, so the default is written
  EXPECT_FALSE(accessor.setCellOn(coord, 7));
  const int* value = accessor.value(coord);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 7);

  // whereas a cell that is already on keeps its value
  EXPECT_TRUE(accessor.setCellOn(coord, 11));
  EXPECT_EQ(*accessor.value(coord), 7);
}

TEST(VoxelGrid, ClearingKeepsTheGridUsable) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto fill = [&] {
    auto accessor = grid.createAccessor();
    for (int i = 0; i < 200; ++i) {
      accessor.setValue({i, -i, i * 2}, i);
    }
  };

  fill();
  EXPECT_EQ(grid.activeCellsCount(), 200u);

  grid.clear(Bonxai::SET_ALL_CELLS_OFF);
  EXPECT_EQ(grid.activeCellsCount(), 0u);
  fill();
  EXPECT_EQ(grid.activeCellsCount(), 200u);

  grid.clear(Bonxai::CLEAR_MEMORY);
  EXPECT_EQ(grid.activeCellsCount(), 0u);
  fill();
  EXPECT_EQ(grid.activeCellsCount(), 200u);

  auto reader = grid.createConstAccessor();
  for (int i = 0; i < 200; ++i) {
    const int* value = reader.value({i, -i, i * 2});
    ASSERT_NE(value, nullptr);
    EXPECT_EQ(*value, i);
  }
}

// releaseUnusedMemory drops leaves whose cells are all off, and hands their
// blocks back to the pool for the next grid to reuse.
TEST(VoxelGrid, ReleaseUnusedMemoryReclaimsEmptyLeaves) {
  Bonxai::VoxelGrid<int> grid(1.0);
  {
    auto accessor = grid.createAccessor();
    for (int i = 0; i < 500; ++i) {
      accessor.setValue({i * 8, 0, 0}, i);
    }
  }
  const size_t full = grid.memUsage();

  {
    auto accessor = grid.createAccessor();
    for (int i = 0; i < 500; ++i) {
      accessor.setCellOff({i * 8, 0, 0});
    }
  }
  grid.releaseUnusedMemory();

  EXPECT_EQ(grid.activeCellsCount(), 0u);
  EXPECT_LT(grid.memUsage(), full);
  EXPECT_TRUE(grid.rootMap().empty());

  // still usable through a fresh accessor
  auto accessor = grid.createAccessor();
  accessor.setValue({1, 2, 3}, 99);
  const int* value = accessor.value({1, 2, 3});
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 99);
}

TEST(BinaryVoxelGrid, TracksOccupancyWithoutValues) {
  Bonxai::BinaryVoxelGrid grid(0.5);
  auto accessor = grid.createAccessor();

  EXPECT_FALSE(accessor.setCellOn({1, 2, 3}));
  EXPECT_TRUE(accessor.setCellOn({1, 2, 3}));
  EXPECT_EQ(grid.activeCellsCount(), 1u);

  auto reader = grid.createConstAccessor();
  EXPECT_TRUE(reader.isCellOn({1, 2, 3}));
  EXPECT_FALSE(reader.isCellOn({1, 2, 4}));

  EXPECT_TRUE(accessor.setCellOff({1, 2, 3}));
  EXPECT_EQ(grid.activeCellsCount(), 0u);
}

TEST(VoxelGrid, PosToCoordAndBack) {
  const double resolution = 0.05;
  Bonxai::VoxelGrid<int> grid(resolution);

  // a point inside a voxel maps to that voxel, and the voxel maps back to its
  // lower corner
  EXPECT_EQ(grid.posToCoord(0.0, 0.0, 0.0), (Bonxai::CoordT{0, 0, 0}));
  EXPECT_EQ(grid.posToCoord(0.049, 0.0, 0.0), (Bonxai::CoordT{0, 0, 0}));
  EXPECT_EQ(grid.posToCoord(0.051, 0.0, 0.0), (Bonxai::CoordT{1, 0, 0}));
  // floor, not truncation: negatives round away from zero
  EXPECT_EQ(grid.posToCoord(-0.001, -0.049, -0.051), (Bonxai::CoordT{-1, -1, -2}));

  const auto pos = grid.coordToPos({3, -4, 5});
  EXPECT_DOUBLE_EQ(pos.x, 3 * resolution);
  EXPECT_DOUBLE_EQ(pos.y, -4 * resolution);
  EXPECT_DOUBLE_EQ(pos.z, 5 * resolution);
}

//----------------------------------------------------------------
// Accessors cache the inner/leaf nodes they visited last. clear(CLEAR_MEMORY)
// and releaseUnusedMemory() free those nodes, so the cache must be dropped:
// otherwise the accessor dereferences freed memory. See issue #52.
//----------------------------------------------------------------

TEST(VoxelGridStaleCache, AccessorSurvivesClearMemory) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto accessor = grid.createAccessor();

  const Bonxai::CoordT coord{7, 2, 3};
  accessor.setValue(coord, 1);
  ASSERT_EQ(grid.activeCellsCount(), 1u);

  // frees every inner and leaf node, while the accessor still caches this coordinate
  grid.clear(Bonxai::CLEAR_MEMORY);
  ASSERT_EQ(grid.activeCellsCount(), 0u);

  accessor.setValue(coord, 42);
  int* value = accessor.value(coord, false);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 42);
  EXPECT_EQ(grid.activeCellsCount(), 1u);
}

TEST(VoxelGridStaleCache, AccessorSurvivesReleaseUnusedMemory) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto accessor = grid.createAccessor();

  const Bonxai::CoordT coord{7, 2, 3};
  accessor.setValue(coord, 1);
  accessor.setCellOff(coord);
  // the leaf is entirely OFF now, so it is released
  grid.releaseUnusedMemory();

  accessor.setValue(coord, 42);
  int* value = accessor.value(coord, false);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 42);
  EXPECT_EQ(grid.activeCellsCount(), 1u);
}

TEST(VoxelGridStaleCache, AccessorSetCellOnSurvivesClearMemory) {
  Bonxai::BinaryVoxelGrid grid(1.0);
  auto accessor = grid.createAccessor();

  const Bonxai::CoordT coord{7, 2, 3};
  accessor.setCellOn(coord);
  grid.clear(Bonxai::CLEAR_MEMORY);

  EXPECT_FALSE(accessor.isCellOn(coord));
  accessor.setCellOn(coord);
  EXPECT_TRUE(accessor.isCellOn(coord));
  EXPECT_EQ(grid.activeCellsCount(), 1u);
}

TEST(VoxelGridStaleCache, ConstAccessorSurvivesClearMemory) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto writer = grid.createAccessor();
  const Bonxai::CoordT coord{7, 2, 3};
  writer.setValue(coord, 1);

  auto reader = grid.createConstAccessor();
  ASSERT_NE(reader.value(coord), nullptr);

  grid.clear(Bonxai::CLEAR_MEMORY);

  EXPECT_EQ(reader.value(coord), nullptr);
  EXPECT_FALSE(reader.isCellOn(coord));
  EXPECT_EQ(reader.getLeafGrid(coord), nullptr);
  EXPECT_EQ(reader.lastInnerGrid(), nullptr);
  EXPECT_EQ(reader.lastLeafGrid(), nullptr);
}

TEST(VoxelGridStaleCache, ConstAccessorDoesNotCacheAMiss) {
  Bonxai::VoxelGrid<int> grid(1.0);
  const Bonxai::CoordT coord{7, 2, 3};

  auto reader = grid.createConstAccessor();
  // the cell does not exist yet: the miss must not be cached
  EXPECT_EQ(reader.value(coord), nullptr);
  EXPECT_FALSE(reader.isCellOn(coord));

  auto writer = grid.createAccessor();
  writer.setValue(coord, 42);

  const int* value = reader.value(coord);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 42);
  EXPECT_TRUE(reader.isCellOn(coord));
}

// An accessor that cached a missing leaf must see it once another accessor creates it: it
// used to keep the miss, and setCellOff() did nothing.
TEST(VoxelGridStaleCache, AccessorSetCellOffSeesALeafCreatedByAnother) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto first = grid.createAccessor();
  auto second = grid.createAccessor();
  const Bonxai::CoordT coord{0, 0, 0};

  EXPECT_EQ(first.value(coord), nullptr);
  second.setValue(coord, 5);
  EXPECT_TRUE(first.setCellOff(coord));
  EXPECT_FALSE(grid.createConstAccessor().isCellOn(coord));
}

TEST(VoxelGridStaleCache, AccessorReadAfterWriteIsConsistent) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto accessor = grid.createAccessor();
  const Bonxai::CoordT coord{7, 2, 3};

  // the read-only methods are inherited from ConstAccessor, which keeps its own cache
  const Bonxai::VoxelGrid<int>::ConstAccessor& reader = accessor;

  // read of a missing cell, through the ConstAccessor part of the cache
  EXPECT_FALSE(accessor.isCellOn(coord));
  EXPECT_EQ(reader.value(coord), nullptr);

  // ... then a write through the Accessor part of the cache
  accessor.setValue(coord, 42);

  EXPECT_TRUE(accessor.isCellOn(coord));
  const int* value = reader.value(coord);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 42);
}

// The accessors cache a raw pointer to the InnerGrid stored in the root map, so the
// container must not move its elements when a new root is inserted. CoordMap allocates
// every value on its own and does not, but this is worth pinning: it rules out the flat
// hash maps, whose whole point is to move their values around.
TEST(VoxelGridRootMap, InnerGridsAreNotMovedByInsertion) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto accessor = grid.createAccessor();

  const Bonxai::CoordT first{0, 0, 0};
  accessor.setValue(first, 42);
  // this is exactly the pointer that an Accessor caches
  const auto* first_inner = &(grid.rootMap().find(grid.getRootKey(first))->second);

  // enough roots to force the container to grow several times
  for (int i = 1; i < 10000; ++i) {
    accessor.setValue({i * 32, 0, 0}, i);
  }

  const auto* first_inner_now = &(grid.rootMap().find(grid.getRootKey(first))->second);
  EXPECT_EQ(first_inner, first_inner_now) << "the root map moved an InnerGrid on insertion";

  // and every value is still readable
  auto reader = grid.createConstAccessor();
  const int* value = reader.value(first);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 42);
  for (int i = 1; i < 10000; ++i) {
    const int* cell = reader.value({i * 32, 0, 0});
    ASSERT_NE(cell, nullptr) << "missing cell for i = " << i;
    EXPECT_EQ(*cell, i);
  }
}

// Code that goes through rootMap() changes the map behind the accessors' back, erasing
// and inserting roots other than the ones they cached: they must find what is left. Erasing
// a root that an accessor cached is not supported, see VoxelGrid::rootMap().
TEST(VoxelGridRootMap, AccessorsSurviveChangesToOtherRoots) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto writer = grid.createAccessor();
  for (int i = 0; i < 10; ++i) {
    writer.setValue({i * 32, 0, 0}, i);
  }
  // a reader that caches the last root
  auto reader = grid.createConstAccessor();
  ASSERT_NE(reader.value({9 * 32, 0, 0}), nullptr);

  ASSERT_EQ(grid.rootMap().erase(grid.getRootKey({0, 0, 0})), 1u);
  // another leaf of the last root
  writer.setValue({9 * 32 + 8, 0, 0}, 90);
  const int* value = reader.value({9 * 32 + 8, 0, 0});
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 90);

  // a new root
  const Bonxai::CoordT new_root{-32, 0, 0};
  grid.rootMap().try_emplace(grid.getRootKey(new_root), grid.innetBits());
  EXPECT_EQ(reader.value({9 * 32 + 16, 0, 0}), nullptr);
  writer.setValue({9 * 32 + 16, 0, 0}, 91);
  value = reader.value({9 * 32 + 16, 0, 0});
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 91);
  for (int i = 1; i < 10; ++i) {
    const int* cell = reader.value({i * 32, 0, 0});
    ASSERT_NE(cell, nullptr) << "missing cell for i = " << i;
    EXPECT_EQ(*cell, i);
  }
  EXPECT_EQ(reader.value({0, 0, 0}), nullptr);
}

// releaseUnusedMemory() erases the empty roots, and a root map may fill the holes with
// other roots, as unordered_dense's maps do: every accessor must drop the pointers it
// cached, and then find exactly what is left.
TEST(VoxelGridRootMap, AccessorsSurviveReleasingManyRoots) {
  Bonxai::VoxelGrid<int> grid(1.0);
  auto writer = grid.createAccessor();
  // one cell in each of 100 roots, 32 voxels apart
  for (int i = 0; i < 100; ++i) {
    writer.setValue({i * 32, 0, 0}, i);
  }
  // a reader that caches the last root: the one that such a map would move first
  auto reader = grid.createConstAccessor();
  ASSERT_NE(reader.value({99 * 32, 0, 0}), nullptr);

  // empty every even root, then release them
  for (int i = 0; i < 100; i += 2) {
    writer.setCellOff({i * 32, 0, 0});
  }
  grid.releaseUnusedMemory();
  ASSERT_EQ(grid.rootMap().size(), 50u);

  for (int i = 0; i < 100; ++i) {
    const int* value = reader.value({i * 32, 0, 0});
    if (i % 2 == 0) {
      EXPECT_EQ(value, nullptr) << "released root " << i;
    } else {
      ASSERT_NE(value, nullptr) << "missing root " << i;
      EXPECT_EQ(*value, i);
    }
  }
  // and writing through the old accessors reaches the same cells
  writer.setValue({99 * 32, 0, 0}, 1000);
  const int* updated = reader.value({99 * 32, 0, 0});
  ASSERT_NE(updated, nullptr);
  EXPECT_EQ(*updated, 1000);
}

// std::hash<CoordT>, for the containers of the users: VoxelGrid's root map has its own.
// It must keep enough entropy to address a large number of root nodes.
TEST(CoordHash, DoesNotCollapseOnLargeGrids) {
  const std::hash<Bonxai::CoordT> hasher;

  const auto distinct_hashes = [&](int32_t min, int32_t max, int32_t min_z, int32_t max_z,
                                   size_t mask = ~size_t(0)) {
    std::unordered_set<size_t> hashes;
    for (int32_t x = min; x < max; ++x) {
      for (int32_t y = min; y < max; ++y) {
        for (int32_t z = min_z; z < max_z; ++z) {
          hashes.insert(hasher({x * 32, y * 32, z * 32}) & mask);
        }
      }
    }
    return hashes.size();
  };
  // not exactly n: a 32 bits size_t can't avoid a few birthday collisions
  const auto almost_all = [](size_t n) { return n - n / 1000; };

  // the root keys of a 100 x 100 x 30 grid of root nodes: 300k of them.
  // The truncated hash used to collapse them onto ~4k distinct values
  EXPECT_GE(distinct_hashes(0, 100, 0, 30), almost_all(300000));

  // a grid that crosses zero: sign extending the coordinates gave only 29226 distinct
  // values for the first one
  EXPECT_GE(distinct_hashes(-18, 18, -18, 18), almost_all(46656));
  EXPECT_GE(distinct_hashes(-50, 50, -15, 15), almost_all(300000));

  // and the low bits alone are as good as the rest: a container with a power of two
  // buckets may use nothing else. Random values would give 261k distinct ones out of
  // 2^20 here; OpenVDB's hash left the lowest 5 bits of root keys at zero, and gave 32768
  EXPECT_GE(distinct_hashes(-50, 50, -15, 15, (size_t(1) << 20) - 1), 250000u);
}

// The leaves of a grid of trivial cells come from its pool, and give their block back to it
// when freed: after the grid moved, the pool is elsewhere (#71).
TEST(VoxelGridMove, MovedGridFreesItsLeaves) {
  auto a = std::make_unique<Bonxai::VoxelGrid<int>>(1.0);
  {
    auto accessor = a->createAccessor();
    for (int i = 0; i < 1000; ++i) {
      accessor.setValue({i * 8, 0, 0}, i);
    }
  }
  Bonxai::VoxelGrid<int> b = std::move(*a);
  a.reset();  // the moved-from grid is gone before b frees anything
  b.releaseUnusedMemory();
  auto accessor = b.createAccessor();
  for (int i = 0; i < 500; ++i) {
    accessor.setCellOff({i * 8, 0, 0});
  }
  b.releaseUnusedMemory();
  EXPECT_EQ(b.activeCellsCount(), 500u);

  Bonxai::VoxelGrid<int> c(1.0);
  c = std::move(b);
  c.clear(Bonxai::CLEAR_MEMORY);
  EXPECT_EQ(c.activeCellsCount(), 0u);
}

// A move assignment destroys the nodes of the destination, which its accessors may have
// cached, and gives the source's nodes away from under its own accessors.
TEST(VoxelGridMove, AccessorsDropTheirCacheWhenTheGridMoves) {
  Bonxai::VoxelGrid<int> a(1.0);
  Bonxai::VoxelGrid<int> b(1.0);
  const Bonxai::CoordT coord{3, 4, 5};
  a.createAccessor().setValue(coord, 1);
  b.createAccessor().setValue(coord, 2);

  auto reader_a = a.createConstAccessor();
  auto reader_b = b.createConstAccessor();
  ASSERT_EQ(*reader_a.value(coord), 1);
  ASSERT_EQ(*reader_b.value(coord), 2);

  b = std::move(a);
  // b's own leaf is gone: its reader must find a's
  const int* value = reader_b.value(coord);
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(*value, 1);
  // a no longer owns that leaf: its reader must not reach it
  EXPECT_EQ(reader_a.value(coord), nullptr);

  auto reader_c = b.createConstAccessor();
  ASSERT_NE(reader_c.value(coord), nullptr);
  Bonxai::VoxelGrid<int> c = std::move(b);
  EXPECT_EQ(reader_c.value(coord), nullptr);
  EXPECT_EQ(*c.createConstAccessor().value(coord), 1);
}

TEST(VoxelGrid, AVoxelSizeThatIsNotPositiveAndFiniteIsRejected) {
  for (double bad :
       {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(Bonxai::VoxelGrid<int> grid(bad), std::runtime_error) << bad;
  }
  EXPECT_NO_THROW(Bonxai::VoxelGrid<int> grid(1e-6));
}

// The accepted voxel sizes are [r_min, DBL_MAX], r_min the smallest double whose inverse is finite
// (a subnormal, about 5.6e-309). Below it 1/r is infinite and the origin maps to NaN.
TEST(VoxelGrid, AVoxelSizeWhoseInverseIsNotFiniteIsRejected) {
  double r_min = 1.0 / std::numeric_limits<double>::max();
  while (std::isfinite(1.0 / std::nextafter(r_min, 0.0))) {
    r_min = std::nextafter(r_min, 0.0);
  }
  while (!std::isfinite(1.0 / r_min)) {
    r_min = std::nextafter(r_min, 1.0);
  }
  const double below = std::nextafter(r_min, 0.0);
  ASSERT_TRUE(std::isfinite(1.0 / r_min));
  ASSERT_FALSE(std::isfinite(1.0 / below));
  EXPECT_NO_THROW(Bonxai::VoxelGrid<int> grid(r_min)) << r_min;
  EXPECT_THROW(Bonxai::VoxelGrid<int> grid(below), std::runtime_error) << below;
  EXPECT_THROW(Bonxai::VoxelGrid<int> grid(1e-310), std::runtime_error);
  EXPECT_THROW(
      Bonxai::VoxelGrid<int> grid(std::numeric_limits<double>::denorm_min()), std::runtime_error);
  EXPECT_NO_THROW(Bonxai::VoxelGrid<int> grid(std::numeric_limits<double>::min()));
  EXPECT_NO_THROW(Bonxai::VoxelGrid<int> grid(std::numeric_limits<double>::max()));
  std::printf("smallest accepted voxel size: %.17g (%a)\n", r_min, r_min);
}

namespace {
struct alignas(64) OverAligned {
  float values[16];
};
}  // namespace

// The pooled leaves came from new char[], aligned to 16: a cell type with a bigger alignment
// was read and written misaligned.
TEST(VoxelGridAllocatorTest, CellsOfAnOverAlignedTypeAreAligned) {
  Bonxai::VoxelGrid<OverAligned> grid(0.1);
  auto accessor = grid.createAccessor();
  for (int i = 0; i < 2000; ++i) {
    OverAligned cell{};
    accessor.setValue({i * 8, 0, 0}, cell);  // one leaf each
    const OverAligned* p = accessor.value({i * 8, 0, 0});
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(p) % alignof(OverAligned), 0u);
  }
}

#include "bonxai/serialization.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <sstream>
#include <vector>

#include "bonxai/bonxai.hpp"

namespace {

struct Sample {
  Bonxai::CoordT coord;
  int value;
};

// Deliberately integer coordinates, including negatives and coordinates far
// from the origin, so that no floating point rounding enters the comparison.
std::vector<Sample> MakeSamples() {
  std::vector<Sample> samples;
  int value = 0;
  for (int x = -40; x <= 40; x += 3) {
    for (int y = -40; y <= 40; y += 7) {
      for (int z = -40; z <= 40; z += 11) {
        samples.push_back({{x, y, z}, value++});
      }
    }
  }
  samples.push_back({{100000, -100000, 50000}, value++});
  return samples;
}

template <typename GridT>
void Fill(GridT& grid, const std::vector<Sample>& samples) {
  auto accessor = grid.createAccessor();
  for (const auto& sample : samples) {
    accessor.setValue(sample.coord, sample.value);
  }
}

template <typename GridT>
void ExpectHolds(GridT& grid, const std::vector<Sample>& samples) {
  auto accessor = grid.createConstAccessor();
  for (const auto& sample : samples) {
    const int* value = accessor.value(sample.coord);
    ASSERT_NE(value, nullptr) << sample.coord.x << " " << sample.coord.y << " " << sample.coord.z;
    EXPECT_EQ(*value, sample.value);
  }
  EXPECT_EQ(grid.activeCellsCount(), samples.size());
}

template <typename GridT>
std::string ToString(const GridT& grid) {
  std::ostringstream out(std::ios::binary);
  Bonxai::Serialize(out, grid);
  return out.str();
}

Bonxai::HeaderInfo ReadHeader(std::istream& input) {
  char header[256];
  input.getline(header, 256);
  return Bonxai::GetHeaderInfo(header);
}

}  // namespace

TEST(Serialization, RoundTripWithTheDefaultShape) {
  const auto samples = MakeSamples();
  Bonxai::VoxelGrid<int> grid(0.1);
  Fill(grid, samples);

  std::istringstream input(ToString(grid), std::ios::binary);
  const auto info = ReadHeader(input);
  EXPECT_EQ(info.inner_bits, grid.innetBits());
  EXPECT_EQ(info.leaf_bits, grid.leafBits());
  EXPECT_DOUBLE_EQ(info.resolution, grid.voxelSize());

  auto restored = Bonxai::Deserialize<int>(input, info);
  ExpectHolds(restored, samples);
}

// The shape of a grid read back from a file comes from its header, so it is not
// known when the code is compiled. This is what DynamicShape exists for, and
// why Deserialize defaults to it.
TEST(Serialization, RoundTripWithANonDefaultShape) {
  const auto samples = MakeSamples();
  for (const auto [inner_bits, leaf_bits] :
       {std::pair{1, 1}, std::pair{2, 3}, std::pair{3, 4}, std::pair{4, 2}, std::pair{2, 5}}) {
    Bonxai::VoxelGrid<int, Bonxai::DynamicShape> grid(0.1, inner_bits, leaf_bits);
    Fill(grid, samples);

    std::istringstream input(ToString(grid), std::ios::binary);
    const auto info = ReadHeader(input);
    EXPECT_EQ(int(info.inner_bits), inner_bits);
    EXPECT_EQ(int(info.leaf_bits), leaf_bits);

    auto restored = Bonxai::Deserialize<int>(input, info);
    EXPECT_EQ(restored.innetBits(), uint32_t(inner_bits));
    EXPECT_EQ(restored.leafBits(), uint32_t(leaf_bits));
    ExpectHolds(restored, samples);
  }
}

TEST(Serialization, ReadingIntoAMatchingStaticShapeWorks) {
  const auto samples = MakeSamples();
  Bonxai::VoxelGrid<int, Bonxai::StaticShape<3, 4>> grid(0.1, 3, 4);
  Fill(grid, samples);

  std::istringstream input(ToString(grid), std::ios::binary);
  auto restored = Bonxai::Deserialize<int, Bonxai::StaticShape<3, 4>>(input, ReadHeader(input));
  ExpectHolds(restored, samples);
}

TEST(Serialization, ReadingIntoAContradictoryStaticShapeThrows) {
  Bonxai::VoxelGrid<int, Bonxai::DynamicShape> grid(0.1, 3, 4);
  Fill(grid, MakeSamples());
  std::istringstream input(ToString(grid), std::ios::binary);
  EXPECT_THROW(
      (Bonxai::Deserialize<int, Bonxai::StaticShape<2, 3>>(input, ReadHeader(input))),
      std::runtime_error);
}

TEST(Serialization, TheDataTypeIsChecked) {
  Bonxai::VoxelGrid<int> grid(0.1);
  Fill(grid, MakeSamples());

  std::istringstream input(ToString(grid), std::ios::binary);
  EXPECT_THROW(Bonxai::Deserialize<float>(input, ReadHeader(input)), std::runtime_error);
}

TEST(Serialization, AnEmptyGridRoundTrips) {
  Bonxai::VoxelGrid<int> grid(0.25);
  std::istringstream input(ToString(grid), std::ios::binary);
  auto restored = Bonxai::Deserialize<int>(input, ReadHeader(input));
  EXPECT_EQ(restored.activeCellsCount(), 0u);
}

namespace {
std::string ReadHeaderLine(std::istream& input) {
  std::string header;
  std::getline(input, header);
  return header;
}

namespace a_namespace_with_a_long_name_to_push_the_header_past_256_bytes_and_then_some_more::
    and_another_nested_one_that_goes_on_and_on_and_on {
struct AStructWhoseNameKeepsGoingAndGoingAndGoingAndGoingAndGoingAndGoingAndGoingAndGoing {
  int value;
};
}  // namespace
   // a_namespace_with_a_long_name_to_push_the_header_past_256_bytes_and_then_some_more::and_another_nested_one_that_goes_on_and_on_and_on
}  // namespace

// The header is "Bonxai::VoxelGrid<type,inner,leaf>(resolution)": a comma in the type name
// moved every field, and std::array<float, 3> could not be read back.
TEST(Serialization, ATypeNameWithCommasRoundTrips) {
  using Cell = std::array<float, 3>;
  Bonxai::VoxelGrid<Cell> grid(0.1);
  grid.createAccessor().setValue({1, -2, 3}, Cell{1.f, 2.f, 3.f});

  std::istringstream input(ToString(grid), std::ios::binary);
  const auto info = Bonxai::GetHeaderInfo(ReadHeaderLine(input));
  EXPECT_EQ(info.inner_bits, 2);
  EXPECT_EQ(info.leaf_bits, 3);
  auto restored = Bonxai::Deserialize<Cell>(input, info);
  const Cell* value = restored.createConstAccessor().value({1, -2, 3});
  ASSERT_NE(value, nullptr);
  EXPECT_EQ((*value)[2], 3.f);
}

// The header went through sprintf into a char[256]: a long type name overflowed the stack.
TEST(Serialization, ALongTypeNameFitsTheHeader) {
  using Cell = a_namespace_with_a_long_name_to_push_the_header_past_256_bytes_and_then_some_more::
      and_another_nested_one_that_goes_on_and_on_and_on::
          AStructWhoseNameKeepsGoingAndGoingAndGoingAndGoingAndGoingAndGoingAndGoingAndGoing;
  Bonxai::VoxelGrid<Cell> grid(0.1);
  grid.createAccessor().setValue({1, 2, 3}, Cell{42});

  std::istringstream input(ToString(grid), std::ios::binary);
  const std::string header = ReadHeaderLine(input);
  EXPECT_GT(header.size(), 256u);
  auto restored = Bonxai::Deserialize<Cell>(input, Bonxai::GetHeaderInfo(header));
  const Cell* value = restored.createConstAccessor().value({1, 2, 3});
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(value->value, 42);
}

TEST(Serialization, AMalformedHeaderThrows) {
  for (const char* header :
       {"", "Bonxai::VoxelGrid<", "Bonxai::VoxelGrid<int>", "Bonxai::VoxelGrid<int,2,3>",
        "Bonxai::VoxelGrid<int,2,3>(", "Bonxai::VoxelGrid<int,2>(0.1)",
        "Bonxai::VoxelGrid<,2,3>(0.1)x"}) {
    EXPECT_ANY_THROW(Bonxai::GetHeaderInfo(header)) << header;
  }
}

// The resolution was written with 6 decimals.
TEST(Serialization, TheResolutionIsReadBackExactly) {
  for (double resolution : {0.05, 0.1, 0.0123456789, 1.0 / 3.0, 1e-7, 12345.6789012345}) {
    Bonxai::VoxelGrid<int> grid(resolution);
    std::istringstream input(ToString(grid), std::ios::binary);
    const auto info = Bonxai::GetHeaderInfo(ReadHeaderLine(input));
    EXPECT_EQ(info.resolution, resolution);
    auto restored = Bonxai::Deserialize<int>(input, info);
    EXPECT_EQ(restored.voxelSize(), resolution);
  }
}

// A stream that ends early used to give a grid anyway, built from uninitialized reads.
TEST(Serialization, ATruncatedStreamThrows) {
  Bonxai::VoxelGrid<int> grid(0.1);
  Fill(grid, MakeSamples());
  const std::string full = ToString(grid);
  const size_t header_size = full.find('\n') + 1;
  for (size_t cut = header_size; cut < full.size(); cut += 5) {
    std::istringstream input(full.substr(0, cut), std::ios::binary);
    const auto info = Bonxai::GetHeaderInfo(ReadHeaderLine(input));
    EXPECT_THROW(Bonxai::Deserialize<int>(input, info), std::runtime_error) << "cut at " << cut;
  }
}

TEST(Serialization, ACorruptRootCountThrowsWhenTheStreamEnds) {
  Bonxai::VoxelGrid<int> grid(0.1);
  Fill(grid, MakeSamples());
  std::string bytes = ToString(grid);
  const uint32_t huge = 0xFFFFFFF0u;
  std::memcpy(&bytes[bytes.find('\n') + 1], &huge, sizeof(huge));
  std::istringstream input(bytes, std::ios::binary);
  const auto info = Bonxai::GetHeaderInfo(ReadHeaderLine(input));
  EXPECT_THROW(Bonxai::Deserialize<int>(input, info), std::runtime_error);
}

TEST(Serialization, ACorruptHeaderThrows) {
  for (const char* header :
       {"Bonxai::VoxelGrid<int,40,3>(0.1)", "Bonxai::VoxelGrid<int,2,300>(0.1)",
        "Bonxai::VoxelGrid<int,0,3>(0.1)", "Bonxai::VoxelGrid<int,2,8>(0.1)",
        "Bonxai::VoxelGrid<int,2,3>(0)", "Bonxai::VoxelGrid<int,2,3>(-1)",
        "Bonxai::VoxelGrid<int,2,3>(nan)", "Bonxai::VoxelGrid<int,2,3>(inf)"}) {
    std::istringstream input(std::string(16, '\0'), std::ios::binary);
    EXPECT_ANY_THROW(Bonxai::Deserialize<int>(input, Bonxai::GetHeaderInfo(header))) << header;
  }
}

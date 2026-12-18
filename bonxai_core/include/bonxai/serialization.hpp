#pragma once

#include <stdio.h>

#include <cmath>
#include <cstring>
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>

#include "bonxai/bonxai.hpp"

#ifdef __GNUG__
#include <cxxabi.h>

#include <cstdlib>
#include <memory>
#endif

namespace Bonxai {
/**
 * Serialize a grid to ostream. Easy :)
 */
template <typename DataT, typename Shape>
inline void Serialize(std::ostream& out, const VoxelGrid<DataT, Shape>& grid);

struct HeaderInfo {
  std::string type_name;
  int inner_bits = 0;
  int leaf_bits = 0;
  double resolution = 0;
};

/**
 * @brief GetHeaderInfo is used to recover informations from the header of a
 * file/stream
 *
 * @param header  first line of the file
 */
inline HeaderInfo GetHeaderInfo(std::string header);

/**
 * @brief Deserialize create a grid. Note that template arguments need to be
 * consistent with HeaderInfo
 *
 * The shape defaults to DynamicShape because the branching factors come from
 * the header and need not be the compile-time defaults. Pass a StaticShape
 * explicitly when the shape is known, to get the faster index arithmetic; the
 * header is then checked against it and a mismatch throws.
 */
template <typename DataT, typename Shape = DynamicShape>
inline VoxelGrid<DataT, Shape> Deserialize(std::istream& input, HeaderInfo info);

//---------------------------------------------------------
namespace details {
#ifdef __GNUG__
inline std::string demangle(const char* name) {
  int status = -4;  // some arbitrary value to eliminate the compiler warning

  std::unique_ptr<char, void (*)(void*)> res{
      abi::__cxa_demangle(name, NULL, NULL, &status), std::free};
  return (status == 0) ? res.get() : name;
}

#else

// does nothing if not g++
inline std::string demangle(const char* name) {
  return name;
}
#endif

}  // namespace details

// "%f" keeps 6 decimals: 0.0123456789 came back as 0.012346 and 1e-7 as 0. 17 digits are
// enough to read back the same double.
inline std::string FormatResolution(double resolution) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.17g", resolution);
  return buffer;
}

template <typename T>
inline void Write(std::ostream& out, const T& val) {
  static_assert(std::is_trivially_copyable_v<T>, "Must be trivially copyable");
  out.write(reinterpret_cast<const char*>(&val), sizeof(T));
}

template <typename DataT, typename Shape>
inline void Serialize(std::ostream& out, const VoxelGrid<DataT, Shape>& grid) {
  static_assert(std::is_trivially_copyable_v<DataT>, "DataT must be trivially copyable");

  const std::string type_name = details::demangle(typeid(DataT).name());

  const std::string header =
      "Bonxai::VoxelGrid<" + type_name + "," + std::to_string(grid.innetBits()) + "," +
      std::to_string(grid.leafBits()) + ">(" + FormatResolution(grid.voxelSize()) + ")\n";

  out.write(header.data(), header.size());

  //------------
  Write(out, uint32_t(grid.rootMap().size()));

  for (const auto& it : grid.rootMap()) {
    const CoordT& root_coord = it.first;
    Write(out, root_coord.x);
    Write(out, root_coord.y);
    Write(out, root_coord.z);

    const auto& inner_grid = it.second;
    for (size_t w = 0; w < inner_grid.mask().wordCount(); w++) {
      Write(out, inner_grid.mask().getWord(w));
    }
    for (auto inner = inner_grid.mask().beginOn(); inner; ++inner) {
      const uint32_t inner_index = *inner;
      const auto& leaf_grid = *(inner_grid.cell(inner_index));

      for (size_t w = 0; w < leaf_grid.mask().wordCount(); w++) {
        Write(out, leaf_grid.mask().getWord(w));
      }
      for (auto leaf = leaf_grid.mask().beginOn(); leaf; ++leaf) {
        const uint32_t leaf_index = *leaf;
        Write(out, leaf_grid.cell(leaf_index));
      }
    }
  }
}

template <typename T>
inline T Read(std::istream& input) {
  T out{};
  static_assert(std::is_trivially_copyable_v<T>, "Must be trivially copyable");
  input.read(reinterpret_cast<char*>(&out), sizeof(T));
  if (!input) {
    throw std::runtime_error("Unexpected end of the stream while deserializing");
  }
  return out;
}

inline HeaderInfo GetHeaderInfo(std::string header) {
  const std::string expected_prefix = "Bonxai::VoxelGrid<";
  if (header.rfind(expected_prefix, 0) != 0) {
    throw std::runtime_error("Header wasn't recognized");
  }
  // The type name may contain commas (std::array<float, 3>): parse from the end.
  const size_t p5 = header.rfind(')');
  const size_t p4 = p5 == std::string::npos ? p5 : header.rfind('(', p5);
  const size_t p3 = p4 == std::string::npos ? p4 : header.rfind('>', p4);
  const size_t p2 = p3 == std::string::npos ? p3 : header.rfind(',', p3);
  const size_t p1 =
      p2 == std::string::npos || p2 == 0 ? std::string::npos : header.rfind(',', p2 - 1);
  if (p1 == std::string::npos || p1 <= expected_prefix.size()) {
    throw std::runtime_error("Header wasn't recognized");
  }
  auto part_type = header.substr(expected_prefix.size(), p1 - expected_prefix.size());
  auto part_ibits = header.substr(p1 + 1, p2 - p1 - 1);
  auto part_lbits = header.substr(p2 + 1, p3 - p2 - 1);
  auto part_res = header.substr(p4 + 1, p5 - p4 - 1);

  HeaderInfo info;
  info.type_name = part_type;
  info.inner_bits = std::stoi(part_ibits);
  info.leaf_bits = std::stoi(part_lbits);
  info.resolution = std::stod(part_res);

  return info;
}

template <typename DataT, typename Shape>
inline VoxelGrid<DataT, Shape> Deserialize(std::istream& input, HeaderInfo info) {
  std::string type_name = details::demangle(typeid(DataT).name());
  if (type_name != info.type_name) {
    throw std::runtime_error("DataT does not match");
  }

  // A corrupt header would otherwise reach a shift by 40 bits, or a division by zero.
  // 7 bits is the most that Grid represents (its dimension is a uint8_t).
  if (!(info.resolution > 0.0) || !std::isfinite(info.resolution) || info.inner_bits < 1 ||
      info.inner_bits > 7 || info.leaf_bits < 1 || info.leaf_bits > 7) {
    throw std::runtime_error("Invalid resolution or inner/leaf bits in the header");
  }

  //------------

  VoxelGrid<DataT, Shape> grid(info.resolution, info.inner_bits, info.leaf_bits);

  uint32_t root_count = Read<uint32_t>(input);

  for (size_t root_index = 0; root_index < root_count; root_index++) {
    CoordT root_coord;
    root_coord.x = Read<int32_t>(input);
    root_coord.y = Read<int32_t>(input);
    root_coord.z = Read<int32_t>(input);

    auto inner_it = grid.rootMap().find(root_coord);
    if (inner_it == grid.rootMap().end()) {
      inner_it =
          grid.rootMap()
              .insert({root_coord, typename VoxelGrid<DataT, Shape>::InnerGrid(info.inner_bits)})
              .first;
    }
    auto& inner_grid = inner_it->second;

    for (size_t w = 0; w < inner_grid.mask().wordCount(); w++) {
      uint64_t word = Read<uint64_t>(input);
      inner_grid.mask().setWord(w, word);
    }
    for (auto inner = inner_grid.mask().beginOn(); inner; ++inner) {
      auto& leaf_grid = inner_grid.cell(*inner);
      leaf_grid = grid.allocateLeafGrid();

      for (size_t w = 0; w < leaf_grid->mask().wordCount(); w++) {
        uint64_t word = Read<uint64_t>(input);
        leaf_grid->mask().setWord(w, word);
      }
      for (auto leaf = leaf_grid->mask().beginOn(); leaf; ++leaf) {
        const uint32_t leaf_index = *leaf;
        leaf_grid->cell(leaf_index) = Read<DataT>(input);
      }
    }
  }
  return grid;
}

}  // namespace Bonxai

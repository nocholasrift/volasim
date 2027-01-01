#ifndef VOLASIM_STANDALONE_DRONE_ID_H
#define VOLASIM_STANDALONE_DRONE_ID_H

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string_view>

namespace volasim {

// A --drone-id value: all of it a non-negative integer that fits a drone id.
// std::stoul would take "1abc" as 1, "-1" as a huge number, and a value past
// UINT32_MAX would wrap when narrowed, each picking some other drone.
inline std::optional<std::uint32_t> parseDroneId(std::string_view text) {
  std::uint32_t id    = 0;
  const char*   begin = text.data();
  const char* end = std::next(begin, static_cast<std::ptrdiff_t>(text.size()));
  const auto [ptr, error] = std::from_chars(begin, end, id);
  if (text.empty() || error != std::errc{} || ptr != end) {
    return std::nullopt;
  }
  return id;
}

}  // namespace volasim

#endif

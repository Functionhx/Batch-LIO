#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace batchlio {

// A packet-provided ring is untrusted input. Keep every array/vector access
// behind the same check so malformed PointCloud2 data is skipped, not indexed.
inline bool ValidScanRing(std::size_t ring, int scan_lines) {
    return scan_lines > 0 && ring < static_cast<std::size_t>(scan_lines);
}

// Split [0, point_count) into non-empty, contiguous ranges.  Clamping the
// requested count to the number of points guarantees complete coverage without
// empty subframes, division by zero, or dropped boundary points.
inline std::vector<std::pair<std::size_t, std::size_t>> EqualPointPartitions(
    std::size_t point_count, int requested_parts) {
    std::vector<std::pair<std::size_t, std::size_t>> ranges;
    if (point_count == 0 || requested_parts <= 0) return ranges;

    const std::size_t part_count = std::min(
        point_count, static_cast<std::size_t>(requested_parts));
    ranges.reserve(part_count);
    for (std::size_t part = 0; part < part_count; ++part) {
        const std::size_t begin = part * point_count / part_count;
        const std::size_t end = (part + 1U) * point_count / part_count;
        if (begin < end) ranges.emplace_back(begin, end);
    }
    return ranges;
}

}  // namespace batchlio

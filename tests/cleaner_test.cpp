#include <voxel_deghost/cleaner.hpp>

#include <iostream>
#include <limits>

namespace {
using voxel_deghost::Cleaner;
using voxel_deghost::Origin;
using voxel_deghost::Point;

constexpr Origin origin{.025, .025, .025};
constexpr Point near_point{1.025f, .025f, .025f, 1};
constexpr Point far_point{2.025f, .025f, .025f, 2};
constexpr std::int64_t tick = 100'000'000;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

bool contains(const Cleaner& c, const Point& point) {
  for (const auto& item : c.voxel_points()) {
    const auto& p = item.second;
    if (p.x == point.x && p.y == point.y && p.z == point.z && p.rgb == point.rgb) return true;
  }
  return false;
}

void threshold_and_no_refill() {
  Cleaner c;
  c.process(0, origin, {near_point});
  for (int i = 1; i <= 5; ++i) c.process(i * tick, origin, {far_point});
  check(contains(c, near_point), "Removed point before 0.5 seconds of free evidence");
  c.process(6 * tick, origin, {far_point});
  check(!contains(c, near_point) && contains(c, far_point) && c.erased_points() == 1,
        "Threshold did not remove only the prior near point");
  c.process(7 * tick, origin, {near_point}, true);
  check(!contains(c, near_point) && c.blocked_points() == 1,
        "Confirmed voxel was refilled after a discontinuity");
  Cleaner next_session;
  next_session.process(0, origin, {near_point});
  check(contains(next_session, near_point), "Free confirmation leaked into a new session");
}

void same_frame_hit_and_resets() {
  Cleaner c;
  c.process(0, origin, {near_point});
  for (int i = 1; i <= 5; ++i) c.process(i * tick, origin, {far_point});
  c.process(6 * tick, origin, {far_point, near_point});
  check(contains(c, near_point), "Hit did not win over free evidence in the same frame");
  for (int i = 7; i <= 11; ++i) c.process(i * tick, origin, {far_point});
  check(contains(c, near_point), "Hit failed to reset the previous run");
  c.process(12 * tick, origin, {});
  for (int i = 13; i <= 17; ++i) c.process(i * tick, origin, {far_point});
  check(contains(c, near_point), "Unobserved frame failed to reset the run");
  c.process(18 * tick, origin, {far_point}, true);
  for (int i = 19; i <= 22; ++i) c.process(i * tick, origin, {far_point});
  check(contains(c, near_point), "Known dropped frame failed to reset the run");
  c.process(23 * tick, origin, {far_point});
  check(!contains(c, near_point), "Free run did not restart after discontinuity");
}

void timestamp_gap() {
  for (bool at_limit : {false, true}) {
    Cleaner c;
    c.process(0, origin, {near_point});
    for (int i = 1; i <= 5; ++i) c.process(i * tick, origin, {far_point});
    c.process(5 * tick + Cleaner::max_frame_gap_ns - (at_limit ? 0 : 1),
              origin, {far_point});
    check(contains(c, near_point) == at_limit, "Incorrect 150 ms continuity boundary");
  }
}

void free_before_hit_and_negative_voxels() {
  Cleaner c;
  constexpr Point negative_near{-1.025f, .025f, .025f};
  constexpr Point negative_far{-2.025f, .025f, .025f};
  for (int i = 0; i <= 5; ++i) c.process(i * tick, origin, {negative_far});
  c.process(6 * tick, origin, {negative_near});
  check(contains(c, negative_far) && !contains(c, negative_near) && c.blocked_points() == 1,
        "Free-before-hit failed across negative voxel blocks");
}

void radius_and_invalid_points() {
  Cleaner c(.05, .6);
  c.process(0, origin, {near_point});
  const Point invalid{std::numeric_limits<float>::quiet_NaN(), 0, 0};
  for (int i = 1; i <= 7; ++i) c.process(i * tick, origin, {far_point, invalid});
  check(c.voxel_points().size() == 2 && contains(c, near_point) && contains(c, far_point),
        "Ray radius did not bound free evidence or invalid point was not skipped");
  check(c.confirmed_free_voxels() > 0, "Valid ray segment inside the radius was ignored");
}

void invalid_input() {
  auto rejects = [](auto operation) {
    try { operation(); } catch (const std::runtime_error&) { return true; }
    return false;
  };
  check(rejects([] { Cleaner c(0, 1); }), "Zero voxel size accepted");
  check(rejects([] { Cleaner c(.01, 10); }), "Invalid rolling-grid size accepted");
  Cleaner c;
  c.process(tick, origin, {near_point});
  check(rejects([&] { c.process(tick, origin, {}); }), "Duplicate timestamp accepted");
  check(rejects([&] { c.process(0, origin, {}); }), "Time reversal accepted");
  check(rejects([&] { c.process(2 * tick, {201, 0, 0}, {}); }), "Invalid origin accepted");
  c.process(2 * tick, origin, {});
  check(c.processed_frames() == 2, "Rejected frame mutated accepted frame count");
}
} // namespace

int main() {
  threshold_and_no_refill();
  same_frame_hit_and_resets();
  timestamp_gap();
  free_before_hit_and_negative_voxels();
  radius_and_invalid_points();
  invalid_input();
  std::cout << "Passed 6 synthetic behavior tests\n";
}

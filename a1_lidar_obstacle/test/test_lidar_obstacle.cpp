// Copyright 2026
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "a1_lidar_obstacle/cluster.hpp"
#include "a1_lidar_obstacle/ground.hpp"
#include "a1_lidar_obstacle/road_mask.hpp"
#include "a1_lidar_obstacle/shape.hpp"
#include "a1_lidar_obstacle/tracker.hpp"

using a1_lidar_obstacle::Footprint;
using a1_lidar_obstacle::P3;
using a1_lidar_obstacle::Point2;

namespace
{
// Two lanes side by side, 0..100 m along x, y 0..3.5 and 3.5..7.
std::vector<std::vector<Point2>> twoLanes()
{
  return {{{0, 0}, {100, 0}, {100, 3.5}, {0, 3.5}}, {{0, 3.5}, {100, 3.5}, {100, 7}, {0, 7}}};
}

std::vector<P3> box(double cx, double cy, double l, double w, double h, double yaw, double z0 = 0.0)
{
  std::vector<P3> pts;
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (double a = -l / 2; a <= l / 2 + 1e-9; a += 0.1) {
    for (double b = -w / 2; b <= w / 2 + 1e-9; b += 0.1) {
      for (double z = z0; z <= z0 + h + 1e-9; z += 0.2) {
        pts.push_back({static_cast<float>(cx + c * a - s * b), static_cast<float>(cy + s * a + c * b),
                       static_cast<float>(z)});
      }
    }
  }
  return pts;
}
}  // namespace

// ── road mask ────────────────────────────────────────────────────────────────
TEST(RoadMask, LanesAndMargin)
{
  a1_lidar_obstacle::RoadMask m(twoLanes(), 0.25, 0.5);
  EXPECT_TRUE(m.onRoad(50, 1.0));
  EXPECT_TRUE(m.onRoad(50, 6.0));
  EXPECT_TRUE(m.onRoad(50, -0.3));    // within the margin
  EXPECT_FALSE(m.onRoad(50, -1.0));
  EXPECT_FALSE(m.onRoad(50, 8.0));
  EXPECT_FALSE(m.onRoad(500, 1.0));   // off the raster
}

TEST(RoadMask, EdgeBandIsTheOuterEdgeOnly)
{
  a1_lidar_obstacle::RoadMask m(twoLanes(), 0.25, 0.5, 0.8);
  EXPECT_TRUE(m.atEdge(50, 0.3));     // inside the right edge
  EXPECT_TRUE(m.atEdge(50, -0.3));    // in the margin beyond it
  EXPECT_TRUE(m.atEdge(50, 6.7));     // the left edge
  EXPECT_FALSE(m.atEdge(50, 3.5));    // the line between the lanes is not an edge
  EXPECT_FALSE(m.atEdge(50, 2.0));
}

TEST(RoadMask, DeepInRoadIsInsideTheOuterEdge)
{
  a1_lidar_obstacle::RoadMask m(twoLanes(), 0.25, 0.5, 0.8, 0.5);
  ASSERT_TRUE(m.hasDeep());
  EXPECT_FALSE(m.deepInRoad(50, -0.3));   // in the margin: a bush leaning over the kerb
  EXPECT_FALSE(m.deepInRoad(50, 0.3));    // on the lane, but within 0.5 m of its edge
  EXPECT_TRUE(m.deepInRoad(50, 0.8));
  EXPECT_TRUE(m.deepInRoad(50, 3.5));     // between the lanes: no edge there
  EXPECT_FALSE(m.deepInRoad(50, 6.7));    // the left edge
  a1_lidar_obstacle::RoadMask off(twoLanes(), 0.25, 0.5, 0.8);
  EXPECT_FALSE(off.hasDeep());
  EXPECT_TRUE(off.deepInRoad(50, -0.3));  // not set up: everything passes
}

TEST(RoadMask, Empty)
{
  a1_lidar_obstacle::RoadMask m({}, 0.5, 0.5);
  EXPECT_TRUE(m.empty());
  EXPECT_FALSE(m.onRoad(0, 0));
}

// ── ground ───────────────────────────────────────────────────────────────────
TEST(Ground, FollowsASlope)
{
  // A road climbing 2 % (0.8 m over 40 m), a car on it 30 m ahead.
  std::vector<P3> pts;
  for (double x = 5; x < 45; x += 0.3) {
    for (double y = -5; y < 5; y += 0.3) {
      pts.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(0.02 * x)});
    }
  }
  const size_t n_ground = pts.size();
  for (auto p : box(30, 0, 4.5, 1.8, 1.4, 0.0, 0.6 + 0.3)) {
    pts.push_back(p);
  }
  a1_lidar_obstacle::GroundParams gp;
  const auto obs = a1_lidar_obstacle::splitGround(pts, gp);
  size_t ground_as_obstacle = 0, car_as_obstacle = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    (i < n_ground ? ground_as_obstacle : car_as_obstacle) += obs[i];
  }
  EXPECT_EQ(ground_as_obstacle, 0u);   // one plane would have called the far end 0.8 m high
  EXPECT_GT(car_as_obstacle, 0.8 * (pts.size() - n_ground));
}

TEST(Ground, OverhangDropped)
{
  std::vector<P3> pts;
  for (double x = 0; x < 10; x += 0.3) {
    for (double y = -3; y < 3; y += 0.3) {
      pts.push_back({static_cast<float>(x), static_cast<float>(y), 0.0f});
      pts.push_back({static_cast<float>(x), static_cast<float>(y), 4.0f});   // a sign gantry
    }
  }
  const auto obs = a1_lidar_obstacle::splitGround(pts, {});
  for (bool o : obs) {
    EXPECT_FALSE(o);
  }
}

// ── shape ────────────────────────────────────────────────────────────────────
TEST(Shape, OrientedFootprint)
{
  const Footprint f = a1_lidar_obstacle::footprint(box(10, 2, 4.6, 1.8, 1.5, 0.5));
  EXPECT_NEAR(f.x, 10, 0.05);
  EXPECT_NEAR(f.y, 2, 0.05);
  EXPECT_NEAR(f.length, 4.6, 0.15);
  EXPECT_NEAR(f.width, 1.8, 0.15);
  EXPECT_NEAR(std::remainder(f.yaw - 0.5, M_PI), 0.0, 0.03);
}

TEST(Shape, LShapeOfACarSeenAtTheCorner)
{
  // Only the rear and the right side of a 4.6 x 1.8 car turned 30 deg: the L a lidar sees.
  const double yaw = 30.0 * M_PI / 180.0, c = std::cos(yaw), s = std::sin(yaw);
  std::vector<P3> pts;
  for (double a = -2.3; a <= 2.3; a += 0.1) {         // right side (b = -0.9)
    pts.push_back({static_cast<float>(20 + c * a - s * -0.9), static_cast<float>(5 + s * a + c * -0.9), 0.5f});
  }
  for (double b = -0.9; b <= 0.9; b += 0.1) {         // rear (a = -2.3)
    pts.push_back({static_cast<float>(20 + c * -2.3 - s * b), static_cast<float>(5 + s * -2.3 + c * b), 0.5f});
  }
  const Footprint l = a1_lidar_obstacle::footprint(pts, true);
  EXPECT_NEAR(std::remainder(l.yaw - yaw, M_PI), 0.0, 0.02);
  EXPECT_NEAR(l.length, 4.6, 0.15);
  EXPECT_NEAR(l.width, 1.8, 0.15);
  EXPECT_NEAR(l.x, 20.0, 0.1);
  EXPECT_NEAR(l.y, 5.0, 0.1);
  const Footprint p = a1_lidar_obstacle::footprint(pts, false);   // the principal axes: off
  EXPECT_GT(std::abs(std::remainder(p.yaw - yaw, M_PI)), 0.05);
}

TEST(Shape, StructuresAndVehicles)
{
  a1_lidar_obstacle::ShapeParams sp;
  auto fp = [](double l, double w) {Footprint f; f.length = l; f.width = w; return f;};
  EXPECT_FALSE(a1_lidar_obstacle::isStructure(fp(4.6, 1.8), sp));    // car
  EXPECT_FALSE(a1_lidar_obstacle::isStructure(fp(12.0, 2.5), sp));   // bus
  EXPECT_FALSE(a1_lidar_obstacle::isStructure(fp(0.5, 0.4), sp));    // pedestrian
  EXPECT_TRUE(a1_lidar_obstacle::isStructure(fp(6.0, 0.2), sp));     // kerb line
  EXPECT_TRUE(a1_lidar_obstacle::isStructure(fp(14.0, 0.6), sp));    // barrier at a slant
  EXPECT_TRUE(a1_lidar_obstacle::isStructure(fp(25.0, 3.0), sp));    // longer than any vehicle
}

// ── tracker ──────────────────────────────────────────────────────────────────
namespace
{
Footprint at(double x, double y)
{
  Footprint f;
  f.x = x; f.y = y; f.length = 4.5; f.width = 1.8; f.z_max = 1.5;
  return f;
}
}  // namespace

TEST(Tracker, StandingStillIsZero)
{
  a1_lidar_obstacle::Tracker tr;
  std::mt19937 rng(1);
  std::normal_distribution<double> n(0.0, 0.15);   // centre jitter
  for (int k = 0; k < 50; ++k) {
    tr.step(0.1 * k, {at(20 + n(rng), 3 + n(rng))});
  }
  const auto c = tr.confirmed();
  ASSERT_EQ(c.size(), 1u);
  EXPECT_LT(c[0].speed(), 0.5);
}

TEST(Tracker, BornIsTheFirstDetection)
{
  a1_lidar_obstacle::Tracker tr;
  for (int k = 0; k < 10; ++k) {
    tr.step(5.0 + 0.1 * k, {at(20, 3)});
  }
  tr.step(6.0, {at(20, 3), at(40, 3)});
  ASSERT_EQ(tr.all().size(), 2u);
  EXPECT_DOUBLE_EQ(tr.all()[0].born, 5.0);
  EXPECT_DOUBLE_EQ(tr.all()[1].born, 6.0);
}

TEST(Tracker, MovingCarSpeed)
{
  a1_lidar_obstacle::Tracker tr;
  std::mt19937 rng(2);
  std::normal_distribution<double> n(0.0, 0.15);
  for (int k = 0; k < 50; ++k) {
    const double t = 0.1 * k;
    tr.step(t, {at(10 + 8.0 * t + n(rng), 3 + n(rng))});   // 8 m/s along x
  }
  const auto c = tr.confirmed();
  ASSERT_EQ(c.size(), 1u);
  EXPECT_NEAR(c[0].x(2), 8.0, 0.6);
  EXPECT_NEAR(c[0].x(3), 0.0, 0.6);
}

TEST(Tracker, ABoxThatChangesSizeIsTrustedLess)
{
  // A parked car, 4.5 x 1.8 m. For five frames it is seen joined with its neighbour: the box is
  // 3 m longer and its centre 1.5 m further along. The peak speed read from that:
  auto peak = [](double size_trust) {
      a1_lidar_obstacle::TrackerParams tp;
      tp.size_trust = size_trust;
      a1_lidar_obstacle::Tracker tr(tp);
      double worst = 0.0;
      for (int k = 0; k < 60; ++k) {
        Footprint f = at(10, 3);
        if (k >= 30 && k < 35) {f.x += 1.5; f.length += 3.0;}
        tr.step(0.1 * k, {f});
        if (!tr.confirmed().empty()) worst = std::max(worst, tr.confirmed()[0].speed());
      }
      return worst;
    };
  EXPECT_GT(peak(0.0), 1.5);                 // off: the jump reads as over 5 km/h (1.77 m/s)
  EXPECT_LT(peak(0.5), 0.65 * peak(0.0));    // on: 1.02 m/s
}

TEST(Tracker, ConfirmCoastAndDrop)
{
  a1_lidar_obstacle::TrackerParams tp;
  a1_lidar_obstacle::Tracker tr(tp);
  tr.step(0.0, {at(0, 0)});
  tr.step(0.1, {at(0, 0)});
  EXPECT_TRUE(tr.confirmed().empty());           // two hits: not yet
  tr.step(0.2, {at(0, 0)});
  ASSERT_EQ(tr.confirmed().size(), 1u);
  const int id = tr.confirmed()[0].id;
  for (int k = 0; k < tp.max_misses; ++k) {
    tr.step(0.3 + 0.1 * k, {});
    ASSERT_EQ(tr.confirmed().size(), 1u);        // coasting
  }
  tr.step(0.3 + 0.1 * tp.max_misses, {at(0, 0)});
  ASSERT_EQ(tr.confirmed().size(), 1u);
  EXPECT_EQ(tr.confirmed()[0].id, id);           // picked up again, same id
  for (int k = 0; k <= tp.max_misses; ++k) {
    tr.step(1.0 + 0.1 * k, {});
  }
  EXPECT_TRUE(tr.confirmed().empty());
}

TEST(Tracker, TwoCarsKeepTheirIds)
{
  a1_lidar_obstacle::Tracker tr;
  for (int k = 0; k < 30; ++k) {
    const double t = 0.1 * k;
    tr.step(t, {at(10 + 5 * t, 0), at(30 - 5 * t, 3.5)});   // passing each other, 3.5 m apart
  }
  const auto c = tr.confirmed();
  ASSERT_EQ(c.size(), 2u);
  for (const auto & t : c) {
    EXPECT_NEAR(std::abs(t.x(2)), 5.0, 0.6);
    EXPECT_NEAR(t.x(2) > 0 ? t.x(1) : t.x(1) - 3.5, 0.0, 0.3);   // each still in its lane
  }
}

TEST(Tracker, MotionAcrossTheBoxIsNotBelieved)
{
  a1_lidar_obstacle::Track tr;
  tr.length = 4.5; tr.width = 1.8; tr.yaw = 0.0;
  tr.x << 0, 0, 5.0, 0.0;                       // along its length
  EXPECT_TRUE(a1_lidar_obstacle::plausibleMotion(tr));
  tr.x << 0, 0, -5.0, 0.5;                      // backwards along it: fine too
  EXPECT_TRUE(a1_lidar_obstacle::plausibleMotion(tr));
  tr.x << 0, 0, 0.0, 5.0;                       // sideways: a structure sliding past
  EXPECT_FALSE(a1_lidar_obstacle::plausibleMotion(tr));
  tr.length = 0.6; tr.width = 0.5;              // a person: not judged
  EXPECT_TRUE(a1_lidar_obstacle::plausibleMotion(tr));
}

TEST(Tracker, HeadingFollowsTheMotion)
{
  a1_lidar_obstacle::Track tr;
  tr.length = 2.0; tr.width = 1.0; tr.yaw = 0.5 * M_PI;   // a car's rear face: its long side across
  tr.x << 0, 0, 8.0, 0.0;                                 // driving along +x
  a1_lidar_obstacle::orientFromMotion(tr);
  EXPECT_TRUE(tr.oriented);
  EXPECT_NEAR(tr.yaw, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(tr.length, 1.0);                       // swapped: length along the heading
  EXPECT_DOUBLE_EQ(tr.width, 2.0);

  tr.length = 4.5; tr.width = 1.8; tr.yaw = 0.1;          // seen from the side, axis about right
  tr.x << 0, 0, -5.0, 0.0;                                // but going the other way
  a1_lidar_obstacle::orientFromMotion(tr);
  EXPECT_NEAR(std::abs(tr.yaw), M_PI, 1e-9);              // sign resolved, no swap
  EXPECT_DOUBLE_EQ(tr.length, 4.5);

  tr.yaw = 0.3; tr.x << 0, 0, 0.4, 0.0;                   // too slow: the axis stays
  a1_lidar_obstacle::orientFromMotion(tr);
  EXPECT_FALSE(tr.oriented);
  EXPECT_DOUBLE_EQ(tr.yaw, 0.3);
}

TEST(Tracker, MovingOnlyAfterTheSpeedLasts)
{
  a1_lidar_obstacle::MovingGate g;              // 2 m/s (0.7 small) for 1 s
  a1_lidar_obstacle::Track car;
  car.id = 1; car.length = 4.5; car.width = 1.8;
  double t = 100.0;
  car.x << 0, 0, 3.0, 0.0;                      // a burst of 0.5 s: a parked car's centre shifting
  for (int i = 0; i < 5; ++i, t += 0.1) EXPECT_FALSE(g.moving(car, t));
  car.x << 0, 0, 0.3, 0.0;
  EXPECT_FALSE(g.moving(car, t)); t += 0.1;
  car.x << 0, 0, 3.0, 0.0;                      // the clock started again: 1 s from here
  for (int i = 0; i < 10; ++i, t += 0.1) EXPECT_FALSE(g.moving(car, t));
  EXPECT_TRUE(g.moving(car, t)); t += 0.1;
  car.x << 0, 0, 1.5, 0.0;                      // slower, above half the limit: still moving
  EXPECT_TRUE(g.moving(car, t)); t += 0.1;
  car.x << 0, 0, 0.8, 0.0;                      // under half: standing
  EXPECT_FALSE(g.moving(car, t));

  a1_lidar_obstacle::Track person;
  person.id = 2; person.length = 0.6; person.width = 0.5;
  person.x << 0, 0, 1.2, 0.0;                   // walking: under the cars' limit, above its own
  t = 200.0;
  for (int i = 0; i < 10; ++i, t += 0.1) EXPECT_FALSE(g.moving(person, t));
  EXPECT_TRUE(g.moving(person, t));

  g.min_time = 0.0;                             // off: everything is believed
  car.x << 0, 0, 0.1, 0.0;
  EXPECT_TRUE(g.moving(car, t));
}

// The reference: every pair of points, joined when within the tolerance.
static std::vector<std::vector<int>> clustersByPairs(
  const std::vector<a1_lidar_obstacle::P3> & pts, double tol, int min_size, int max_size)
{
  const int n = static_cast<int>(pts.size());
  std::vector<int> parent(n);
  for (int i = 0; i < n; ++i) parent[i] = i;
  const auto root = [&parent](int i) {while (parent[i] != i) i = parent[i] = parent[parent[i]]; return i;};
  const float tol2 = static_cast<float>(tol * tol);
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      const float dx = pts[i].x - pts[j].x, dy = pts[i].y - pts[j].y, dz = pts[i].z - pts[j].z;
      if (dx * dx + dy * dy + dz * dz <= tol2) parent[root(i)] = root(j);
    }
  }
  std::vector<std::vector<int>> by_root(n), out;
  for (int i = 0; i < n; ++i) by_root[root(i)].push_back(i);
  for (auto & c : by_root) {
    if (static_cast<int>(c.size()) >= min_size && static_cast<int>(c.size()) <= max_size) out.push_back(c);
  }
  std::sort(out.begin(), out.end(), [](const std::vector<int> & a, const std::vector<int> & b) {
      return a.size() != b.size() ? a.size() > b.size() : a.front() < b.front();
    });
  return out;
}

TEST(Cluster, SameAsEveryPair)
{
  using a1_lidar_obstacle::P3;
  std::mt19937 rng(7);
  for (int round = 0; round < 30; ++round) {
    // blobs of different sizes and spreads over a road-sized area, plus loose points: some
    // blobs touch, some are a little more or less than the tolerance apart
    std::uniform_real_distribution<float> where(-20.0f, 20.0f), high(-1.0f, 2.0f), loose(-25.0f, 25.0f);
    std::vector<P3> pts;
    for (int b = 0; b < 25; ++b) {
      const float cx = where(rng), cy = where(rng) * 0.3f, cz = high(rng);
      std::normal_distribution<float> spread(0.0f, 0.2f + 0.15f * static_cast<float>(b % 5));
      const int count = 5 + 20 * (b % 7);
      for (int i = 0; i < count; ++i) pts.push_back({cx + spread(rng), cy + spread(rng), cz + 0.5f * spread(rng)});
    }
    for (int i = 0; i < 300; ++i) pts.push_back({loose(rng), loose(rng) * 0.3f, high(rng)});
    const double tol = round % 3 == 0 ? 0.8 : round % 3 == 1 ? 0.5 : 1.3;
    const int min_size = round % 2 ? 1 : 20, max_size = round % 4 == 3 ? 100 : 100000;
    const auto want = clustersByPairs(pts, tol, min_size, max_size);
    const auto got = a1_lidar_obstacle::euclideanClusters(pts, tol, min_size, max_size);
    ASSERT_EQ(got.size(), want.size()) << "round " << round;
    for (size_t c = 0; c < want.size(); ++c) ASSERT_EQ(got[c], want[c]) << "round " << round << " cluster " << c;
  }
}

TEST(Cluster, AWallIsOneClusterAndTooLargeIsDropped)
{
  std::vector<a1_lidar_obstacle::P3> pts;
  for (int i = 0; i < 200; ++i) {
    for (int k = 0; k < 20; ++k) pts.push_back({0.1f * static_cast<float>(i), 3.0f, 0.1f * static_cast<float>(k)});
  }
  EXPECT_EQ(a1_lidar_obstacle::euclideanClusters(pts, 0.8, 20, 100000).size(), 1u);
  EXPECT_TRUE(a1_lidar_obstacle::euclideanClusters(pts, 0.8, 20, 1000).empty());
  EXPECT_TRUE(a1_lidar_obstacle::euclideanClusters({}, 0.8, 1, 10).empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

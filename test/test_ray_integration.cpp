// Ray traversal and LiDAR ray integration on the cell-centred grid
// (voxel i spans [i-0.5, i+0.5) in index space, centred at i * vox_size).
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <set>
#include <tuple>
#include <vector>

#include <openvdb/openvdb.h>

#include "vdb_edt/dynamicVDBEDT.h"
#include "vdb_edt/ray_trace_util.h"

namespace
{

using openvdb::Coord;
using openvdb::Vec3d;

using Key = std::tuple<int, int, int>;
Key key(const Coord &c) { return {c.x(), c.y(), c.z()}; }

struct Visit
{
    Coord c;
    double t_exit;
    bool last;
};

std::vector<Visit> traverse(const Vec3d &p0, const Vec3d &p1)
{
    std::vector<Visit> out;
    ffa::traverseSegment(p0, p1, [&](const Coord &c, double t, bool last) {
        out.push_back({c, t, last});
        return true;
    });
    return out;
}

// Does the closed box of voxel c (inflated by eps) intersect segment p0-p1?
bool boxIntersectsSegment(const Coord &c, const Vec3d &p0, const Vec3d &p1, double eps = 1e-9)
{
    double t0 = 0.0, t1 = 1.0;
    for (int a = 0; a < 3; ++a)
    {
        const double lo = c[a] - 0.5 - eps, hi = c[a] + 0.5 + eps;
        const double d = p1[a] - p0[a];
        if (std::abs(d) < 1e-15)
        {
            if (p0[a] < lo || p0[a] > hi) return false;
            continue;
        }
        double ta = (lo - p0[a]) / d, tb = (hi - p0[a]) / d;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    return true;
}

Vec3d randomPoint(std::mt19937 &rng, double half_extent)
{
    std::uniform_real_distribution<double> u(-half_extent, half_extent);
    return Vec3d(u(rng), u(rng), u(rng));
}

}  // namespace

// --- traverseSegment ------------------------------------------------------

TEST(TraverseSegment, VisitsExactlyTheCrossedVoxelsInOrder)
{
    std::mt19937 rng(7);
    for (int trial = 0; trial < 3000; ++trial)
    {
        const Vec3d p0 = randomPoint(rng, 40.0);
        const Vec3d p1 = randomPoint(rng, 40.0);
        const auto v = traverse(p0, p1);
        ASSERT_FALSE(v.empty());

        // Endpoints follow the Coord::round convention.
        EXPECT_EQ(v.front().c, Coord::round(p0));
        EXPECT_EQ(v.back().c, Coord::round(p1));
        EXPECT_TRUE(v.back().last);
        EXPECT_DOUBLE_EQ(v.back().t_exit, 1.0);

        std::set<Key> seen;
        for (size_t i = 0; i < v.size(); ++i)
        {
            // No voxel twice, and only the final visit is flagged last.
            EXPECT_TRUE(seen.insert(key(v[i].c)).second);
            if (i + 1 < v.size())
            {
                EXPECT_FALSE(v[i].last);
            }
            // Monotone exit parameter in [0, 1].
            EXPECT_GE(v[i].t_exit, 0.0);
            EXPECT_LE(v[i].t_exit, 1.0);
            if (i > 0)
            {
                EXPECT_GE(v[i].t_exit, v[i - 1].t_exit - 1e-12);
            }
            // Each step crosses exactly one face.
            if (i > 0)
            {
                const Coord d = v[i].c - v[i - 1].c;
                EXPECT_EQ(std::abs(d.x()) + std::abs(d.y()) + std::abs(d.z()), 1);
            }
            // Every visited voxel really touches the segment.
            EXPECT_TRUE(boxIntersectsSegment(v[i].c, p0, p1));
        }

        // Dense sampling never finds a crossed voxel that was skipped.
        const int n = 4000;
        for (int s = 0; s <= n; ++s)
        {
            const Vec3d q = p0 + (p1 - p0) * (static_cast<double>(s) / n);
            EXPECT_TRUE(seen.count(key(Coord::round(q)))) << "trial " << trial;
        }
    }
}

TEST(TraverseSegment, ExitParameterMatchesGeometry)
{
    // Along +x from 0.0 to 3.0: voxels 0,1,2,3; leaves 0 at x=0.5 -> t=1/6.
    const auto v = traverse(Vec3d(0.0, 0.0, 0.0), Vec3d(3.0, 0.0, 0.0));
    ASSERT_EQ(v.size(), 4u);
    EXPECT_NEAR(v[0].t_exit, 0.5 / 3.0, 1e-12);
    EXPECT_NEAR(v[1].t_exit, 1.5 / 3.0, 1e-12);
    EXPECT_NEAR(v[2].t_exit, 2.5 / 3.0, 1e-12);
    EXPECT_EQ(v[3].c, Coord(3, 0, 0));
}

TEST(TraverseSegment, SingleVoxelAndEarlyStop)
{
    const auto v = traverse(Vec3d(0.1, -0.2, 0.3), Vec3d(-0.4, 0.4, 0.0));
    ASSERT_EQ(v.size(), 1u);
    EXPECT_EQ(v[0].c, Coord(0, 0, 0));
    EXPECT_TRUE(v[0].last);

    int n = 0;
    const bool done = ffa::traverseSegment(Vec3d(0, 0, 0), Vec3d(10, 0, 0),
                                           [&](const Coord &, double, bool) { return ++n < 3; });
    EXPECT_FALSE(done);
    EXPECT_EQ(n, 3);
}

// --- integrateLidarRay -----------------------------------------------------

namespace
{
struct RayEvidence
{
    std::vector<Coord> free, hit;
};

RayEvidence integrate(const Vec3d &o, const Vec3d &p, double sensor_range, int thickness = 1)
{
    RayEvidence e;
    ffa::integrateLidarRay(
        o, p, sensor_range, thickness, [&](const Coord &c) { e.free.push_back(c); },
        [&](const Coord &c) { e.hit.push_back(c); });
    return e;
}
}  // namespace

TEST(IntegrateLidarRay, HitIsTheVoxelContainingTheReturn)
{
    std::mt19937 rng(11);
    for (int trial = 0; trial < 5000; ++trial)
    {
        const Vec3d o = randomPoint(rng, 30.0);
        const Vec3d p = randomPoint(rng, 30.0);
        if ((p - o).length() < 1e-6) continue;
        const auto e = integrate(o, p, 1e9);

        ASSERT_EQ(e.hit.size(), 1u);
        EXPECT_EQ(e.hit[0], Coord::round(p));
        for (const Coord &f : e.free)
        {
            // Never free the hit voxel, never free a voxel holding the return.
            EXPECT_NE(f, e.hit[0]);
            EXPECT_NE(f, Coord::round(p));
        }
    }
}

TEST(IntegrateLidarRay, FreeVoxelsAreFullyCrossedBeforeTheReturn)
{
    std::mt19937 rng(13);
    for (int trial = 0; trial < 3000; ++trial)
    {
        const Vec3d o = randomPoint(rng, 30.0);
        const Vec3d p = randomPoint(rng, 30.0);
        const auto e = integrate(o, p, 1e9);
        // Free voxels are exactly the traversal minus the voxel holding p.
        std::set<Key> trav;
        for (const auto &v : traverse(o, p))
            if (v.t_exit < 1.0 && !v.last) trav.insert(key(v.c));
        std::set<Key> fr;
        for (const Coord &f : e.free) fr.insert(key(f));
        EXPECT_EQ(fr, trav);
    }
}

TEST(IntegrateLidarRay, TruncatedRayHasNoHitAndSkipsTheCutVoxel)
{
    const Vec3d o(0.0, 0.0, 0.0);
    const Vec3d p(30.0, 0.0, 0.0);
    // Cut at 10.2: voxel 10 (holding the cut point) gets no evidence.
    const auto e = integrate(o, p, 10.2);
    EXPECT_TRUE(e.hit.empty());
    ASSERT_FALSE(e.free.empty());
    EXPECT_EQ(e.free.back(), Coord(9, 0, 0));
    for (const Coord &f : e.free) EXPECT_LT(f.x(), 10);
}

TEST(IntegrateLidarRay, ThicknessExtendsBehindTheHitAlongTheRay)
{
    const auto px = integrate(Vec3d(0.0, 0.0, 0.0), Vec3d(5.3, 0.0, 0.0), 1e9, 3);
    ASSERT_EQ(px.hit.size(), 3u);
    EXPECT_EQ(px.hit[0], Coord(5, 0, 0));
    EXPECT_EQ(px.hit[1], Coord(6, 0, 0));
    EXPECT_EQ(px.hit[2], Coord(7, 0, 0));

    const auto nx = integrate(Vec3d(0.0, 0.0, 0.0), Vec3d(-5.3, 0.0, 0.0), 1e9, 2);
    ASSERT_EQ(nx.hit.size(), 2u);
    EXPECT_EQ(nx.hit[0], Coord(-5, 0, 0));
    EXPECT_EQ(nx.hit[1], Coord(-6, 0, 0));
}

// Regression for the 2026-11 bug: OpenVDB's floor-cell DDA plus an entry-time
// exit test stored hits one voxel PAST the surface and read them back with
// Coord::round, so obstacles appeared 0..2 voxels farther from the sensor.
// These are the live probe's perpendicular rays (vox 0.2 m), in metres.
TEST(IntegrateLidarRay, Regression_PerpendicularWallsLandOnNearestCentre)
{
    const double v = 0.2;
    const Vec3d o_w(0.03, 0.07, 1.01);
    struct Case
    {
        int axis;
        double surface, expected_centre;
    };
    const Case cases[] = {
        {0, 5.15, 5.20}, {0, -4.85, -4.80}, {1, 3.13, 3.20},
        {1, -2.93, -3.00}, {0, 6.05, 6.00}, {0, -6.05, -6.00},
    };
    for (const Case &c : cases)
    {
        Vec3d p_w = o_w;
        p_w[c.axis] = c.surface;
        const auto e = integrate(o_w / v, p_w / v, 15.0 / v);
        ASSERT_EQ(e.hit.size(), 1u);
        EXPECT_NEAR(e.hit[0][c.axis] * v, c.expected_centre, 1e-9)
            << "axis " << c.axis << " surface " << c.surface;
        // The surface voxel must never receive FREE evidence.
        for (const Coord &f : e.free) EXPECT_NE(f, e.hit[0]);
    }
}

// --- EDT grid uses the same cell-centred transform -------------------------

TEST(DynamicVDBEDT, TransformMatchesOccupancyGrid)
{
    openvdb::initialize();
    const float vox = 0.2f;
    DynamicVDBEDT edt(100);
    EDTGrid::Ptr dist_map;
    edt.initialize(dist_map, vox, 1);
    ASSERT_TRUE(dist_map);

    const auto occ_tf = openvdb::math::Transform::createLinearTransform(vox);
    for (const Coord &c : {Coord(0, 0, 0), Coord(3, -2, 7), Coord(-11, 4, -1)})
    {
        const Vec3d a = dist_map->transform().indexToWorld(c);
        const Vec3d b = occ_tf->indexToWorld(c);
        EXPECT_NEAR((a - b).length(), 0.0, 1e-6);
        EXPECT_EQ(Coord::round(dist_map->transform().worldToIndex(b)), c);
    }
}

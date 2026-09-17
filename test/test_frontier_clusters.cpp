// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 Carnegie Mellon University

// Unit tests for vdb_edt::FrontierClusters on synthetic OpenVDB grids.
// Voxel size 0.2 m. A "room" is a box of known-free voxels wrapped in a
// one-voxel occupied shell; a "window" is a stretch of that shell turned free,
// so its voxels border the unknown outside and become frontier.

#include <gtest/gtest.h>

#include <cmath>

#include "vdb_edt/frontier_clusters.h"

namespace
{

constexpr float kFree = -1.0f;
constexpr float kOcc = 1.0f;
constexpr double kVox = 0.2;
constexpr int kDelta = 100000;

struct Scene
{
    openvdb::math::Transform::Ptr xform = openvdb::math::Transform::createLinearTransform(kVox);
    openvdb::FloatGrid::Ptr logodds = openvdb::FloatGrid::create(0.0f);
    openvdb::BoolGrid::Ptr frontier = openvdb::BoolGrid::create(false);
    openvdb::Int32Grid::Ptr inflated = openvdb::Int32Grid::create(0);

    Scene()
    {
        logodds->setTransform(xform);
        frontier->setTransform(xform);
        inflated->setTransform(xform);
    }

    void fill(const openvdb::CoordBBox &box, float value)
    {
        auto acc = logodds->getAccessor();
        for (auto it = box.begin(); it; ++it)
        {
            acc.setValue(*it, value);
        }
    }

    // Free interior [lo, hi] wrapped in an occupied shell.
    void room(const openvdb::Coord &lo, const openvdb::Coord &hi)
    {
        fill(openvdb::CoordBBox(lo.offsetBy(-1), hi.offsetBy(1)), kOcc);
        fill(openvdb::CoordBBox(lo, hi), kFree);
    }

    // Recompute frontier flags (free voxel with an unknown 26-neighbour) and
    // the occupancy inflation channel (one-voxel box kernel around occupied).
    void finalize()
    {
        frontier->clear();
        inflated->clear();
        auto occ = logodds->getConstAccessor();
        auto fr = frontier->getAccessor();
        auto inf = inflated->getAccessor();
        for (auto it = logodds->cbeginValueOn(); it; ++it)
        {
            const openvdb::Coord c = it.getCoord();
            const float v = it.getValue();
            if (v >= 0.0f)
            {
                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dz = -1; dz <= 1; ++dz)
                            inf.setValue(c.offsetBy(dx, dy, dz), inf.getValue(c.offsetBy(dx, dy, dz)) + 1);
                continue;
            }
            bool border = false;
            for (int dx = -1; dx <= 1 && !border; ++dx)
                for (int dy = -1; dy <= 1 && !border; ++dy)
                    for (int dz = -1; dz <= 1; ++dz)
                    {
                        float tmp;
                        if (!occ.probeValue(c.offsetBy(dx, dy, dz), tmp))
                        {
                            border = true;
                            break;
                        }
                    }
            if (border)
            {
                fr.setValueOn(c, true);
            }
        }
    }

    openvdb::CoordBBox all() const { return logodds->evalActiveVoxelBoundingBox(); }
};

vdb_edt::FrontierParams defaultParams()
{
    vdb_edt::FrontierParams p;
    p.inflation_channel_delta = kDelta;
    p.occupied_logodds = 0.0f;
    p.visibility_samples = 100000; // test every voxel
    return p;
}

// 6 m x 6 m x 3 m room at the origin; interior x,y in [0,29], z in [0,14].
const openvdb::Coord kRoomLo(0, 0, 0);
const openvdb::Coord kRoomHi(29, 29, 14);

// Window on the +x wall (x = 30): y in [ylo, yhi], z in [5, 10].
openvdb::CoordBBox plusXWindow(int ylo, int yhi)
{
    return openvdb::CoordBBox(openvdb::Coord(30, ylo, 5), openvdb::Coord(30, yhi, 10));
}
openvdb::CoordBBox minusXWindow(int ylo, int yhi)
{
    return openvdb::CoordBBox(openvdb::Coord(-1, ylo, 5), openvdb::Coord(-1, yhi, 10));
}

} // namespace

TEST(FrontierClusters, SingleWindowBecomesOneClusterWithValidViewpoints)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(plusXWindow(12, 18), kFree); // 7 x 6 = 42 frontier voxels
    s.finalize();

    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());

    ASSERT_EQ(fc.clusters().size(), 1u);
    const vdb_edt::FrontierCluster &c = fc.clusters().front();
    EXPECT_EQ(c.voxels.size(), 42u);
    EXPECT_NEAR(c.centroid.x(), 30 * kVox, 1e-9);
    EXPECT_NEAR(c.centroid.y(), 15 * kVox, 1e-9);
    EXPECT_NEAR(c.centroid.z(), 7.5 * kVox, 1e-9);
    ASSERT_FALSE(c.viewpoints.empty());

    auto occ = s.logodds->getConstAccessor();
    auto inf = s.inflated->getConstAccessor();
    const auto &p = fc.params();
    int prev_visible = 1 << 30;
    for (const vdb_edt::Viewpoint &vp : c.viewpoints)
    {
        EXPECT_TRUE(fc.positionAllowed(vp.position, occ, &inf));
        const double r = (vp.position - c.centroid).head<2>().norm();
        EXPECT_GE(r, p.viewpoint_radius_min_m - 1e-9);
        EXPECT_LE(r, p.viewpoint_radius_max_m + 1e-9);
        EXPECT_LT(vp.position.x(), 30 * kVox); // inside the room, not in the unknown
        EXPECT_GE(vp.visible_voxels, p.min_visible_voxels);
        EXPECT_LE(vp.visible_voxels, prev_visible); // sorted best first
        prev_visible = vp.visible_voxels;
        // heading points at the window
        const double expected_yaw = std::atan2(c.centroid.y() - vp.position.y(), c.centroid.x() - vp.position.x());
        EXPECT_NEAR(vp.yaw, expected_yaw, 1e-9);
    }
}

TEST(FrontierClusters, WideWindowIsSplitByExtent)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(plusXWindow(2, 27), kFree); // 26 voxels = 5.2 m wide, limit is 2.0 m
    s.finalize();

    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());

    EXPECT_GE(fc.clusters().size(), 3u);
    const int max_extent_vox = static_cast<int>(std::floor(2.0 / kVox));
    std::size_t total = 0;
    for (const auto &c : fc.clusters())
    {
        const openvdb::Coord dim = c.bbox.dim();
        EXPECT_LE(std::max(dim.x(), std::max(dim.y(), dim.z())), max_extent_vox);
        total += c.voxels.size();
    }
    EXPECT_EQ(total, 26u * 6u);
}

TEST(FrontierClusters, TinyComponentIsIgnored)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(openvdb::CoordBBox(openvdb::Coord(30, 15, 7), openvdb::Coord(30, 15, 8)), kFree); // 2 voxels
    s.finalize();

    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());
    EXPECT_TRUE(fc.clusters().empty());
}

TEST(FrontierClusters, RegionUpdateRebuildsOnlyTouchedClusters)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(plusXWindow(12, 18), kFree);
    s.fill(minusXWindow(12, 18), kFree);
    s.finalize();

    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());
    ASSERT_EQ(fc.clusters().size(), 2u);

    int minus_id = -1;
    for (const auto &c : fc.clusters())
    {
        if (c.bbox.min().x() < 0) minus_id = c.id;
    }
    ASSERT_GE(minus_id, 0);

    // Close the +x window with a wall one voxel further out: its voxels no
    // longer border unknown space, so the frontier there disappears.
    s.fill(openvdb::CoordBBox(openvdb::Coord(31, 11, 4), openvdb::Coord(31, 19, 11)), kOcc);
    s.finalize();
    openvdb::CoordBBox changed(openvdb::Coord(30, 11, 4), openvdb::Coord(31, 19, 11));
    fc.update(changed, *s.frontier, *s.logodds, s.inflated.get());

    ASSERT_EQ(fc.clusters().size(), 1u);
    EXPECT_EQ(fc.clusters().front().id, minus_id); // untouched cluster keeps its id
    EXPECT_LT(fc.clusters().front().bbox.min().x(), 0);

    // Reopen it: a new cluster appears with a fresh id, the old one still untouched.
    s.fill(openvdb::CoordBBox(openvdb::Coord(31, 11, 4), openvdb::Coord(31, 19, 11)), kFree);
    // make the reopened voxels border unknown again by leaving x=32 unknown
    s.finalize();
    fc.update(openvdb::CoordBBox(openvdb::Coord(30, 11, 4), openvdb::Coord(31, 19, 11)),
              *s.frontier, *s.logodds, s.inflated.get());
    ASSERT_EQ(fc.clusters().size(), 2u);
    bool minus_still_there = false;
    for (const auto &c : fc.clusters())
    {
        if (c.id == minus_id) minus_still_there = true;
        else EXPECT_GT(c.id, minus_id);
    }
    EXPECT_TRUE(minus_still_there);
}

TEST(FrontierClusters, AltitudeBandFiltersViewpoints)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(plusXWindow(12, 18), kFree);
    s.finalize();

    vdb_edt::FrontierParams p = defaultParams();
    p.viewpoint_z_max_m = 0.5; // centroid sits at 1.5 m
    vdb_edt::FrontierClusters fc;
    fc.configure(p, s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());

    ASSERT_EQ(fc.clusters().size(), 1u);
    EXPECT_TRUE(fc.clusters().front().viewpoints.empty());
    std::vector<vdb_edt::ScoredViewpoint> ranked;
    fc.rankedViewpoints(Eigen::Vector3d::Zero(), ranked);
    EXPECT_TRUE(ranked.empty());
}

TEST(FrontierClusters, RankingPrefersNearbyClusterOnEqualVisibility)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.fill(plusXWindow(12, 18), kFree);
    s.fill(minusXWindow(12, 18), kFree);
    s.finalize();

    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    fc.update(s.all(), *s.frontier, *s.logodds, s.inflated.get());
    ASSERT_EQ(fc.clusters().size(), 2u);

    std::vector<vdb_edt::ScoredViewpoint> ranked;
    fc.rankedViewpoints(Eigen::Vector3d(0.5, 3.0, 1.5), ranked); // robot next to the -x window
    ASSERT_EQ(ranked.size(), 2u);
    EXPECT_LT(ranked[0].position.x(), ranked[1].position.x());
    EXPECT_GE(ranked[0].score, ranked[1].score);

    fc.rankedViewpoints(Eigen::Vector3d(5.5, 3.0, 1.5), ranked); // robot next to the +x window
    ASSERT_EQ(ranked.size(), 2u);
    EXPECT_GT(ranked[0].position.x(), ranked[1].position.x());
}

TEST(FrontierClusters, PositionPredicateRejectsUnknownOccupiedAndInflated)
{
    Scene s;
    s.room(kRoomLo, kRoomHi);
    s.finalize();
    vdb_edt::FrontierClusters fc;
    fc.configure(defaultParams(), s.xform);
    auto occ = s.logodds->getConstAccessor();
    auto inf = s.inflated->getConstAccessor();

    EXPECT_TRUE(fc.positionAllowed(Eigen::Vector3d(3.0, 3.0, 1.5), occ, &inf));   // room centre
    EXPECT_FALSE(fc.positionAllowed(Eigen::Vector3d(0.0, 3.0, 1.5), occ, &inf));  // free but next to the wall (inflated)
    EXPECT_TRUE(fc.positionAllowed(Eigen::Vector3d(0.0, 3.0, 1.5), occ, nullptr)); // same voxel without inflation grid
    EXPECT_FALSE(fc.positionAllowed(Eigen::Vector3d(-0.2, 3.0, 1.5), occ, &inf)); // the wall itself
    EXPECT_FALSE(fc.positionAllowed(Eigen::Vector3d(-2.0, 3.0, 1.5), occ, &inf)); // unknown
}

int main(int argc, char **argv)
{
    openvdb::initialize();
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

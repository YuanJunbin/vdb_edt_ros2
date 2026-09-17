// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 Carnegie Mellon University

#pragma once

// Frontier clustering and viewpoint sampling on top of VDBMap's grids.
//
// Input is three OpenVDB grids owned by the map: the frontier flag grid
// (on = free voxel bordering unknown), the log-odds occupancy grid (inactive =
// unknown, value >= threshold = occupied) and, optionally, the packed
// inflation counter grid. Nothing here touches ROS or the distance transform,
// so the class can be driven from a unit test with synthetic grids.
//
// Maintenance is region based: an update for a changed index-space box throws
// away every cluster whose bounding box touches the (padded) region and
// re-extracts the connected frontier components inside it. Clusters elsewhere
// are untouched and keep their ids.

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <openvdb/openvdb.h>

namespace vdb_edt
{

struct FrontierParams
{
    int min_cluster_voxels = 5;          // components with fewer voxels are ignored
    double max_cluster_extent_m = 2.0;   // split along the longest bbox axis beyond this
    double viewpoint_radius_min_m = 1.2; // sampling ring around the centroid, inner radius
    double viewpoint_radius_max_m = 1.8; // outer radius
    int viewpoint_radius_steps = 3;      // radii sampled between min and max (inclusive)
    int viewpoint_yaw_samples = 16;      // positions around each ring
    int min_visible_voxels = 3;          // a viewpoint must see at least this many (sampled) cluster voxels
    int visibility_samples = 24;         // at most this many evenly spaced cluster voxels are ray-tested
    double viewpoint_z_min_m = -1.0e9;   // altitude band for viewpoints
    double viewpoint_z_max_m = 1.0e9;
    bool reject_frontier_inflation = false; // also reject viewpoints inside the frontier inflation band
    int inflation_channel_delta = 100000;   // packing constant of the inflation grid (VDBMap::FRONTIER_INFLATION_DELTA)
    float occupied_logodds = 0.0f;          // log-odds at or above this is occupied
};

struct Viewpoint
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw = 0.0;         // heading from the viewpoint toward the cluster centroid
    int visible_voxels = 0;   // sampled cluster voxels with clear line of sight
};

struct ScoredViewpoint
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    int visible_voxels = 0;
    double score = 0.0;
    int cluster_id = -1;
};

struct FrontierCluster
{
    int id = -1;
    std::vector<openvdb::Coord> voxels;
    openvdb::CoordBBox bbox;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero(); // world frame
    std::vector<Viewpoint> viewpoints;                  // sorted by visible_voxels, best first
};

struct CoordHash
{
    std::size_t operator()(const openvdb::Coord &c) const noexcept
    {
        std::uint64_t h = static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.x())) * 0x9E3779B97F4A7C15ull;
        h ^= (static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.y())) * 0xC2B2AE3D27D4EB4Full) << 21 |
             (static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.y())) * 0xC2B2AE3D27D4EB4Full) >> 43;
        h ^= (static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.z())) * 0x165667B19E3779F9ull) << 42 |
             (static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.z())) * 0x165667B19E3779F9ull) >> 22;
        h ^= h >> 32;
        h *= 0xD6E8FEB86659FD93ull;
        h ^= h >> 29;
        return static_cast<std::size_t>(h);
    }
};

class FrontierClusters
{
public:
    void configure(const FrontierParams &params, openvdb::math::Transform::ConstPtr transform);
    void clear();

    // Re-extracts clusters intersecting `changed` (index space). `inflated` may
    // be null when the map does not maintain the inflation grid.
    void update(const openvdb::CoordBBox &changed,
                const openvdb::BoolGrid &frontier,
                const openvdb::FloatGrid &logodds,
                const openvdb::Int32Grid *inflated);

    const std::vector<FrontierCluster> &clusters() const { return clusters_; }
    std::size_t viewpointCount() const;

    // Best viewpoint of every cluster that has one, scored by visibility and
    // distance to the robot, best first.
    void rankedViewpoints(const Eigen::Vector3d &robot_position,
                          std::vector<ScoredViewpoint> &out) const;

    // A viewpoint position must be known free and outside the occupancy
    // inflation (and, optionally, outside the frontier inflation band).
    bool positionAllowed(const Eigen::Vector3d &world,
                         const openvdb::FloatGrid::ConstAccessor &logodds,
                         const openvdb::Int32Grid::ConstAccessor *inflated) const;

    const FrontierParams &params() const { return params_; }

private:
    void dropClustersTouching(const openvdb::CoordBBox &region);
    void extractComponents(const openvdb::CoordBBox &region,
                           const openvdb::BoolGrid &frontier,
                           std::vector<std::vector<openvdb::Coord>> &components) const;
    void splitByExtent(std::vector<openvdb::Coord> voxels,
                       std::vector<std::vector<openvdb::Coord>> &out) const;
    void buildCluster(std::vector<openvdb::Coord> voxels,
                      const openvdb::FloatGrid::ConstAccessor &logodds,
                      const openvdb::Int32Grid::ConstAccessor *inflated);
    void sampleRingViewpoints(FrontierCluster &cluster,
                          const openvdb::FloatGrid::ConstAccessor &logodds,
                          const openvdb::Int32Grid::ConstAccessor *inflated) const;
    int countVisible(const Eigen::Vector3d &from,
                     const FrontierCluster &cluster,
                     const openvdb::FloatGrid::ConstAccessor &logodds) const;
    Eigen::Vector3d toWorld(const openvdb::Coord &c) const;

    FrontierParams params_;
    openvdb::math::Transform::ConstPtr transform_;
    std::vector<FrontierCluster> clusters_;
    std::unordered_map<openvdb::Coord, int, CoordHash> owner_; // voxel -> cluster id
    int next_id_ = 0;
};

} // namespace vdb_edt

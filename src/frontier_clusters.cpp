// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 Carnegie Mellon University

#include "vdb_edt/frontier_clusters.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_set>

#include "vdb_edt/ray_trace_util.h"

namespace vdb_edt
{

namespace
{

// 26-connected neighbourhood offsets.
const std::vector<openvdb::Coord> &neighbourOffsets()
{
    static const std::vector<openvdb::Coord> offsets = []
    {
        std::vector<openvdb::Coord> v;
        v.reserve(26);
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz)
                    if (dx != 0 || dy != 0 || dz != 0)
                        v.emplace_back(dx, dy, dz);
        return v;
    }();
    return offsets;
}

openvdb::CoordBBox boundsOf(const std::vector<openvdb::Coord> &voxels)
{
    openvdb::CoordBBox box(voxels.front(), voxels.front());
    for (const openvdb::Coord &c : voxels)
    {
        box.expand(c);
    }
    return box;
}

} // namespace

void FrontierClusters::configure(const FrontierParams &params,
                                 openvdb::math::Transform::ConstPtr transform)
{
    params_ = params;
    transform_ = std::move(transform);
    clear();
}

void FrontierClusters::clear()
{
    clusters_.clear();
    owner_.clear();
    next_id_ = 0;
}

std::size_t FrontierClusters::viewpointCount() const
{
    std::size_t n = 0;
    for (const FrontierCluster &c : clusters_)
    {
        n += c.viewpoints.size();
    }
    return n;
}

Eigen::Vector3d FrontierClusters::toWorld(const openvdb::Coord &c) const
{
    const openvdb::Vec3d w = transform_->indexToWorld(c);
    return Eigen::Vector3d(w.x(), w.y(), w.z());
}

// ---------------------------------------------------------------------------
// update pipeline
// ---------------------------------------------------------------------------

void FrontierClusters::update(const openvdb::CoordBBox &changed,
                              const openvdb::BoolGrid &frontier,
                              const openvdb::FloatGrid &logodds,
                              const openvdb::Int32Grid *inflated)
{
    if (!transform_)
    {
        return;
    }

    // Pad by one voxel so that any cluster adjacent to the changed voxels is
    // rebuilt too; otherwise a new frontier voxel next to a surviving cluster
    // would start a second cluster along its edge.
    openvdb::CoordBBox region = changed;
    region.expand(1);

    dropClustersTouching(region);

    std::vector<std::vector<openvdb::Coord>> components;
    extractComponents(region, frontier, components);

    openvdb::FloatGrid::ConstAccessor occ_acc = logodds.getConstAccessor();
    std::unique_ptr<openvdb::Int32Grid::ConstAccessor> inf_acc;
    if (inflated != nullptr)
    {
        inf_acc = std::make_unique<openvdb::Int32Grid::ConstAccessor>(inflated->getConstAccessor());
    }

    for (std::vector<openvdb::Coord> &component : components)
    {
        if (static_cast<int>(component.size()) < params_.min_cluster_voxels)
        {
            continue;
        }
        std::vector<std::vector<openvdb::Coord>> pieces;
        splitByExtent(std::move(component), pieces);
        for (std::vector<openvdb::Coord> &piece : pieces)
        {
            if (static_cast<int>(piece.size()) < params_.min_cluster_voxels)
            {
                continue;
            }
            buildCluster(std::move(piece), occ_acc, inf_acc.get());
        }
    }
}

void FrontierClusters::dropClustersTouching(const openvdb::CoordBBox &region)
{
    std::vector<FrontierCluster> kept;
    kept.reserve(clusters_.size());
    for (FrontierCluster &c : clusters_)
    {
        if (c.bbox.hasOverlap(region))
        {
            for (const openvdb::Coord &v : c.voxels)
            {
                owner_.erase(v);
            }
        }
        else
        {
            kept.push_back(std::move(c));
        }
    }
    clusters_.swap(kept);
}

void FrontierClusters::extractComponents(const openvdb::CoordBBox &region,
                                         const openvdb::BoolGrid &frontier,
                                         std::vector<std::vector<openvdb::Coord>> &components) const
{
    openvdb::BoolGrid::ConstAccessor acc = frontier.getConstAccessor();
    std::unordered_set<openvdb::Coord, CoordHash> visited;
    const std::vector<openvdb::Coord> &offsets = neighbourOffsets();

    // Seeds: unowned frontier voxels inside the region. Leaf nodes whose box
    // misses the region are skipped wholesale, so a small update on a large
    // frontier does not visit every frontier voxel. The flood fill may leave
    // the region; it stops at voxels owned by surviving clusters.
    for (auto leaf = frontier.tree().cbeginLeaf(); leaf; ++leaf)
    {
        if (!leaf->getNodeBoundingBox().hasOverlap(region))
        {
            continue;
        }
        for (auto it = leaf->cbeginValueOn(); it; ++it)
        {
        const openvdb::Coord seed = it.getCoord();
        if (!region.isInside(seed) || owner_.count(seed) != 0 || visited.count(seed) != 0)
        {
            continue;
        }

        std::vector<openvdb::Coord> component;
        std::queue<openvdb::Coord> pending;
        pending.push(seed);
        visited.insert(seed);
        while (!pending.empty())
        {
            const openvdb::Coord c = pending.front();
            pending.pop();
            component.push_back(c);
            for (const openvdb::Coord &d : offsets)
            {
                const openvdb::Coord n = c + d;
                if (visited.count(n) != 0 || owner_.count(n) != 0 || !acc.isValueOn(n))
                {
                    continue;
                }
                visited.insert(n);
                pending.push(n);
            }
        }
        components.push_back(std::move(component));
        }
    }
}

void FrontierClusters::splitByExtent(std::vector<openvdb::Coord> voxels,
                                     std::vector<std::vector<openvdb::Coord>> &out) const
{
    const double voxel = transform_->voxelSize()[0];
    const int max_extent_vox = std::max(1, static_cast<int>(std::floor(params_.max_cluster_extent_m / voxel)));

    // Iterative k-d style split: cut the longest bounding-box axis at its
    // median until every piece fits the extent limit.
    std::vector<std::vector<openvdb::Coord>> work;
    work.push_back(std::move(voxels));
    while (!work.empty())
    {
        std::vector<openvdb::Coord> piece = std::move(work.back());
        work.pop_back();
        if (piece.size() < 2)
        {
            out.push_back(std::move(piece));
            continue;
        }
        const openvdb::CoordBBox box = boundsOf(piece);
        const openvdb::Coord extent = box.dim();
        int axis = 0;
        if (extent[1] > extent[axis]) axis = 1;
        if (extent[2] > extent[axis]) axis = 2;
        if (extent[axis] <= max_extent_vox)
        {
            out.push_back(std::move(piece));
            continue;
        }
        std::nth_element(piece.begin(), piece.begin() + piece.size() / 2, piece.end(),
                         [axis](const openvdb::Coord &a, const openvdb::Coord &b)
                         { return a[axis] < b[axis]; });
        const auto mid = piece.begin() + piece.size() / 2;
        work.emplace_back(piece.begin(), mid);
        work.emplace_back(mid, piece.end());
    }
}

void FrontierClusters::buildCluster(std::vector<openvdb::Coord> voxels,
                                    const openvdb::FloatGrid::ConstAccessor &logodds,
                                    const openvdb::Int32Grid::ConstAccessor *inflated)
{
    FrontierCluster cluster;
    cluster.id = next_id_++;
    cluster.bbox = boundsOf(voxels);
    cluster.centroid.setZero();
    for (const openvdb::Coord &c : voxels)
    {
        cluster.centroid += toWorld(c);
        owner_[c] = cluster.id;
    }
    cluster.centroid /= static_cast<double>(voxels.size());
    cluster.voxels = std::move(voxels);
    sampleRingViewpoints(cluster, logodds, inflated);
    clusters_.push_back(std::move(cluster));
}

// ---------------------------------------------------------------------------
// viewpoints
// ---------------------------------------------------------------------------

bool FrontierClusters::positionAllowed(const Eigen::Vector3d &world,
                                       const openvdb::FloatGrid::ConstAccessor &logodds,
                                       const openvdb::Int32Grid::ConstAccessor *inflated) const
{
    if (world.z() < params_.viewpoint_z_min_m || world.z() > params_.viewpoint_z_max_m)
    {
        return false;
    }
    const openvdb::Coord c = openvdb::Coord::round(
        transform_->worldToIndex(openvdb::Vec3d(world.x(), world.y(), world.z())));

    float lo = 0.0f;
    if (!logodds.probeValue(c, lo) || lo >= params_.occupied_logodds)
    {
        return false; // unknown or occupied
    }
    if (inflated != nullptr)
    {
        int packed = 0;
        if (inflated->probeValue(c, packed))
        {
            if (packed % params_.inflation_channel_delta > 0)
            {
                return false; // inside the occupancy inflation
            }
            if (params_.reject_frontier_inflation && packed >= params_.inflation_channel_delta)
            {
                return false; // inside the frontier inflation band
            }
        }
    }
    return true;
}

int FrontierClusters::countVisible(const Eigen::Vector3d &from,
                                   const FrontierCluster &cluster,
                                   const openvdb::FloatGrid::ConstAccessor &logodds) const
{
    const openvdb::Vec3d start(from.x(), from.y(), from.z());
    const float occupied = params_.occupied_logodds;
    const auto blocked = [&](const openvdb::Coord &c)
    {
        float lo = 0.0f;
        return !logodds.probeValue(c, lo) || lo >= occupied;
    };
    // Ray-test at most visibility_samples voxels, evenly spaced through the
    // cluster, so the cost per viewpoint is bounded for large clusters.
    const std::size_t n = cluster.voxels.size();
    const std::size_t samples = std::min(n, static_cast<std::size_t>(std::max(1, params_.visibility_samples)));
    int visible = 0;
    for (std::size_t k = 0; k < samples; ++k)
    {
        const std::size_t i = (samples == n) ? k : (k * n) / samples;
        const openvdb::Vec3d target = transform_->indexToWorld(cluster.voxels[i]);
        if (ffa::rayTraceVisitClear(*transform_, start, target, blocked))
        {
            ++visible;
        }
    }
    return visible;
}

void FrontierClusters::sampleRingViewpoints(FrontierCluster &cluster,
                                        const openvdb::FloatGrid::ConstAccessor &logodds,
                                        const openvdb::Int32Grid::ConstAccessor *inflated) const
{
    cluster.viewpoints.clear();
    const int radius_steps = std::max(1, params_.viewpoint_radius_steps);
    const int yaw_samples = std::max(1, params_.viewpoint_yaw_samples);
    const double r_min = params_.viewpoint_radius_min_m;
    const double r_max = std::max(params_.viewpoint_radius_max_m, r_min);
    const double dr = (radius_steps > 1) ? (r_max - r_min) / (radius_steps - 1) : 0.0;
    const double dphi = 2.0 * M_PI / yaw_samples;

    for (int k = 0; k < radius_steps; ++k)
    {
        const double r = r_min + k * dr;
        for (int j = 0; j < yaw_samples; ++j)
        {
            const double phi = -M_PI + j * dphi;
            const Eigen::Vector3d p = cluster.centroid + r * Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0);
            if (!positionAllowed(p, logodds, inflated))
            {
                continue;
            }
            const int visible = countVisible(p, cluster, logodds);
            if (visible < params_.min_visible_voxels)
            {
                continue;
            }
            Viewpoint vp;
            vp.position = p;
            vp.yaw = std::atan2(cluster.centroid.y() - p.y(), cluster.centroid.x() - p.x());
            vp.visible_voxels = visible;
            cluster.viewpoints.push_back(vp);
        }
    }
    std::stable_sort(cluster.viewpoints.begin(), cluster.viewpoints.end(),
                     [](const Viewpoint &a, const Viewpoint &b)
                     { return a.visible_voxels > b.visible_voxels; });
}

void FrontierClusters::rankedViewpoints(const Eigen::Vector3d &robot_position,
                                        std::vector<ScoredViewpoint> &out) const
{
    out.clear();
    int max_visible = 0;
    for (const FrontierCluster &c : clusters_)
    {
        if (!c.viewpoints.empty())
        {
            max_visible = std::max(max_visible, c.viewpoints.front().visible_voxels);
        }
    }
    if (max_visible <= 0)
    {
        return;
    }
    const double dist_scale = (params_.viewpoint_radius_max_m > 1e-3) ? params_.viewpoint_radius_max_m : 1.0;
    const double w_info = 0.7;
    const double w_dist = 0.3;
    for (const FrontierCluster &c : clusters_)
    {
        if (c.viewpoints.empty())
        {
            continue;
        }
        const Viewpoint &vp = c.viewpoints.front();
        ScoredViewpoint sv;
        sv.position = vp.position;
        sv.yaw = vp.yaw;
        sv.visible_voxels = vp.visible_voxels;
        sv.cluster_id = c.id;
        const double d = (vp.position - robot_position).norm();
        sv.score = w_info * (static_cast<double>(vp.visible_voxels) / max_visible) +
                   w_dist * (1.0 / (1.0 + d / dist_scale));
        out.push_back(sv);
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const ScoredViewpoint &a, const ScoredViewpoint &b)
                     { return a.score > b.score; });
}

} // namespace vdb_edt

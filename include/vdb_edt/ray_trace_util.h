#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

#include <openvdb/openvdb.h>

namespace ffa
{

// Exact voxel traversal (Amanatides & Woo) of the segment p0 -> p1, both in
// INDEX space, on the cell-centered VDB grid: voxel i spans [i-0.5, i+0.5),
// the same convention as Coord::round lookups and indexToWorld(ijk) = i * v.
// (OpenVDB's math::DDA uses floor cells [i, i+1) instead; do not mix them.)
//
// Visits every voxel the segment crosses, in order, from Coord::round(p0) to
// Coord::round(p1) inclusive. `visit(ijk, t_exit, last)` receives the segment
// parameter in [0, 1] at which the segment leaves the voxel (1 for the last
// voxel, which contains p1). Returning false from `visit` stops the
// traversal; the function then returns false, otherwise true.
template <typename VisitFn>
inline bool traverseSegment(const openvdb::Vec3d &p0,
                            const openvdb::Vec3d &p1,
                            VisitFn &&visit)
{
    openvdb::Coord c = openvdb::Coord::round(p0);
    const openvdb::Coord c_end = openvdb::Coord::round(p1);
    const openvdb::Vec3d d = p1 - p0;
    int step[3];
    double t_max[3];
    double t_delta[3];
    for (int a = 0; a < 3; ++a)
    {
        if (d[a] > 0.0)
        {
            step[a] = 1;
            t_delta[a] = 1.0 / d[a];
            t_max[a] = (static_cast<double>(c[a]) + 0.5 - p0[a]) / d[a];
        }
        else if (d[a] < 0.0)
        {
            step[a] = -1;
            t_delta[a] = -1.0 / d[a];
            t_max[a] = (static_cast<double>(c[a]) - 0.5 - p0[a]) / d[a];
        }
        else
        {
            step[a] = 0;
            t_delta[a] = std::numeric_limits<double>::infinity();
            t_max[a] = std::numeric_limits<double>::infinity();
        }
    }
    // At most |dx|+|dy|+|dz| boundary crossings; the guard only protects
    // against numeric freak cases.
    int guard = std::abs(c_end.x() - c.x()) + std::abs(c_end.y() - c.y()) +
                std::abs(c_end.z() - c.z()) + 3;
    while (c != c_end && guard-- > 0)
    {
        int a = 0;
        if (t_max[1] < t_max[a])
        {
            a = 1;
        }
        if (t_max[2] < t_max[a])
        {
            a = 2;
        }
        if (!visit(c, std::min(t_max[a], 1.0), false))
        {
            return false;
        }
        c[a] += step[a];
        t_max[a] += t_delta[a];
    }
    return visit(c_end, 1.0, true);
}

// Evidence of one LiDAR return, origin -> p, both in INDEX space, on the
// cell-centred grid. Calls on_free(ijk) for every voxel the ray leaves before
// p, and on_hit(ijk) for the voxel CONTAINING p plus the next
// hit_thickness-1 voxels behind it along the ray. A return beyond
// sensor_range (index units) is cut there and yields no hit, and the voxel
// holding the cut point gets no evidence: it was only partly observed.
template <typename FreeFn, typename HitFn>
inline void integrateLidarRay(const openvdb::Vec3d &origin,
                              const openvdb::Vec3d &p,
                              double sensor_range,
                              int hit_thickness,
                              FreeFn &&on_free,
                              HitFn &&on_hit)
{
    openvdb::Vec3d dir = p - origin;
    const double range = dir.length();
    if (range <= 0.0)
    {
        return;
    }
    dir /= range;
    const bool truncated = range > sensor_range;
    const openvdb::Vec3d end = truncated ? origin + dir * sensor_range : p;

    traverseSegment(origin, end,
                    [&](const openvdb::Coord &c, double t_exit, bool last)
                    {
                        if (!last && t_exit < 1.0)
                        {
                            on_free(c);
                        }
                        else if (last && !truncated)
                        {
                            on_hit(c);
                        }
                        return true;
                    });

    if (truncated || hit_thickness <= 1)
    {
        return;
    }
    const openvdb::Coord hit = openvdb::Coord::round(p);
    int extra = 0;
    traverseSegment(p, p + dir * static_cast<double>(hit_thickness + 1),
                    [&](const openvdb::Coord &c, double, bool)
                    {
                        if (c == hit)
                        {
                            return true;
                        }
                        on_hit(c);
                        return ++extra < hit_thickness - 1;
                    });
}

// Exact voxel traversal (Amanatides & Woo) for line-of-sight checks on the
// cell-centered VDB grid (voxel i spans [i-0.5, i+0.5) in index space).
//
// Replaces the former max-axis SAMPLED line used by
// {ObserveAstar,FovAstar}::rayTraceClear* and rayTraceClearKnownOcc: sampling
// one rounded voxel per longest-axis step skips voxels the segment actually
// crosses between consecutive samples, so a near-tangent ray could thread a
// KNOWN-OCCUPIED thin inclined slab (stair flights, window transoms) and
// certify a physically blind viewpoint (stairwell_scan debugging, 2026-08-13;
// same class as the scene3 "rounded-DDA thin-sheet skip"). This visits every
// crossed voxel.
//
// Semantics preserved from the samplers: the START and END voxels are exempt
// (the end voxel is the observation target itself, typically unknown), and
// `blocked` decides what obstructs (unknowns stay transparent at the caller).
// Returns true if no interior voxel blocks.
template <typename BlockedFn>
inline bool rayTraceVisitClear(const openvdb::math::Transform &grid_tf,
                               const openvdb::Vec3d &start_world,
                               const openvdb::Vec3d &end_world,
                               BlockedFn &&blocked)
{
    const openvdb::Vec3d p0 = grid_tf.worldToIndex(start_world);
    const openvdb::Vec3d p1 = grid_tf.worldToIndex(end_world);
    openvdb::Coord c = openvdb::Coord::round(p0);
    const openvdb::Coord c_end = openvdb::Coord::round(p1);
    if (c == c_end)
    {
        return true;
    }

    const openvdb::Vec3d d = p1 - p0;
    int step[3];
    double t_max[3];
    double t_delta[3];
    for (int a = 0; a < 3; ++a)
    {
        if (d[a] > 0.0)
        {
            step[a] = 1;
            t_delta[a] = 1.0 / d[a];
            t_max[a] = (static_cast<double>(c[a]) + 0.5 - p0[a]) / d[a];
        }
        else if (d[a] < 0.0)
        {
            step[a] = -1;
            t_delta[a] = -1.0 / d[a];
            t_max[a] = (static_cast<double>(c[a]) - 0.5 - p0[a]) / d[a];
        }
        else
        {
            step[a] = 0;
            t_delta[a] = std::numeric_limits<double>::infinity();
            t_max[a] = std::numeric_limits<double>::infinity();
        }
    }

    // A segment crosses at most |dx|+|dy|+|dz| voxel boundaries; the guard is
    // unreachable for finite inputs and only protects against numeric freak
    // cases (matching the old sampler's permissive fallthrough).
    int guard = std::abs(c_end.x() - c.x()) + std::abs(c_end.y() - c.y()) +
                std::abs(c_end.z() - c.z()) + 3;
    while (guard-- > 0)
    {
        int a = 0;
        if (t_max[1] < t_max[a])
        {
            a = 1;
        }
        if (t_max[2] < t_max[a])
        {
            a = 2;
        }
        c[a] += step[a];
        t_max[a] += t_delta[a];
        if (c == c_end)
        {
            return true;
        }
        if (blocked(c))
        {
            return false;
        }
    }
    return true;
}

// Is the straight segment between the CENTRES of voxels c0 and c1 disjoint
// from every blocked voxel cube grown by `growth` voxels on each face?
// Cubes are closed sets, so a segment that only touches a grown cube is not
// clear. Requires 0 <= growth < 0.5.
//
// This is the line of sight for anything a convex corridor is later built
// around: the corridor builder separates the segment from the same grown
// cubes, which is possible exactly when this returns true. A plain voxel
// traversal is not enough for that. Where a segment runs through a voxel
// edge or vertex it visits the cells on one side only, and which side is
// decided by rounding, so a blocked cell that the segment touches goes
// unseen.
//
// Method: walk the voxels the segment crosses. Every point of the segment
// lies in the closure of a walked voxel, and a grown cube that reaches that
// point belongs to that voxel or to one of its 26 neighbours. So for each
// walked voxel, each of the 27 cells is tested against the segment with the
// slab test (the segment parameter interval inside the grown cube, per axis,
// intersected over the axes), and `blocked` is asked only about the cells
// the segment reaches. The order in which the walk resolves ties does not
// affect the result.
//
// The end points are integers and the ungrown faces are half-integers, so
// for growth == 0 the slab quotients of a segment through an edge are equal
// rationals and IEEE division returns the same double for both: touching is
// detected exactly. For growth > 0 the intervals of a touched cube overlap by
// a margin far above rounding.
template <typename BlockedFn>
inline bool segmentClearOfGrownCubes(const openvdb::Coord &c0,
                                     const openvdb::Coord &c1,
                                     double growth,
                                     BlockedFn &&blocked)
{
    const openvdb::Vec3d p0(c0.x(), c0.y(), c0.z());
    const openvdb::Vec3d p1(c1.x(), c1.y(), c1.z());
    const double d[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    const double half = 0.5 + growth;

    // Does the segment meet the closed grown cube of voxel n?
    const auto reaches = [&](const openvdb::Coord &n)
    {
        double t_lo = 0.0;
        double t_hi = 1.0;
        for (int a = 0; a < 3; ++a)
        {
            const double rel = static_cast<double>(n[a] - c0[a]);
            if (d[a] == 0.0)
            {
                if (std::abs(rel) > half)
                {
                    return false;
                }
                continue;
            }
            // Divide (do not multiply by a reciprocal): see the note on
            // exact touching above.
            double t1 = (rel - half) / d[a];
            double t2 = (rel + half) / d[a];
            if (t1 > t2)
            {
                std::swap(t1, t2);
            }
            t_lo = std::max(t_lo, t1);
            t_hi = std::min(t_hi, t2);
            if (t_lo > t_hi)
            {
                return false;
            }
        }
        return true;
    };

    return traverseSegment(
        p0, p1,
        [&](const openvdb::Coord &v, double, bool)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                for (int dy = -1; dy <= 1; ++dy)
                {
                    for (int dz = -1; dz <= 1; ++dz)
                    {
                        const openvdb::Coord n = v.offsetBy(dx, dy, dz);
                        if (reaches(n) && blocked(n))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;
        });
}

// The first blocked grown cube that the segment between the CENTRES of c0
// and c1 meets, with the same cubes and the same notion of meeting as
// segmentClearOfGrownCubes: it returns true exactly when that function
// returns false. cube_out is the blocked voxel whose grown cube the segment
// enters at the smallest segment parameter, t_out that parameter in [0, 1].
// Cubes entered at the same parameter (a segment through an edge or a vertex
// that several blocked cubes share) are ordered by coordinate, so the answer
// does not depend on the order of the walk. Requires 0 <= growth < 0.5.
//
// A grown cube entered at parameter t is a 26-neighbour of (or equal to)
// every walked voxel whose closure contains the segment point at t. So once
// a walked voxel is left at a parameter not below the best entry found, no
// later voxel can add an earlier one and the walk stops.
template <typename BlockedFn>
inline bool firstGrownCubeOnSegment(const openvdb::Coord &c0,
                                    const openvdb::Coord &c1,
                                    double growth,
                                    BlockedFn &&blocked,
                                    openvdb::Coord &cube_out,
                                    double &t_out)
{
    const openvdb::Vec3d p0(c0.x(), c0.y(), c0.z());
    const openvdb::Vec3d p1(c1.x(), c1.y(), c1.z());
    const double d[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    const double half = 0.5 + growth;

    // Parameter at which the segment enters the closed grown cube of voxel
    // n; false when it does not meet it. Same arithmetic as the slab test of
    // segmentClearOfGrownCubes.
    const auto entry = [&](const openvdb::Coord &n, double &t_entry)
    {
        double t_lo = 0.0;
        double t_hi = 1.0;
        for (int a = 0; a < 3; ++a)
        {
            const double rel = static_cast<double>(n[a] - c0[a]);
            if (d[a] == 0.0)
            {
                if (std::abs(rel) > half)
                {
                    return false;
                }
                continue;
            }
            double t1 = (rel - half) / d[a];
            double t2 = (rel + half) / d[a];
            if (t1 > t2)
            {
                std::swap(t1, t2);
            }
            t_lo = std::max(t_lo, t1);
            t_hi = std::min(t_hi, t2);
            if (t_lo > t_hi)
            {
                return false;
            }
        }
        t_entry = t_lo;
        return true;
    };

    bool found = false;
    openvdb::Coord best(0, 0, 0);
    double best_t = 0.0;
    traverseSegment(
        p0, p1,
        [&](const openvdb::Coord &v, double t_exit, bool)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                for (int dy = -1; dy <= 1; ++dy)
                {
                    for (int dz = -1; dz <= 1; ++dz)
                    {
                        const openvdb::Coord n = v.offsetBy(dx, dy, dz);
                        double t_entry = 0.0;
                        if (!entry(n, t_entry))
                        {
                            continue;
                        }
                        if (found && (t_entry > best_t || (t_entry == best_t && !(n < best))))
                        {
                            continue;
                        }
                        if (blocked(n))
                        {
                            found = true;
                            best = n;
                            best_t = t_entry;
                        }
                    }
                }
            }
            return !(found && best_t <= t_exit);
        });

    if (found)
    {
        cube_out = best;
        t_out = best_t;
    }
    return found;
}

}  // namespace ffa

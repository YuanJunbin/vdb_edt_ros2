#ifndef VDB_EDT_MAP2D_PROJECTION_H
#define VDB_EDT_MAP2D_PROJECTION_H

#include <cstdint>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/time.hpp>

/**
 * Dense, growable 2D occupancy raster fed by VDBMap's height-band column
 * projection (VDBMap::update_map2d).
 *
 * Cells are addressed directly by VDB index coordinates (i = x index,
 * j = y index) so the raster shares the voxel grid's frame and resolution:
 * with the linear grid transform, voxel (i, j, k) is centred at
 * (i, j, k) * res and cell (i, j) spans [(i - 0.5) res, (i + 0.5) res].
 * The published nav_msgs/OccupancyGrid origin is therefore the lower-left
 * CORNER of cell (min_i, min_j), which is what nav_msgs expects.
 *
 * Values follow nav_msgs/OccupancyGrid: -1 unknown, 0 free, 100 occupied.
 * The raster grows on demand in kGrowChunk-cell steps; data outside the
 * current bounds is implicitly unknown.
 *
 * Not thread-safe by itself: the owner serialises set_cell / to_msg.
 */
class Map2DProjection
{
public:
    static constexpr int8_t UNKNOWN = -1;
    static constexpr int8_t FREE = 0;
    static constexpr int8_t OCC = 100;

    Map2DProjection(double resolution, std::string frame_id, double plane_z);

    void set_cell(int i, int j, int8_t value);
    int8_t get_cell(int i, int j) const;
    bool empty() const { return data_.empty(); }

    int width() const { return width_; }
    int height() const { return height_; }
    int min_i() const { return min_i_; }
    int min_j() const { return min_j_; }

    nav_msgs::msg::OccupancyGrid to_msg(const rclcpp::Time &stamp) const;

private:
    static constexpr int kGrowChunk = 64;

    double res_;
    std::string frame_id_;
    double plane_z_;

    int min_i_ = 0;
    int min_j_ = 0;
    int width_ = 0;
    int height_ = 0;
    std::vector<int8_t> data_; // row-major: data_[(j - min_j_) * width_ + (i - min_i_)]

    bool inside(int i, int j) const;
    void grow_to_include(int i, int j);
};

#endif

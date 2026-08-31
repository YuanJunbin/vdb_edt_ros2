#include "vdb_edt/map2d_projection.h"

#include <algorithm>
#include <utility>

Map2DProjection::Map2DProjection(double resolution, std::string frame_id, double plane_z)
    : res_(resolution), frame_id_(std::move(frame_id)), plane_z_(plane_z)
{
}

bool Map2DProjection::inside(int i, int j) const
{
    return !data_.empty() &&
           i >= min_i_ && i < min_i_ + width_ &&
           j >= min_j_ && j < min_j_ + height_;
}

void Map2DProjection::grow_to_include(int i, int j)
{
    if (data_.empty())
    {
        min_i_ = i - kGrowChunk;
        min_j_ = j - kGrowChunk;
        width_ = 2 * kGrowChunk + 1;
        height_ = 2 * kGrowChunk + 1;
        data_.assign(static_cast<size_t>(width_) * height_, UNKNOWN);
        return;
    }

    int new_min_i = min_i_;
    int new_min_j = min_j_;
    int new_max_i = min_i_ + width_ - 1;
    int new_max_j = min_j_ + height_ - 1;
    if (i < new_min_i)
    {
        new_min_i = i - kGrowChunk;
    }
    if (i > new_max_i)
    {
        new_max_i = i + kGrowChunk;
    }
    if (j < new_min_j)
    {
        new_min_j = j - kGrowChunk;
    }
    if (j > new_max_j)
    {
        new_max_j = j + kGrowChunk;
    }

    const int new_w = new_max_i - new_min_i + 1;
    const int new_h = new_max_j - new_min_j + 1;
    std::vector<int8_t> grown(static_cast<size_t>(new_w) * new_h, UNKNOWN);
    for (int jj = 0; jj < height_; ++jj)
    {
        const int8_t *src = data_.data() + static_cast<size_t>(jj) * width_;
        int8_t *dst = grown.data() +
                      static_cast<size_t>(jj + (min_j_ - new_min_j)) * new_w +
                      (min_i_ - new_min_i);
        std::copy(src, src + width_, dst);
    }
    data_.swap(grown);
    min_i_ = new_min_i;
    min_j_ = new_min_j;
    width_ = new_w;
    height_ = new_h;
}

void Map2DProjection::set_cell(int i, int j, int8_t value)
{
    if (!inside(i, j))
    {
        if (value == UNKNOWN)
        {
            return; // implicit outside the raster
        }
        grow_to_include(i, j);
    }
    data_[static_cast<size_t>(j - min_j_) * width_ + (i - min_i_)] = value;
}

int8_t Map2DProjection::get_cell(int i, int j) const
{
    if (!inside(i, j))
    {
        return UNKNOWN;
    }
    return data_[static_cast<size_t>(j - min_j_) * width_ + (i - min_i_)];
}

nav_msgs::msg::OccupancyGrid Map2DProjection::to_msg(const rclcpp::Time &stamp) const
{
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.info.map_load_time = stamp;
    msg.info.resolution = static_cast<float>(res_);
    msg.info.width = static_cast<uint32_t>(width_);
    msg.info.height = static_cast<uint32_t>(height_);
    // Lower-left corner of cell (min_i_, min_j_); voxel centres sit at index * res.
    msg.info.origin.position.x = (min_i_ - 0.5) * res_;
    msg.info.origin.position.y = (min_j_ - 0.5) * res_;
    msg.info.origin.position.z = plane_z_;
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(data_.begin(), data_.end());
    return msg;
}

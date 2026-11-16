#ifndef GUIDE_DOG_TRACKING__MAP_MASK_HPP_
#define GUIDE_DOG_TRACKING__MAP_MASK_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "guide_dog_tracking/types.hpp"

// Step 2 of the tracker: foreground from the static 2D map. A point is
// foreground (a person, moved furniture, an open door) when it lands on a
// known free cell outside the inflated walls. Walls and fixed furniture are
// background, and so is unknown space (outside the map, behind glass).
class MapMask
{
public:
  MapMask() = default;

  // Builds the inflated foreground lookup mask from an OccupancyGrid.
  // A cell is marked foreground-eligible (keep_ = 1) only if it is known free
  // and lies outside the circular inflation radius of any occupied cell.
  MapMaskStats build(
    const nav_msgs::msg::OccupancyGrid & grid,
    double inflation_radius,
    int occupied_threshold = 65);

  // Returns true if (x, y) in the map frame lands on a foreground-eligible cell.
  bool isForeground(float x, float y) const;

  // The mask for RViz, on the grid it was built from: foreground-eligible 0,
  // inflation 50, occupied 100, unknown -1. Empty data if grid is not that grid.
  nav_msgs::msg::OccupancyGrid toGrid(const nav_msgs::msg::OccupancyGrid & grid) const;

  bool ready() const {return !keep_.empty();}
  const std::string & frame_id() const {return frame_id_;}

private:
  std::string frame_id_;
  int width_ = 0;
  int height_ = 0;
  int occupied_threshold_ = 65;
  float resolution_ = 0.0f;
  float inv_resolution_ = 0.0f;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
  float origin_cos_ = 1.0f;
  float origin_sin_ = 0.0f;

  // 1 = known free & outside inflated walls (keep as foreground), 0 = wall / inflated / unknown
  std::vector<std::uint8_t> keep_;
};

#endif  // GUIDE_DOG_TRACKING__MAP_MASK_HPP_

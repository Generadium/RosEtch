#include <rosetch_rviz/route_processor.hpp>

int main() {
  nav_msgs::msg::OccupancyGrid map;
  return rosetch_rviz::RouteProcessor::validMap(map) ? 1 : 0;
}

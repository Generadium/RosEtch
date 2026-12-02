#include <rosetch_rviz/control_panel.hpp>
#include <rosetch_rviz/drawing_tool.hpp>

int main() {
  // Constructing a tool requires no display initialization or ROS context.
  rosetch_rviz::DrawingTool tool;
  return sizeof(rosetch_rviz::ControlPanel) == 0;
}

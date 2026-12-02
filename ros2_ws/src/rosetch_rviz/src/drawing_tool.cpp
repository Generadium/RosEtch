#include "rosetch_rviz/drawing_tool.hpp"
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_rendering/render_window.hpp>
#include <OgreCamera.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <OgreRenderWindow.h>
#include <pluginlib/class_list_macros.hpp>
#include <cmath>
namespace rosetch_rviz {
DrawingTool::DrawingTool() { shortcut_key_ = 'd'; }
void DrawingTool::onInitialize() { runtime_ = Runtime::acquire(); setName("Draw route"); }
void DrawingTool::activate() { setStatus("Drag the left mouse button to draw one route. Reset before drawing again."); }
void DrawingTool::interrupt(const QString &reason) { if (dragging_ && runtime_) runtime_->route.invalidate(reason); dragging_ = false; }
void DrawingTool::deactivate() { interrupt("Drawing tool deactivated; Reset to draw again"); }
bool DrawingTool::project(rviz_common::ViewportMouseEvent &event, Point &point) {
  if (!event.panel || !context_ || !runtime_) return false;
  auto *viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(event.panel->getRenderWindow());
  if (!viewport || !viewport->getCamera() || viewport->getActualWidth() == 0 || viewport->getActualHeight() == 0) return false;
  Ogre::Vector3 origin; Ogre::Quaternion rotation;
  // Let RViz supply its own clock type for the latest map-to-fixed transform.
  // A default rclcpp::Time(0) uses system time and throws with RViz's ROS clock.
  if (!context_->getFrameManager()->getTransform(runtime_->config.map_frame.toStdString(), origin, rotation)) return false;
  const Ogre::Vector3 normal = rotation * Ogre::Vector3::UNIT_Z;
  const auto ray = viewport->getCamera()->getCameraToViewportRay(
    static_cast<float>(event.x * event.device_pixel_ratio) / viewport->getActualWidth(),
    static_cast<float>(event.y * event.device_pixel_ratio) / viewport->getActualHeight());
  const auto hit = ray.intersects(Ogre::Plane(normal, origin));
  if (!hit.first || !std::isfinite(hit.second) || hit.second < 0) return false;
  const auto local = rotation.Inverse() * (ray.getPoint(hit.second) - origin);
  point.x = local.x; point.y = local.y; point.z = 0;
  return std::isfinite(point.x) && std::isfinite(point.y);
}
int DrawingTool::processMouseEvent(rviz_common::ViewportMouseEvent &event) {
  if (!runtime_ || !runtime_->navigation) return Render;
  runtime_->navigation->refresh();
  auto &model = runtime_->route;
  if (dragging_ && (event.type == QEvent::MouseButtonPress || event.type == QEvent::MouseButtonDblClick)) { interrupt("Second press interrupted drawing; Reset to draw again"); return Render; }
  if (dragging_ && !event.left() && !event.leftUp()) { interrupt("Mouse release was lost; Reset to draw again"); return Render; }
  if (dragging_ && (!model.ready || model.execution.state != RouteState::Drawing)) { interrupt("Navigation readiness lost during drawing"); return Render; }
  if (event.leftDown()) {
    if (!model.canDraw()) return Render;
    Point p;
    if (!project(event, p)) { model.execution.state = RouteState::Drawing; model.invalidate("Invalid pointer projection; Reset to draw again"); return Render; }
    dragging_ = model.begin(p);
  } else if (dragging_) {
    Point p;
    if (!project(event, p)) { interrupt("Invalid pointer projection; Reset to draw again"); return Render; }
    if (event.leftUp()) {
      dragging_ = false;
      if (const auto *map = runtime_->navigation->map()) model.release(p, *map);
      else model.invalidate("Occupancy grid unavailable");
    } else if (event.left()) model.sample(p);
  }
  return Render;
}
}
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::DrawingTool, rviz_common::Tool)

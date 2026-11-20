#include "rosetch_rviz/drawing_tool.hpp"
#include "rosetch_rviz/navigation_client.hpp"
#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/render_window.hpp>

namespace rosetch_rviz {
DrawingTool::DrawingTool() { shortcut_key_ = 'd'; }
void DrawingTool::onInitialize() {
  setName("Draw Route");
  setDescription("Drag a single continuous route on the selected saved map.");
  try {
    runtime_ = NavigationClient::acquire();
  } catch (const std::exception &e) {
    setStatus(QString::fromUtf8(e.what()));
  }
}
void DrawingTool::activate() {
  setCursor(QCursor(Qt::CrossCursor));
  if (runtime_)
    setStatus(runtime_->status());
}
void DrawingTool::interruptDrawing() {
  if (!dragging_ || !runtime_)
    return;
  dragging_ = false;
  runtime_->model().projection_failed = true;
  if (runtime_->map())
    runtime_->model().finishDrawing(*runtime_->map());
  runtime_->routeChanged();
}
void DrawingTool::deactivate() { interruptDrawing(); }
int DrawingTool::processMouseEvent(rviz_common::ViewportMouseEvent &event) {
  if (!runtime_ || !runtime_->map())
    return 0;
  auto &model = runtime_->model();
  if (event.leftDown() && !model.canDraw()) {
    setStatus(runtime_->status());
    return 0;
  }
  if (!event.leftDown() && !dragging_)
    return 0;
  // Lost button release (pointer left the viewport): reject the incomplete
  // stroke.
  if (dragging_ && !event.left() && !event.leftUp()) {
    interruptDrawing();
    return Render;
  }
  if (dragging_ && !model.ready) {
    interruptDrawing();
    return Render;
  }
  geometry_msgs::msg::Point point;
  bool projected = false;
  auto *window = event.panel->getRenderWindow();
  auto *viewport =
      rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(window);
  Ogre::Vector3 translation;
  Ogre::Quaternion rotation;
  if (viewport && viewport->getActualWidth() > 0 &&
      viewport->getActualHeight() > 0 && event.x >= 0 && event.y >= 0 &&
      event.x < static_cast<int>(viewport->getActualWidth()) &&
      event.y < static_cast<int>(viewport->getActualHeight()) &&
      context_->getFrameManager()->getTransform(
          runtime_->deployment().map_frame.toStdString(), translation,
          rotation)) {
    const auto ray = viewport->getCamera()->getCameraToViewportRay(
        static_cast<float>(event.x) / viewport->getActualWidth(),
        static_cast<float>(event.y) / viewport->getActualHeight());
    const double z = runtime_->map()->info.origin.position.z;
    Ogre::Plane plane(
        rotation * Ogre::Vector3::UNIT_Z,
        translation + rotation * Ogre::Vector3(0, 0, static_cast<float>(z)));
    const auto intersection = ray.intersects(plane);
    if (intersection.first && intersection.second >= 0) {
      const auto local = rotation.Inverse() *
                         (ray.getPoint(intersection.second) - translation);
      point.x = local.x;
      point.y = local.y;
      point.z = z;
      projected = std::isfinite(point.x) && std::isfinite(point.y);
    }
  }
  if (event.leftDown()) {
    if (!projected) {
      setStatus("Cannot project onto the map plane.");
      return 0;
    }
    dragging_ = model.beginDrawing(point);
  } else if (projected) {
    model.appendPoint(point, event.leftUp());
  } else {
    model.projection_failed = true;
  }
  if (event.leftUp() && dragging_) {
    dragging_ = false;
    model.finishDrawing(*runtime_->map());
  }
  runtime_->routeChanged();
  return Render;
}
} // namespace rosetch_rviz
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::DrawingTool, rviz_common::Tool)

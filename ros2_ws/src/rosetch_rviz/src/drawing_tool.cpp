#include "rosetch_rviz/drawing_tool.hpp"
#include "rosetch_rviz/navigation_client.hpp"
#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/render_window.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <cmath>

namespace rosetch_rviz {
DrawingTool::DrawingTool() {shortcut_key_='d';}
DrawingTool::~DrawingTool() {deactivate();}
void DrawingTool::onInitialize() {
  setName("Draw Route"); setDescription("Draw one continuous route in known map space");
  try {runtime_=NavigationClient::acquire();}
  catch (const std::exception &error) {setStatus(QString::fromUtf8(error.what()));}
}
void DrawingTool::activate() {
  setCursor(QCursor(Qt::CrossCursor));
  if (runtime_) setStatus(runtime_->status());
}
void DrawingTool::deactivate() {
  if (runtime_ && runtime_->route().state()==RouteState::Drawing) runtime_->interruptStroke();
}
int DrawingTool::processMouseEvent(rviz_common::ViewportMouseEvent &event) {
  if (!runtime_) return 0;
  const bool drawing=runtime_->route().state()==RouteState::Drawing;
  if (!event.leftDown() && !drawing) return 0;
  if (event.leftDown() && drawing) return input(Pointer::Press,std::nullopt,true);
  if (drawing && !event.left() && !event.leftUp()) return input(Pointer::Leave,std::nullopt,false);
  const auto kind=event.leftDown()?Pointer::Press:event.leftUp()?Pointer::Release:Pointer::Move;
  return input(kind,project(event),event.left());
}
int DrawingTool::input(Pointer kind,const std::optional<Point> &point,bool held) {
  if (!runtime_) return 0;
  const bool drawing=runtime_->route().state()==RouteState::Drawing;
  if (kind==Pointer::Press) {
    if (drawing) runtime_->interruptStroke();
    else if (point) runtime_->beginStroke(*point);
    else setStatus("Pointer cannot be projected onto the selected map plane");
  } else if (drawing) {
    if (kind==Pointer::Leave || (!held && kind!=Pointer::Release) || !point) runtime_->interruptStroke();
    else {
      runtime_->sampleStroke(*point,kind==Pointer::Release);
      if (kind==Pointer::Release) runtime_->finishStroke();
    }
  }
  setStatus(runtime_->status()); return Render;
}
std::optional<Point> DrawingTool::project(const rviz_common::ViewportMouseEvent &event) const {
  if (!context_ || !runtime_ || !runtime_->grid() || !event.panel) return std::nullopt;
  auto *window=event.panel->getRenderWindow();
  if (!window) return std::nullopt;
  auto *viewport=rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(window);
  if (!viewport || !viewport->getActualWidth() || !viewport->getActualHeight() ||
      event.x<0 || event.y<0 || event.x>=int(viewport->getActualWidth()) || event.y>=int(viewport->getActualHeight())) return std::nullopt;
  Ogre::Vector3 offset; Ogre::Quaternion rotation;
  if (!context_->getFrameManager()->getTransform(runtime_->settings().map_frame.toStdString(),offset,rotation)) return std::nullopt;
  const double z=runtime_->grid()->info.origin.position.z;
  const auto ray=viewport->getCamera()->getCameraToViewportRay(
    float(event.x)/viewport->getActualWidth(),float(event.y)/viewport->getActualHeight());
  const Ogre::Plane plane(rotation*Ogre::Vector3::UNIT_Z,offset+rotation*Ogre::Vector3(0,0,float(z)));
  const auto hit=ray.intersects(plane);
  if (!hit.first || hit.second<0) return std::nullopt;
  const auto projected=rotation.Inverse()*(ray.getPoint(hit.second)-offset);
  Point result; result.x=projected.x; result.y=projected.y; result.z=z;
  if (!std::isfinite(result.x) || !std::isfinite(result.y) || !std::isfinite(result.z)) return std::nullopt;
  return result;
}
}
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::DrawingTool,rviz_common::Tool)

#pragma once
#include <memory>
#include <rviz_common/tool.hpp>

namespace rosetch_rviz {
class NavigationClient;
class DrawingTool : public rviz_common::Tool {
  Q_OBJECT
public:
  DrawingTool();
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent &event) override;

private:
  std::shared_ptr<NavigationClient> runtime_;
  bool dragging_{false};
  void interruptDrawing();
};
} // namespace rosetch_rviz

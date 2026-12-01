#pragma once
#include "rosetch_rviz/runtime.hpp"
#include <rviz_common/tool.hpp>
namespace rosetch_rviz {
class DrawingTool : public rviz_common::Tool {
  Q_OBJECT
public:
  DrawingTool();
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent &event) override;
private:
  std::shared_ptr<Runtime> runtime_;
  bool dragging_ = false;
  bool project(rviz_common::ViewportMouseEvent &event, Point &point);
  void interrupt(const QString &reason);
};
}

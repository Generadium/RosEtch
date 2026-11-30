#pragma once
#include "rosetch_rviz/route_processor.hpp"
#include <rviz_common/tool.hpp>
#include <memory>
#include <optional>

namespace rosetch_rviz {
class NavigationClient;
class DrawingTool : public rviz_common::Tool {
  Q_OBJECT
public:
  DrawingTool();
  ~DrawingTool() override;
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent &event) override;
protected:
  enum class Pointer { Press,Move,Release,Leave };
  int input(Pointer kind,const std::optional<Point> &projected,bool held);
private:
  std::shared_ptr<NavigationClient> runtime_;
  std::optional<Point> project(const rviz_common::ViewportMouseEvent &event) const;
};
}

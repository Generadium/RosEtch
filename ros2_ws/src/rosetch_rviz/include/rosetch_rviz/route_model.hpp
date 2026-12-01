#pragma once
#include "rosetch_rviz/navigation_state.hpp"
#include "rosetch_rviz/route_processor.hpp"
#include <QObject>
namespace rosetch_rviz {
class RouteModel : public QObject {
  Q_OBJECT
public:
  explicit RouteModel(QObject *parent = nullptr) : QObject(parent) {}
  NavigationState execution;
  std::vector<Point> drawing;
  Poses finalized, submitted;
  QString selected_yaml, error;
  bool ready = false;
  bool canDraw() const { return ready && execution.state == RouteState::Empty; }
  bool begin(const Point &point);
  void sample(const Point &point);
  void release(const Point &point, const nav_msgs::msg::OccupancyGrid &map);
  void invalidate(const QString &reason);
  bool revalidate(const nav_msgs::msg::OccupancyGrid &map);
  bool reset();
  void notify() { emit changed(); }
signals:
  void changed();
  void drawingChanged();
};
}

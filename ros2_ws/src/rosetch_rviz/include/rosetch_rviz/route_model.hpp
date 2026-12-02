#pragma once
#include "rosetch_rviz/navigation_state.hpp"
#include "rosetch_rviz/route_processor.hpp"
#include <QObject>
#include <atomic>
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
  bool stopping() const { return stopping_.load(); }
  // May be called from ROS's signal thread; route data stays GUI-owned.
  void shutdown() { stopping_ = true; }
  bool canDraw() const { return !stopping() && ready && execution.state == RouteState::Empty; }
  bool begin(const Point &point);
  void sample(const Point &point);
  void release(const Point &point, const nav_msgs::msg::OccupancyGrid &map);
  void invalidate(const QString &reason);
  bool revalidate(const nav_msgs::msg::OccupancyGrid &map);
  bool reset();
  void notify() { emit changed(); }
private:
  std::atomic<bool> stopping_{false};
signals:
  void changed();
  void drawingChanged();
};
}

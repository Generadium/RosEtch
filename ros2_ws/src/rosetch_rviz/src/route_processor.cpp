#include "rosetch_rviz/route_processor.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace rosetch_rviz {
namespace {
double xy(const Point &a, const Point &b) { return std::hypot(a.x-b.x, a.y-b.y); }
bool finitePoint(const Point &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
struct CellPoint { double x, y; };
class GridTrace {
  const nav_msgs::msg::OccupancyGrid &grid_;
  double cosine_, sine_;
public:
  explicit GridTrace(const nav_msgs::msg::OccupancyGrid &grid) : grid_(grid) {
    const auto &q = grid.info.origin.orientation;
    const double angle = 2 * std::atan2(q.z, q.w);
    cosine_ = std::cos(angle); sine_ = std::sin(angle);
  }
  CellPoint coordinates(const Point &p) const {
    const auto &origin = grid_.info.origin.position;
    const double dx=p.x-origin.x, dy=p.y-origin.y;
    return {(cosine_*dx+sine_*dy)/grid_.info.resolution,
            (-sine_*dx+cosine_*dy)/grid_.info.resolution};
  }
  bool inside(CellPoint p) const {
    return std::isfinite(p.x) && std::isfinite(p.y) && p.x>=0 && p.y>=0 &&
      p.x<grid_.info.width && p.y<grid_.info.height;
  }
  int value(int x, int y) const {
    if (x<0 || y<0 || x>=static_cast<int>(grid_.info.width) ||
        y>=static_cast<int>(grid_.info.height)) return -1;
    return grid_.data[static_cast<size_t>(y)*grid_.info.width+x];
  }
  bool free(const Point &p) const {
    auto c=coordinates(p);
    return finitePoint(p) && inside(c) && value(static_cast<int>(c.x),static_cast<int>(c.y))==0;
  }
  bool charted(CellPoint p) const {
    if (!inside(p)) return false;
    // Include both sides of internal grid boundaries, using the rounded edge
    // consistently even when floating-point rotation lands just below it.
    const int x=static_cast<int>(p.x), y=static_cast<int>(p.y);
    auto other=[](double v, int cell, unsigned size) {
      const double edge=std::round(v);
      if (edge<=0 || edge>=size || std::abs(v-edge)>1e-12) return cell;
      return cell==static_cast<int>(edge) ? cell-1 : static_cast<int>(edge);
    };
    const int ox=other(p.x,x,grid_.info.width), oy=other(p.y,y,grid_.info.height);
    return value(x,y)!=-1 && value(ox,y)!=-1 && value(x,oy)!=-1 && value(ox,oy)!=-1;
  }
  bool segment(const Point &a, const Point &b) const {
    if (!finitePoint(a) || !finitePoint(b)) return false;
    const auto first=coordinates(a), last=coordinates(b);
    if (!inside(first) || !inside(last)) return false;
    // Parameterize all crossings of cell boundaries. Between consecutive
    // crossings the segment occupies one cell (or lies on a shared edge).
    std::vector<double> crossings{0,1};
    auto boundaries=[&](double u, double v) {
      if (u==v) return;
      const int lo=static_cast<int>(std::floor(std::min(u,v)))+1;
      const int hi=static_cast<int>(std::floor(std::max(u,v)));
      for (int edge=lo; edge<=hi; ++edge) {
        const double t=(edge-u)/(v-u);
        if (t>0 && t<1) crossings.push_back(t);
      }
    };
    boundaries(first.x,last.x); boundaries(first.y,last.y);
    std::sort(crossings.begin(),crossings.end());
    auto at=[&](double t) {
      if (t==0) return first;
      if (t==1) return last;
      return CellPoint{first.x+t*(last.x-first.x),first.y+t*(last.y-first.y)};
    };
    for (size_t i=0;i<crossings.size();++i) {
      if (!charted(at(crossings[i]))) return false;
      if (i && !charted(at((crossings[i-1]+crossings[i])/2))) return false;
    }
    return true;
  }
};
double deviation(const Point &p, const Point &a, const Point &b) {
  const double dx=b.x-a.x,dy=b.y-a.y;
  const double length=std::hypot(dx,dy);
  if (length==0) return xy(p,a);
  const double t=std::clamp(((p.x-a.x)*(dx/length)+(p.y-a.y)*(dy/length))/length,0.,1.);
  return std::hypot(p.x-(a.x+t*dx),p.y-(a.y+t*dy));
}
std::vector<Point> rdp(const std::vector<Point> &line) {
  std::vector<bool> retained(line.size()); retained.front()=retained.back()=true;
  std::vector<std::pair<size_t,size_t>> intervals{{0,line.size()-1}};
  while (!intervals.empty()) {
    const auto [left,right]=intervals.back(); intervals.pop_back();
    double maximum=RouteProcessor::simplify_error;
    size_t pivot=right;
    for (size_t i=left+1;i<right;++i) {
      const double d=deviation(line[i],line[left],line[right]);
      if (d>maximum) { maximum=d; pivot=i; }
    }
    if (pivot!=right) {
      retained[pivot]=true;
      intervals.emplace_back(left,pivot); intervals.emplace_back(pivot,right);
    }
  }
  std::vector<Point> result;
  for (size_t i=0;i<line.size();++i) if (retained[i]) result.push_back(line[i]);
  return result;
}
}
bool RouteProcessor::validGrid(const nav_msgs::msg::OccupancyGrid &grid) {
  const auto &i=grid.info; const auto &q=i.origin.orientation;
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  return !grid.header.frame_id.empty() && i.width && i.height &&
    i.width<static_cast<unsigned>(std::numeric_limits<int>::max()) &&
    i.height<static_cast<unsigned>(std::numeric_limits<int>::max()) &&
    grid.data.size()==static_cast<uint64_t>(i.width)*i.height &&
    std::isfinite(i.resolution) && i.resolution>0 && finitePoint(i.origin.position) &&
    std::isfinite(norm) && std::abs(norm-1)<=0.001 &&
    std::abs(q.x)<1e-9 && std::abs(q.y)<1e-9 &&
    std::all_of(grid.data.begin(),grid.data.end(),[](int v){return v==-1 || v==0 || v==100;});
}
RouteResult RouteProcessor::generate(const std::vector<Point> &stroke,
    const nav_msgs::msg::OccupancyGrid &grid, bool interrupted) {
  auto error=[](std::string message) { return RouteResult{{},std::move(message)}; };
  if (interrupted) return error("Drawing interrupted or pointer projection failed. Reset to redraw.");
  if (!validGrid(grid)) return error("The occupancy grid is invalid or is not trinary.");
  if (stroke.size()<2) return error("Draw two distinct points before releasing.");
  GridTrace trace(grid);
  for (size_t i=1;i<stroke.size();++i)
    if (!trace.segment(stroke[i-1],stroke[i])) return error("The drawing touches unknown or out-of-map cells.");
  if (!trace.free(stroke.front()) || !trace.free(stroke.back()))
    return error("Both drawing endpoints must be in free cells.");
  const auto simplified=rdp(stroke);
  std::vector<Point> samples{simplified.front()};
  for (size_t i=1;i<simplified.size();++i) {
    const auto &a=simplified[i-1], &b=simplified[i];
    const double length=xy(a,b);
    if (length<distinct_distance) continue;
    const auto count=static_cast<size_t>(std::ceil(length/subdivision_length));
    for (size_t j=1;j<=count;++j) {
      const double t=static_cast<double>(j)/count;
      Point point=b;
      if (j!=count) { point.x=a.x+t*(b.x-a.x); point.y=a.y+t*(b.y-a.y); point.z=a.z+t*(b.z-a.z); }
      samples.push_back(point);
    }
  }
  std::vector<Point> points;
  for (size_t i=0;i<samples.size();++i) {
    if (i && i+1<samples.size() && !trace.free(samples[i])) continue;
    if (points.empty() || xy(points.back(),samples[i])>=distinct_distance) points.push_back(samples[i]);
  }
  if (points.size()<2) return error("Processing left fewer than two distinct waypoints.");
  for (size_t i=1;i<points.size();++i)
    if (!trace.segment(points[i-1],points[i])) return error("Processed segments touch unknown or out-of-map cells.");
  RouteResult result;
  for (size_t i=0;i<points.size();++i) {
    const size_t from=i+1<points.size()?i:i-1, to=from+1;
    const double heading=std::atan2(points[to].y-points[from].y,points[to].x-points[from].x);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id=grid.header.frame_id; pose.pose.position=points[i];
    pose.pose.orientation.z=std::sin(heading/2); pose.pose.orientation.w=std::cos(heading/2);
    result.poses.push_back(pose);
  }
  return result;
}
}

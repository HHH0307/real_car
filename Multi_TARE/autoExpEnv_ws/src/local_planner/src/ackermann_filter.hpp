#pragma once
#include <algorithm>
#include <cmath>

namespace car1_ackermann {
// The planner publishes the shared FIRST segment of each group. Only this
// segment is executed. Later branches still contribute collision/goal scores.
constexpr int forward_bin = 18; // 10 * bin - 180 degrees

struct Point { double x, y; };

// Fixed-size rectangle in metres. Path library scaling must not scale the body.
struct Footprint {
  double front, rear, half_width, offset, horizon;
  template<class Cloud>
  bool clear(const Cloud& cloud, double k, double threshold) const {
    const int steps=static_cast<int>(std::ceil(horizon/.05));
    for(int i=0;i<=steps;++i) {
      const double d=horizon*i/steps, a=k*d, cs=std::cos(a), sn=std::sin(a);
      const double x=std::abs(k)>1e-6 ? sn/k : d;
      const double y=std::abs(k)>1e-6 ? (1.-cs)/k : 0.;
      for(const auto& p:cloud) {
        if(p.intensity<=threshold) continue;
        const double dx=p.x+offset-x, dy=p.y-y;
        const double u=dx*cs+dy*sn-offset, v=-dx*sn+dy*cs;
        if(u>=-rear && u<=front && std::abs(v)<=half_width) return false;
      }
    }
    return true;
  }
};

template<class Points>
double weight(const Points& pts, double scale, double range, double goal, double bearing, double max_k, double offset, double& command_k) {
  if (pts.size()<2 || !(scale>0 && range>0 && goal>0) ||
      !std::isfinite(bearing) || std::abs(bearing)>=90.) return 0.;
  const auto xy = [&](int i) { return Point{scale*pts[i].x,scale*pts[i].y}; };
  const auto dist = [](Point a, Point b) { return std::hypot(a.x-b.x,a.y-b.y); };
  const Point origin{0.,0.};
  Point prev=xy(0), target=prev;
  if (!(dist(prev,origin)<=.08)) return 0.;
  double peak=0.;
  int last=0;
  for (int i=1; i<static_cast<int>(pts.size()); ++i) {
    const Point p=xy(i);
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return 0.;
    if (std::sqrt(pts[i].x*pts[i].x+pts[i].y*pts[i].y)>range/scale ||
        std::sqrt(pts[i].x*pts[i].x+pts[i].y*pts[i].y)>goal/scale) break;
    if (p.x<0 || p.x<prev.x || dist(p,prev)>.10) return 0.;
    if (i==1 && (p.x<=0 || std::abs(p.y)>.02*p.x)) return 0.;
    // Five-sample spacing avoids amplifying PLY rounding at 1 cm resolution.
    if (i>=10) {
      const Point a=xy(i-10), b=xy(i-5);
      const double denom=dist(a,b)*dist(b,p)*dist(a,p);
      if (!(denom>1e-10)) return 0.;
      const double k=2*std::abs((b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x))/denom;
      if (!(k<=max_k)) return 0.;
      peak=std::max(peak,k);
    }
    if (dist(target,origin)<.60) target=p;
    last=i;
    prev=p;
  }
  if (last<10 || dist(prev,origin)<.20 || target.x<=.10) return 0.;
  // Same rear axle and lookahead convention as Pure Pursuit.
  target.x += offset;
  const double k=2*target.y/(target.x*target.x+target.y*target.y);
  if (!(std::abs(k)<=max_k)) return 0.;
  command_k=k;
  const double heading=std::atan2(prev.y,prev.x);
  const double alignment=std::cos(bearing*std::acos(-1.)/180.-heading);
  if (alignment<=0.) return 0.;
  return (.25+.75*alignment)/(1.+.25*peak/max_k);
}
}

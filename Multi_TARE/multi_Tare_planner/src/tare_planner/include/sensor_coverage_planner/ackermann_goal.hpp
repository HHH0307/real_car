#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include <cstdint>

namespace car1_goal {
struct Goal { double x,y; };
struct Arc { double k,length; };

// Require three consecutive fresh negative observations. Never generate a
// drive target from the return route while waiting for confirmation.
struct ReturnCheck {
  int empty = 0;
  bool confirmed = false;
  void update(bool fresh, bool requested, bool local_work) {
    if (!fresh || !requested || local_work) empty = 0;
    else empty = std::min(3, empty+1);
    confirmed = empty == 3;
  }
};

struct Footprint {
  double front=.45, rear=.45, half_width=.45;
  bool contains(double x, double y, double yaw) const {
    const double c=std::cos(yaw), s=std::sin(yaw);
    const double u=x*c+y*s, v=y*c-x*s;
    return !std::isfinite(u+v) || (u>=-rear && u<=front && std::abs(v)<=half_width);
  }
};

inline bool retain(double age,double distance,double change,bool supported) {
  // A recently feasible local path may keep its goal across a larger
  // target change, but only while the new route still points the same way.
  return age>=0 && age<(supported ? 2.5 : 1.5) && distance>=.60 &&
         change<=(supported ? .80 : .45);
}

// Goal coordinates are IMU-relative. Pursuit starts at the rear axle.
inline bool arc(Goal delta,double yaw,Arc& a,double limit=.50,double offset=0.) {
  const double c=std::cos(yaw), s=std::sin(yaw);
  const double x=c*delta.x+s*delta.y+offset, y=-s*delta.x+c*delta.y;
  const double d2=x*x+y*y;
  if (!(x>offset && delta.x*delta.x+delta.y*delta.y>=.25*.25 && std::isfinite(d2))) return false;
  a.k=2*y/d2;
  if (!(std::abs(a.k)<=limit+1e-10)) return false;
  a.length=std::abs(a.k)<1e-8 ? std::sqrt(d2) : 2*std::atan2(y,x)/a.k;
  return std::isfinite(a.length) && a.length>0;
}
inline Goal sample(Arc a,double yaw,double fraction) {
  const double d=fraction*a.length, h=d*a.k/2;
  const double chord=std::abs(h)<1e-8 ? d : d*std::sin(h)/h;
  return {chord*std::cos(yaw+h),chord*std::sin(yaw+h)};
}

// Hints are relative map vectors to visible, connected exploration goals.
// Test at most 35 endpoints, independently of the number of viewpoints.
template<class Accept>
bool rollingStep(const std::vector<Goal>& hints, double yaw, double limit,
                 Accept accept, Goal& result, double max_k=.50, double offset=0.) {
  if (hints.empty() || !std::isfinite(yaw) || !std::isfinite(limit)) return false;
  double best = .08;  // minimum useful reduction in distance, in metres
  bool found = false;
  for (double k : {0., .5*max_k, -.5*max_k, .8*max_k, -.8*max_k, max_k, -max_k}) {
    for (double length : {1.5, 1.2, .9, .6, .45}) {
      if (length > limit) continue;
      // Express the rear-axle arc endpoint relative to the initial IMU.
      Goal p = sample({k, length+offset}, yaw, 1.);
      p.x -= offset*std::cos(yaw);
      p.y -= offset*std::sin(yaw);
      double score = 0.;
      for (const Goal& h : hints) {
        const double distance = std::hypot(h.x, h.y);
        if (!std::isfinite(distance) || distance < length ||
            h.x*std::cos(yaw) + h.y*std::sin(yaw) <= 0.) continue;
        const double progress = distance - std::hypot(h.x-p.x, h.y-p.y);
        score = std::max(score, progress - .05*std::abs(k));
      }
      if (score > best && accept(p)) {
        best = score;
        result = p;
        found = true;
      }
    }
  }
  return found;
}

// Match the actual map point and its original ROS stamp. Expiration uses
// monotonic time. Missing feedback is never treated as a path rejection.
class Rejections {
  struct Entry { Goal point; double until; };
  std::deque<Entry> entries_;
  int64_t stamp_=-1;
  Goal current_{0,0};
public:
  double success_=-1.;
  void issue(int64_t stamp, Goal p) { stamp_=stamp; current_=p; success_=-1.; }
  void feasible(int64_t stamp, Goal p, double t) {
    if (stamp_>=0 && stamp==stamp_ && p.x==current_.x && p.y==current_.y) success_=t;
  }
  bool supported(double t) const {
    return stamp_>=0 && success_>=0 && t>=success_ && t-success_<.25;
  }
  void cancel() { stamp_=-1; }
  bool reject(int64_t stamp,Goal p,double t) {
    if(stamp_<0 || stamp!=stamp_ || p.x!=current_.x || p.y!=current_.y) return false;
    entries_.push_back({p,t+4.0});
    if(entries_.size()>8) entries_.pop_front();
    cancel();
    return true;
  }
  bool blocked(Goal p, Goal robot,double t) const {
    for(const auto& e:entries_) {
      if(t>=e.until) continue;
      if(std::hypot(p.x-e.point.x,p.y-e.point.y)<.35) return true;
      const double x=p.x-robot.x,y=p.y-robot.y;
      const double u=e.point.x-robot.x,v=e.point.y-robot.y;
      // Avoid selecting the same blocked direction a little farther away.
      if(x*u+y*v>.99*std::hypot(x,y)*std::hypot(u,v)) return true;
    }
    return false;
  }
};
}

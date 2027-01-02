#include "sensor_coverage_planner/ackermann_goal.hpp"
#include <cassert>
#include <iostream>
using namespace car1_goal;
int main(){
  ReturnCheck home;
  home.update(true,true,false); home.update(true,true,false); assert(!home.confirmed);
  home.update(false,true,false); assert(home.empty==0);
  for(int i=0;i<3;++i) home.update(true,true,false);
  assert(home.confirmed);
  home.update(true,true,true); assert(!home.confirmed);
  home.update(true,false,false); assert(!home.confirmed);
  Footprint body; body.front=.38; body.rear=.2875; body.half_width=.2634;
  assert(body.contains(.38,.2634,0) && !body.contains(-.30,0,0));
  assert(body.contains(0,.35,M_PI/2) && !body.contains(.35,0,M_PI/2));
  assert(body.contains(NAN,0,0));
  assert(retain(1.,.70,.2,true) && !retain(2.5,.7,.2,true));
  assert(!retain(.5,.59,.2,true) && !retain(.9,.7,.81,true) && !retain(.9,.70,.5,false));
  assert(retain(2.,.7,.7,true) && !retain(2.,.7,.7,false));
  Arc a;
  assert(!arc({-.008,.0096},0,a));
  assert(!arc({-1.,.8},0,a));
  assert(!arc({1.,.5},0,a));
  assert(!arc({.24,0},0,a));
  assert(arc({0,1},M_PI/2,a));
  for (double yaw : {0.,.5,-.8,2.9}) for(double k: {-.49,0.,.49}){
    Goal p=sample({k,1.6},yaw,1.);
    assert(arc(p,yaw,a));assert(std::abs(a.k-k)<1e-8 && std::abs(a.length-1.6)<1e-8);
  }
  Goal p;
  auto allow=[](Goal){return true;};
  assert(!rollingStep({},0,2,allow,p));
  assert(!rollingStep({{-1.,.5},{0.,1.}},0,2,allow,p));
  assert(!rollingStep({{1.,1.}},0,.4,allow,p));
  assert(rollingStep({{3.,1.}},0,2,allow,p) && std::hypot(p.x,p.y)<=2.);
  assert(rollingStep({{.5,0}},0,2,allow,p) && std::abs(p.x-.45)<1e-8);
  assert(!rollingStep({{1.,1.}},0,2,[](Goal){return false;},p));
  for (double side : {-1.,1.}) {
    assert(rollingStep({{1.,side}},0,2,allow,p));
    assert(p.x>0 && p.y*side>0 && arc(p,0,a));
    assert(std::hypot(1.-p.x,side-p.y)<std::sqrt(2.)-.08);
  }
  assert(rollingStep({{1.8,0}},0,2,[](Goal g){return g.x<.8;},p));
  assert(std::abs(p.x-.6)<1e-8 && p.y==0.);
  for (double limit : {.5,.7,.8,.9}) for (double yaw : {-.5,.0,1.3}) {
    for (double sign : {-1.,1.}) {
      auto q=sample({sign*limit,1.2},yaw,1.);
      q.x-=.12*std::cos(yaw);
      q.y-=.12*std::sin(yaw);
      assert(arc(q,yaw,a,limit,.12));
      assert(std::abs(a.k-sign*limit)<1e-8);
      assert(!arc(q,yaw,a,limit-.01,.12));
    }
  }
  Rejections r;
  r.issue(123,{1.,0.});
  r.feasible(122,{1.,0.},4.); r.feasible(123,{2.,0.},4.);
  assert(!r.supported(4.1));
  r.feasible(123,{1.,0.},4.);
  assert(r.supported(4.1) && !r.supported(4.25));
  r.issue(124,{1.,0.}); assert(!r.supported(4.1));
  r.issue(123,{1.,0.});
  assert(!r.reject(122,{1.,0.},5.));
  assert(!r.reject(123,{0.,1.},5.));
  assert(r.reject(123,{1.,0.},5.));
  assert(!r.reject(123,{1.,0.},5.));
  assert(r.blocked({1.1,0.},{0.,0.},8.99));
  assert(r.blocked({1.8,0.},{0.,0.},8.99));
  assert(!r.blocked({1.8,.5},{0.,0.},8.99));
  assert(!r.blocked({1.,0.},{0.,0.},9.));
  std::cout<<"PASS geometry, arc endpoint, rejection identity and timeout\n";
}

#include "local_planner/cloud_path_mpc.hpp"
#include <iostream>
#include <stdexcept>
using namespace local_planner;
void require(bool b,const char* message) {if(!b)throw std::runtime_error(message);}
int main() {
  CloudPoseMpc solver(.04,.30);
  CloudPoseMpc route_solver(.04,.30,{},40);
  const Point route_goal(-.04388015,.20753835);
  const Points obstacle{{.15356012,.28288282}};
  require(!route_solver.solve(route_goal,.737145,obstacle,{-.04094367,.15844834},
                              .194916,std::chrono::steady_clock::now(),true).success,
          "previous translation above 0.15 m/s is rejected");
  auto braking=route_solver.solve(route_goal,.737145,obstacle,{0.,.15},
                                  .194916,std::chrono::steady_clock::now(),true);
  require(braking.success && braking.blocked && braking.velocity.isZero() && braking.yaw_rate==0.
          && braking.error=="braking command exceeds obstacle clearance","infeasible first step stops all axes");
  auto from_zero=route_solver.solve(route_goal,.737145,obstacle,Point::Zero(),0.,
                                    std::chrono::steady_clock::now(),true);
  require(from_zero.success && !from_zero.blocked,"same route can replan from a stopped command");
  CloudPoseMpc four_seconds(.04,.31,{},40);
  auto extended=four_seconds.solve({1.,0.},.3,{{.18,.4}},Point::Zero(),0.);
  require(extended.success && !extended.blocked && extended.poses.size()==41 && extended.solve_ms<=40.,
          "four-second cloud trajectory meets deadline");
  auto late_obstacle=four_seconds.solve({1.,0.},0.,{{.58,0.}},Point::Zero(),0.);
  require(late_obstacle.success && !late_obstacle.blocked && late_obstacle.poses.size()==41,
          "obstacle beyond the former two-second horizon");
  for(const auto& pose:late_obstacle.poses)
    require(pose.x()<=.27, "predicted positions respect the obstacle in the extended horizon");
  CloudPoseMpc unweighted(.04,.30,ObstacleCost{.30,0.});
  auto safe_goal_in_soft_band=solver.solve({.05,0.},0.,{{.45,0.}},Point::Zero(),0.);
  require(safe_goal_in_soft_band.success && !safe_goal_in_soft_band.blocked &&
          safe_goal_in_soft_band.velocity.x()>0.,
          "soft clearance cannot reverse the final approach to a reachable direct goal");
  for(double side : {-1.,1.}) {
    Points wall{{.06,side*.40}};
    auto weighted=solver.solve({.30,0.},0.,wall,Point::Zero(),0.);
    auto direct=unweighted.solve({.30,0.},0.,wall,Point::Zero(),0.);
    require(weighted.success && direct.success && !weighted.blocked && !direct.blocked,
            "weighted and unweighted local predictions are feasible");
    require(-side*(weighted.poses.back().y()-direct.poses.back().y())>.001,
            "obstacle cost steers away from either side");
  }
  auto plain=PoseMpc().solve({2.,0.},.5,Point::Zero(),0.);
  auto clear=solver.solve({2.,0.},.5,{},Point::Zero(),0.);
  require(plain.success && clear.success && !clear.blocked,"empty cloud direct pose solve");
  require((plain.velocity-clear.velocity).norm()<1e-10 && plain.yaw_rate==clear.yaw_rate,
          "direct goal output equals ordinary pose MPC");
  Points cylinder;
  for(int i=0;i<60;++i)cylinder.emplace_back(1.2+.2*std::cos(i*M_PI/30),.2*std::sin(i*M_PI/30));
  auto distant=solver.solve({2.,0.},.5,cylinder,Point::Zero(),0.);
  require(distant.success && !distant.blocked,"distant obstacle outside rollout is clear");
  // A point outside the horizon and soft band cannot trigger a route search.
  auto ahead=solver.solve({2.,0.},0.,{{1.,0.}},Point::Zero(),0.);
  require(ahead.success && !ahead.blocked && std::abs(ahead.poses.back().y())<1e-8,
          "direct horizon has no grid waypoint");
  auto terminal=solver.solve({.303,0.},0.,{{.303,0.}},Point::Zero(),0.);
  require(terminal.success && terminal.blocked && terminal.error=="closest reachable point",
          "occupied goal at geometric closest approach finishes");
  auto side_clear=solver.solve({2.,0.},0.,{{0.,.301}},Point::Zero(),0.);
  require(side_clear.success && !side_clear.blocked,"straight rollout clears obstacle 0.301 m to the side");
  for(const Points& cloud:std::vector<Points>{{{0.,.3}},{{.29,0.}}}) {
    auto stop=solver.solve({2.,0.},.5,cloud,Point::Zero(),0.);
    require(stop.success && stop.blocked && stop.error!="closest reachable point" && stop.poses.size()==1 && stop.velocity.norm()==0.
            && stop.yaw_rate==0.,"close footprint or unsafe rollout stops all axes");
  }
  Points beyond24(24,Point(-.7,0.));beyond24.emplace_back(.29,0.);
  require(solver.solve({2.,0.},0.,beyond24,Point::Zero(),0.).blocked,
          "all cloud points participate in stop checks");
  for(const Point& goal:Points{{0.,2.},{-2.,0.}}) {
    auto omni=solver.solve(goal,-.5,{{3.5,0.}},Point::Zero(),0.);
    require(omni.success && !omni.blocked && omni.velocity.dot(goal)>0. && omni.yaw_rate<0.,
            "sideways and reverse direct goals retain simultaneous yaw");
  }
  auto near=solver.solve({.05,0.},.08,{{-1.,0.}},Point::Zero(),0.);
  require(near.success && !near.blocked && near.controls.back().head<2>().norm()<.031,
          "goal distance slows translation");
  require(!solver.solve({2.,0.},0.,{{NAN,0.}},Point::Zero(),0.).success,"invalid point rejected");
  require(!solver.solve({2.,0.},0.,{{4.1,0.}},Point::Zero(),0.).success,"out of range rejected");
  require(!solver.solve({2.,0.},0.,Points(500001,Point(1.,0.)),Point::Zero(),0.).success,"oversized cloud rejected");
  require(!CloudPoseMpc(1e-12).solve({2.,0.},0.,{},Point::Zero(),0.).success,"combined deadline enforced");
  Points arc{{.01,.300025}};CloudObstacleIndex index(arc);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(1);
  require(index.clear({Point::Zero(),Point(.01,0.)},deadline)==1,"Euler chord fixture clear");
  require(index.clear_controls({Eigen::Vector3d(.1,0.,.1)},deadline)==0,"held Twist arc collision rejected");
  auto dense=solver.solve({2.,0.},.5,Points(10000,Point(1.2,0.)),Point::Zero(),0.);
  require(dense.success && !dense.blocked && dense.solve_ms<=40.,"dense cloud within acceptance budget");
  std::cout<<"PASS cloud MPC: direct tracking, clearance, yaw, slowdown; dense_ms="<<dense.solve_ms<<"\n";
}

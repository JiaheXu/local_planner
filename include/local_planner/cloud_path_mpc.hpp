#pragma once
#include "local_planner/pose_mpc.hpp"
#include <limits>
#include <array>
#include <stdexcept>
namespace local_planner {
constexpr double kCloudMpcClearanceM = 0.30;
struct ObstacleCost { double margin=.30, weight=4.; };
struct CloudPoseMpcResult:PoseMpcResult {bool blocked=false;};

// Retain every point. Occupied cells only accelerate exact segment checks; they
// do not replace returns with voxel centres or certify unobserved space.
class CloudObstacleIndex {
 public:
  using Clock=std::chrono::steady_clock;
  enum {width=81};
  const Points& points;
  std::array<std::vector<int>,width*width> bins;
  explicit CloudObstacleIndex(const Points& input):points(input) {
    for(size_t i=0;i<input.size();++i)bins[index(input[i].x())*width+index(input[i].y())].push_back(int(i));
  }
  static int index(double v) {return std::max(0,std::min(width-1,int(std::floor((v+4.)/.1))));}
  static double distance2(const Point& p,const Point& a,const Point& d,double length2) {
    const double t=length2>0.?std::max(0.,std::min(1.,(p-a).dot(d)/length2)):0.;
    return (p-a-t*d).squaredNorm();
  }
  int clear_controls(const std::vector<Eigen::Vector3d>& controls,Clock::time_point deadline,
                     double radius=kCloudMpcClearanceM) const {
    Points path{Point::Zero()};Eigen::Vector3d p=Eigen::Vector3d::Zero();
    for(const auto& u:controls)for(int sub=0;sub<10;++sub) {
      const double turn=.01*u.z();Point delta;
      if(std::abs(u.z())<1e-10)delta=.01*u.head<2>();
      else {
        const double s=std::sin(turn)/u.z(),c=(1.-std::cos(turn))/u.z();
        delta=Point(s*u.x()-c*u.y(),c*u.x()+s*u.y());
      }
      p.head<2>()+=Eigen::Rotation2Dd(p.z())*delta;p.z()+=turn;
      path.push_back(p.head<2>());
    }
    // At |v|<=.2, |w|<=.2, each 10 ms arc deviates from its chord by
    // at most v*w*dt^2/8 = 5e-7 m; round outward for numerical error.
    return clear(path,deadline,radius + 6e-7);
  }
  // -1 means deadline; 0 collision; 1 clear. Check whole segments, not vertices.
  int clear(const Points& path,Clock::time_point deadline,double radius=kCloudMpcClearanceM) const {
    for(size_t k=1;k<path.size();++k) {
      if(Clock::now()>=deadline)return -1;
      const Point& a=path[k-1];const Point d=path[k]-a;const double length2=d.squaredNorm();
      const double clearance=radius;
      int xmin=index(std::min(a.x(),path[k].x())-clearance),xmax=index(std::max(a.x(),path[k].x())+clearance);
      int ymin=index(std::min(a.y(),path[k].y())-clearance),ymax=index(std::max(a.y(),path[k].y())+clearance);
      for(int x=xmin;x<=xmax;++x)for(int y=ymin;y<=ymax;++y) {
        const auto& ids=bins[x*width+y];if(ids.empty())continue;
        const double centre2=distance2(Point(-3.95+.1*x,-3.95+.1*y),a,d,length2);
        if(centre2>(clearance+.071)*(clearance+.071))continue;
        if(clearance>.071 && centre2<(clearance-.071)*(clearance-.071))return 0;
        size_t visited=0;
        for(int id:ids) {
          if((++visited%1024)==0 && Clock::now()>=deadline)return -1;
          if(distance2(points[id],a,d,length2)<=clearance*clearance)return 0;
        }
      }
    }
    return Clock::now()>=deadline?-1:1;
  }
};

class CloudPoseMpc {
 public:
  explicit CloudPoseMpc(double deadline=.04, double clearance=kCloudMpcClearanceM,
                        ObstacleCost cost={}, std::int64_t steps=20, GoalTolerance tolerance={})
      : deadline_(deadline), clearance_(clearance), cost_(cost), steps_(PoseMpc::checked_steps(steps)),
        tolerance_(tolerance) {
    if(!(clearance_>0. && clearance_<=4.))
      throw std::invalid_argument("chassis_clearance_m must be positive and within the 4 m cloud range");
    if(!std::isfinite(cost_.margin) || cost_.margin<=0. || cost_.margin>4. ||
       !std::isfinite(cost_.weight) || cost_.weight<0. || cost_.weight>100.)
      throw std::invalid_argument("invalid route obstacle cost margin or weight");
  }
  CloudPoseMpcResult solve(const Point& goal,double yaw,const Points& obstacles,const Point& previous,double previous_yaw,
                           std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now(),
                           bool follow_waypoint_route=false) {
    using Clock=std::chrono::steady_clock;
    const auto deadline=start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(deadline_));
    auto ms=[&]() {return 1000.*std::chrono::duration<double>(Clock::now()-start).count();};
    auto fail=[&](const std::string& error) {CloudPoseMpcResult r;r.error=error;r.solve_ms=ms();return r;};
    auto stop=[&](const std::string& reason) {if(Clock::now()>=deadline)return fail("cloud pose MPC deadline exceeded");CloudPoseMpcResult r;r.success=true;r.blocked=true;r.error=reason;r.poses.push_back(Eigen::Vector3d::Zero());r.solve_ms=ms();return r;};
    if(!std::isfinite(deadline_) || deadline_<=0. || !goal.allFinite() || goal.norm()>10.
       || !previous.allFinite() || previous.lpNorm<1>()>kNormalSpeed+1e-6 || !std::isfinite(yaw)
       || !std::isfinite(previous_yaw) || std::abs(previous_yaw)>kNormalYawRate+1e-6 || obstacles.size()>500000)
      return fail("invalid cloud pose MPC input");
    bool close=false;
    for(size_t i=0;i<obstacles.size();++i) {
      const auto& p=obstacles[i];
      if(!p.allFinite() || p.squaredNorm()>16.000001)return fail("invalid cloud obstacle point");
      close=close || p.squaredNorm()<=clearance_*clearance_;
      if(i%1024==0 && Clock::now()>=deadline)return fail("cloud pose MPC deadline exceeded");
    }
    if(Clock::now()>=deadline)return fail("cloud pose MPC deadline exceeded");
    if(close)return stop("obstacle inside clearance");
    CloudObstacleIndex index(obstacles);
    Points reference;
    std::vector<PositionBound> corridor;
    const double reach=kNormalSpeed*PlanarMpc::dt*steps_;
    const Point* closest=nullptr;
    Points nearby;
    const double band=clearance_+cost_.margin;
    for(const auto& point:obstacles) {
      const double distance=point.norm();
      // A goal inside this obstacle disk has a geometric lower bound on
      // remaining distance. Only finish when the chassis attains that bound.
      const double lower_bound=clearance_-(goal-point).norm();
      if(lower_bound>0. && goal.norm()<=lower_bound+.005)
        return stop("closest reachable point");
      if(distance<=clearance_+reach && (!closest || distance<closest->norm()))
        closest=&point;
      if(cost_.weight>0. && distance<band+reach) nearby.push_back(point);
    }
    if(closest) {
      const PositionBound face{closest->normalized(),std::max(0.,closest->norm()-clearance_-.000001)};
      // Minimum approach speed across the whole first-step acceleration box.
      // If even this exceeds the held-command bound, the QP has no feasible first command.
      const double step=PlanarMpc::acceleration*PlanarMpc::dt;
      const double min_approach=face.normal.dot(previous)-step*face.normal.lpNorm<1>();
      if(PoseMpc::held_command_seconds*min_approach>face.limit+1e-6)
        return stop("braking command exceeds obstacle clearance");
      corridor.push_back(face);
    }
    // Linearize the squared clearance shortfall about a direct, reachable
    // nominal position at each knot. Shifting the XY tracking target adds
    // the corresponding linear term to the existing quadratic objective.
    if(!nearby.empty()) {
      for(int i=0;i<steps_;++i) {
        if(Clock::now()>=deadline)return fail("cloud pose MPC deadline exceeded");
        const double fraction=std::min(1.,speed_limit(goal.norm())*PlanarMpc::dt*(i+1)/std::max(1e-12,goal.lpNorm<1>()));
        const Point nominal=fraction*goal;
        const Point* nearest=nullptr;
        double best=band*band;
        for(const auto& point:nearby) {
          const double d2=(nominal-point).squaredNorm();
          if(d2<best) {best=d2; nearest=&point;}
        }
        Point target=goal;
        if(nearest && best>1e-12) {
          const double d=std::sqrt(best);
          // PoseMpc uses an XY tracking weight of 5. Bound the linear
          // approximation to one horizon of feasible translation.
          if (follow_waypoint_route) {
            // Shorten the forward reference inside the soft band. Moving it
            // sideways could take the chassis off the recorded trajectory.
            const double fraction=std::min(1., (band-d)/cost_.margin);
            target/=1.+cost_.weight*fraction*fraction;
          } else {
            // Keep the final goal attractive inside the soft clearance band.
            // Hard corridor and swept-footprint checks still bound every move.
            const double shift=std::min({reach, .5*goal.norm(), cost_.weight*(band-d)/5.});
            target+=shift*(nominal-*nearest)/d;
          }
        }
        if(target.norm()>10.) target=10.*target.normalized();
        reference.push_back(target);
      }
    }
    const double remaining=std::chrono::duration<double>(deadline-Clock::now()).count();
    if(remaining<=0.)return fail("cloud pose MPC deadline exceeded");
    auto solved=PoseMpc(remaining,steps_,tolerance_).solve(goal,yaw,previous,previous_yaw,reference,corridor);
    if(!solved.success)return fail(solved.error);
    Points rollout;rollout.reserve(solved.poses.size());for(const auto& p:solved.poses)rollout.push_back(p.head<2>());
    const int clear=index.clear(rollout,deadline,clearance_);
    if(clear<0)return fail("cloud pose MPC deadline exceeded");
    if(!clear)return stop("MPC rollout crosses clearance");
    const int swept=index.clear_controls(solved.controls,deadline,clearance_);
    if(swept<0)return fail("cloud pose MPC deadline exceeded");
    if(!swept)return stop("held body Twist crosses clearance");
    CloudPoseMpcResult result;static_cast<PoseMpcResult&>(result)=std::move(solved);
    result.solve_ms=ms();
    if(result.solve_ms>1000.*deadline_)return fail("cloud pose MPC deadline exceeded");
    return result;
  }
 private:
  double deadline_, clearance_;
  ObstacleCost cost_;
  const int steps_;
  const GoalTolerance tolerance_;
};
}

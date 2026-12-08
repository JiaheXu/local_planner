#pragma once
#include "local_planner/planar_mpc.hpp"
#include <limits>
#include <queue>

namespace local_planner {

// Distance-based cost per metre. The hard footprint is checked independently.
struct RouteCost {
  double margin = .30;
  double weight = 4.;
  double density(double distance, double radius) const {
    const double fraction = std::max(0., 1. - std::max(0., distance-radius)/margin);
    return 1. + weight*fraction*fraction;
  }
};

class CloudRoute {
  using Clock = std::chrono::steady_clock;
  struct Site { double x, vertical2, start; };

  // For one grid row, each return contributes (x-site.x)^2 + vertical2.
  // Their lower envelope gives exact nearest-return distance at each grid
  // centre. Returns beyond the band cannot affect occupancy or soft cost.
  static bool field(const Points& cloud, const Point& origin, int width, double step,
                    double radius, const RouteCost& cost, Clock::time_point deadline,
                    std::vector<double>& density) {
    const double hard = radius + step/std::sqrt(2.) + .002;
    const double band = std::max(hard, radius + cost.margin);
    Points sorted = cloud;
    std::sort(sorted.begin(), sorted.end(), [](const Point& a, const Point& b) {
      return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    std::vector<std::vector<Site>> rows(width);
    for(size_t i=0; i<sorted.size(); ++i) {
      if(i%128 == 0 && Clock::now() >= deadline) return false;
      const auto& p = sorted[i];
      if(i && p == sorted[i-1]) continue;
      const int first = std::max(0, int(std::ceil((p.y()-band-origin.y())/step)));
      const int last = std::min(width-1, int(std::floor((p.y()+band-origin.y())/step)));
      for(int y=first; y<=last; ++y) {
        auto& row = rows[y];
        const double dy = origin.y()+y*step-p.y();
        Site site{p.x(), dy*dy, -std::numeric_limits<double>::infinity()};
        if(!row.empty() && site.x == row.back().x) {
          if(site.vertical2 >= row.back().vertical2) continue;
          row.pop_back();
        }
        while(!row.empty()) {
          const auto& prev = row.back();
          site.start = .5*(site.x+prev.x+(site.vertical2-prev.vertical2)/(site.x-prev.x));
          if(site.start > prev.start) break;
          row.pop_back();
        }
        if(row.empty()) site.start = -std::numeric_limits<double>::infinity();
        row.push_back(site);
      }
    }
    for(int y=0; y<width; ++y) {
      if(Clock::now() >= deadline) return false;
      const auto& row = rows[y];
      if(row.empty()) continue;
      size_t j = 0;
      for(int x=0; x<width; ++x) {
        const double px = origin.x()+x*step;
        while(j+1<row.size() && row[j+1].start <= px) ++j;
        const double dx = px-row[j].x;
        const double distance = std::sqrt(dx*dx+row[j].vertical2);
        density[y*width+x] = distance <= hard ? 0. : cost.density(distance,radius);
      }
    }
    return true;
  }

 public:
  template<class ClearSegment>
  static bool waypoint(const Points& cloud, const Point& goal, double radius, double step,
                       const RouteCost& cost, Clock::time_point deadline, ClearSegment clear,
                       Point& target, bool& at_closest) {
    constexpr double search_radius=3.59;
    const int half=static_cast<int>(std::ceil(search_radius/step));
    const int width=2*half+1, count=width*width;
    const Point offset(std::remainder(goal.x(),step),std::remainder(goal.y(),step));
    const Point origin=offset-Point::Constant(half*step);
    auto position=[&](int id) -> Point {
      return origin+step*Point(id%width,id/width);
    };
    std::vector<double> density(count,1.);
    if(!field(cloud,origin,width,step,radius,cost,deadline,density)) return false;
    auto local_density=[&](const Point& p) {
      const int x=std::max(0,std::min(width-1,int(std::lround((p.x()-origin.x())/step))));
      const int y=std::max(0,std::min(width-1,int(std::lround((p.y()-origin.y())/step))));
      const double value=density[y*width+x];
      return value>0. ? value : 1.+cost.weight;
    };
    auto segment_cost=[&](const Point& a,const Point& b) {
      const double length=(b-a).norm();
      const int samples=std::max(1,int(std::ceil(length/(.5*step))));
      double sum=0.;
      for(int i=0;i<samples;++i) sum+=local_density(a+((i+.5)/samples)*(b-a));
      return length*sum/samples;
    };
    constexpr int root=-1;
    struct Entry {
      double estimate, travelled;
      int id;
      bool operator<(const Entry& b) const {
        if(estimate!=b.estimate) return estimate>b.estimate;
        if(travelled!=b.travelled) return travelled<b.travelled;
        return id>b.id;
      }
    };
    std::priority_queue<Entry> open;
    std::vector<int> parent(count,root), reached;
    std::vector<double> distance(count,std::numeric_limits<double>::infinity());
    auto relax=[&](int from,int id,double total) {
      if(total+1e-12>=distance[id]) return;
      parent[id]=from;
      distance[id]=total;
      open.push({total+(goal-position(id)).norm(),total,id});
    };
    for(int dy=-2;dy<=2;++dy) for(int dx=-2;dx<=2;++dx) {
      const int id=(half+dy)*width+half+dx;
      if(density[id]>0. && clear(Point::Zero(),position(id),radius))
        relax(root,id,segment_cost(Point::Zero(),position(id)));
    }
    Point endpoint=Point::Zero();
    int best=root;
    double best_error=goal.norm(), best_cost=0.;
    auto consider=[&](int id,const Point& p,double total) {
      const double error=(goal-p).norm();
      if(error<best_error-1e-7 || (std::abs(error-best_error)<=1e-7 && total<best_cost)) {
        best_error=error; best_cost=total; best=id; endpoint=p;
      }
    };
    size_t popped=0;
    while(!open.empty()) {
      if(++popped%128==0 && Clock::now()>=deadline) return false;
      const Entry item=open.top(); open.pop();
      const int id=item.id;
      if(item.travelled!=distance[id]) continue;
      const Point cell=position(id);
      reached.push_back(id);
      consider(id,cell,item.travelled);
      if((goal-cell).squaredNorm()<1e-14) break;
      for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
        if(dx==0 && dy==0) continue;
        const int x=id%width+dx, y=id/width+dy;
        if(x<0 || x>=width || y<0 || y>=width) continue;
        const int next=y*width+x;
        if(density[next]==0. || position(next).squaredNorm()>search_radius*search_radius) continue;
        const double length=(dx && dy) ? step*std::sqrt(2.) : step;
        relax(id,next,item.travelled + length*.5*(density[id]+density[next]));
      }
    }
    // Preserve closest-reachable goal semantics. Use accumulated cost to
    // choose between equivalent endpoints, including the continuous start.
    auto refine=[&](int id,const Point& a,double travelled) {
      const Point delta=goal-a;
      const double length=delta.norm();
      if(length<1e-9 || length-2*step>best_error+.0005) return;
      double lo=0.,hi=std::min(1.,2*step/length);
      for(int j=0;j<10;++j) {
        const double mid=.5*(lo+hi);
        if(clear(a,a+mid*delta,radius+.002)) lo=mid; else hi=mid;
      }
      const Point p=a+lo*delta;
      consider(id,p,travelled+segment_cost(a,p));
    };
    if(best_error>1e-6) {
      refine(root,Point::Zero(),0.);
      for(int id:reached) {
        const Point cell=position(id);
        if((goal-cell).squaredNorm() <= (best_error+2*step+.0005)*(best_error+2*step+.0005)) {
          if(Clock::now()>=deadline) return false;
          refine(id,cell,distance[id]);
        }
      }
    }
    // The conservative cell inflation can erase a narrow but continuously
    // clear aisle. Keep its exactly checked straight segment as a candidate.
    const Point direct=goal*std::min(1.,search_radius/std::max(1e-12,goal.norm()));
    if((goal-direct).norm()<=best_error+1e-7 && clear(Point::Zero(),direct,radius+.000001)) {
      const double direct_cost=segment_cost(Point::Zero(),direct);
      if((goal-direct).norm()<best_error-1e-7 || direct_cost<=best_cost) {
        target=direct;
        at_closest=false;
        return Clock::now()<deadline;
      }
    }
    at_closest=best_error>.002 && goal.norm()-best_error<.002;
    if(at_closest) {target.setZero(); return Clock::now()<deadline;}
    // Shortcuts must improve the route cost as well as pass exact clearance.
    // Limit the tracking lookahead to the 2 s MPC horizon plus one grid edge.
    std::vector<int> route;
    for(int id=best;id!=root;id=parent[id]) route.push_back(id);
    target.setZero();
    auto shortcut=[&](const Point& p,double prefix_cost) {
      return clear(Point::Zero(),p,radius+.000001)
             && segment_cost(Point::Zero(),p)<=prefix_cost+1e-7;
    };
    if(endpoint.norm()<=.21+step && shortcut(endpoint,best_cost)) target=endpoint;
    else {
      for(auto it=route.rbegin();it!=route.rend();++it) {
        const Point cell=position(*it);
        if(cell.norm()>.21+step && target.norm()>.001) break;
        if(shortcut(cell,distance[*it])) target=cell;
      }
    }
    return Clock::now()<deadline;
  }
};
} // namespace local_planner

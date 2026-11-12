// GPL-3.0-only. Local boundary constraints for Urinay's candidate search.
#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>
#include "structures/Trace.hpp"

struct BoundaryLimits {
  double max_gap, max_turn, max_heading_error;
  double min_width, max_width, max_width_ratio, prior_weight;
  double overlap_group_distance = 0.; // 0 preserves legacy distance-only behavior.
};
struct BoundaryCheck {
  std::string reason;
  std::vector<Node> left, right;
  double penalty = 0.;
};
class BoundaryConstraints {
  BoundaryLimits limits;
  // Current detection ID -> signed confidence (positive left, negative right).
  std::map<uint32_t, double> priors;
  // All cones connected by overlapping circles must stay on the same side.
  std::map<uint32_t, uint32_t> groups;
  // Only retained (unobserved) cones are locked; current observations can correct history.
  std::map<uint32_t, int> retainedSides;
  static double cross(const Point &a, const Point &b, const Point &c) {
    return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
  }
  static bool onSegment(const Point &a, const Point &b, const Point &p) {
    constexpr double eps=1e-8;
    return std::abs(cross(a,b,p))<=eps &&
      p.x>=std::min(a.x,b.x)-eps && p.x<=std::max(a.x,b.x)+eps &&
      p.y>=std::min(a.y,b.y)-eps && p.y<=std::max(a.y,b.y)+eps;
  }
  static bool intersects(const Point &a,const Point &b,const Point &c,const Point &d) {
    const double x=cross(a,b,c),y=cross(a,b,d),z=cross(c,d,a),w=cross(c,d,b);
    return (((x>1e-8 && y< -1e-8) || (x< -1e-8 && y>1e-8)) &&
            ((z>1e-8 && w< -1e-8) || (z< -1e-8 && w>1e-8))) ||
      onSegment(a,b,c) || onSegment(a,b,d) || onSegment(c,d,a) || onSegment(c,d,b);
  }
  std::string append(std::vector<Node> &side,const Node &node,const Vector &heading) const {
    if (!side.empty() && side.back().id==node.id) return "";
    if (!side.empty()) {
      const auto a=side.back().point(), b=node.point();
      const Vector link(a,b);
      if (Point::dist(a,b)>limits.max_gap+1e-9) return "boundary_gap";
      if (limits.overlap_group_distance>0. && Point::dist(a,b)>limits.overlap_group_distance+1e-9) {
        const auto oldGroup=groups.find(side.back().id), newGroup=groups.find(node.id);
        if (oldGroup==groups.end() || newGroup==groups.end() || oldGroup->second!=newGroup->second)
          return "boundary_group_gap";
      }
      if (Point::dist(a,b)<1e-8) return "coincident_cones";
      if (std::abs(heading.angleWith(link))>limits.max_heading_error) return "boundary_heading";
      if (side.size()>=2 && std::abs(Vector(side[side.size()-2].point(),a).angleWith(link))>limits.max_turn)
        return "boundary_turn";
      for (size_t i=1;i+1<side.size();++i)
        if (intersects(side[i-1].point(),side[i].point(),a,b)) return "boundary_self_intersection";
    }
    side.push_back(node);
    return "";
  }
 public:
  std::map<std::string,size_t> rejected;
  size_t evaluated=0, prior_penalized=0;
  BoundaryConstraints(BoundaryLimits cfg,std::map<uint32_t,double> history,
                      std::map<uint32_t,uint32_t> components={}, std::map<uint32_t,int> retained={})
      : limits(cfg),priors(std::move(history)),groups(std::move(components)),retainedSides(std::move(retained)) {}
  BoundaryCheck check(const Trace *trace,const Edge *next=nullptr) const {
    std::vector<const Edge*> edges;
    if (trace) for (Trace t=*trace;!t.empty();t=t.before()) edges.push_back(&t.edge());
    std::reverse(edges.begin(),edges.end());
    if (next) edges.push_back(next);
    BoundaryCheck out;
    std::map<uint32_t,int> sides;
    std::map<uint32_t,int> groupSides;
    Point previous;
    double previousWidth=0.;
    for (size_t i=0;i<edges.size();++i) {
      const Edge &edge=*edges[i];
      const Point mid=edge.midPoint();
      const Vector direction=i ? Vector(previous,mid) : Vector(1,0);
      if (i && Point::dist(previous,mid)<1e-8) {out.reason="coincident_midpoints";return out;}
      const double width=edge.trackWidth(direction);
      if (width<limits.min_width || width>limits.max_width) {out.reason="track_width";return out;}
      if (i && std::max(width,previousWidth)/std::min(width,previousWidth)>limits.max_width_ratio) {
        out.reason="width_change";return out;
      }
      const bool firstIsLeft=Vector::pointBehind(edge.n0.point(),mid,direction.rotClock());
      const Node &left=firstIsLeft ? edge.n0 : edge.n1;
      const Node &right=firstIsLeft ? edge.n1 : edge.n0;
      for (const auto &entry:std::vector<std::pair<const Node*,int>>{{&left,1},{&right,-1}}) {
        auto retained=retainedSides.find(entry.first->id);
        if (retained!=retainedSides.end() && retained->second!=entry.second) {
          out.reason="retained_side_conflict";return out;
        }
        auto old=sides.find(entry.first->id);
        if (old!=sides.end() && old->second!=entry.second) {out.reason="side_conflict";return out;}
        sides[entry.first->id]=entry.second;
        auto group=groups.find(entry.first->id);
        if (group!=groups.end()) {
          auto assigned=groupSides.find(group->second);
          if (assigned!=groupSides.end() && assigned->second!=entry.second) {
            out.reason="overlap_group_side_conflict";return out;
          }
          groupSides[group->second]=entry.second;
        }
        if (next && i+1==edges.size()) {
          auto p=priors.find(entry.first->id);
          if (p!=priors.end() && p->second*entry.second<0)
            out.penalty+=limits.prior_weight*std::abs(p->second)/2.;
        }
      }
      out.reason=append(out.left,left,direction);
      if (!out.reason.empty()) return out;
      out.reason=append(out.right,right,direction);
      if (!out.reason.empty()) return out;
      previous=mid;previousWidth=width;
    }
    for (size_t i=1;i<out.left.size();++i)
      for (size_t j=1;j<out.right.size();++j)
        if (intersects(out.left[i-1].point(),out.left[i].point(),out.right[j-1].point(),out.right[j].point())) {
          out.reason="boundary_crossing";return out;
        }
    return out;
  }
  double cost(const Trace *trace,const Edge &next) {
    ++evaluated;
    auto result=check(trace,&next);
    if (!result.reason.empty()) {++rejected[result.reason];return -1.;}
    if (result.penalty>0.) ++prior_penalized;
    return result.penalty;
  }
};

/**
 * @file WayComputer.cpp
 * @author Oriol Gorriz (origovi2000@gmail.com)
 * @brief Contains the WayComputer class member functions implementation
 * @version 1.0
 * @date 2025-04-12
 *
 * @copyright Copyright (c) 2025 TUfast e.V.
 */

#include "modules/WayComputer.hpp"

/* ----------------------------- Private Methods ---------------------------- */

void WayComputer::filterTriangulation(TriangleSet &triangulation) const {
  auto it = triangulation.begin();
  while (it != triangulation.end()) {
    bool removeTriangle = false;
    // Look for edges longer than accepted
    for (const Edge &e : it->edges) {
      if (e.len > this->params_.max_triangle_edge_len) {
        removeTriangle = true;
        break;
      }
    }

    // Look for angles smaller than accepted
    if (!removeTriangle) {
      for (const double &angle : it->angles()) {
        if (angle < this->params_.min_triangle_angle) {
          removeTriangle = true;
          break;
        }
      }
    }

    if (removeTriangle)
      it = triangulation.erase(it);
    else
      it++;
  }
}

std::pair<double, double> WayComputer::getHeuristic(const Point &actPos, const Edge &nextEdge, const Vector &actDir, const Trace *actTrace, const Params::WayComputer::Search &params) const {
  const Point &nextPos = nextEdge.midPoint();
  Vector nextDir(actPos, nextPos);

  // 1. Angle Heuristic:
  // This heuristic is given by the sqrt func, the range of std::abs(angle)/(PI/2)
  // is [0,1], because points should not have an std::abs(angle) > PI/2 (or max_angle_diff).
  // In practise, we can think that the input of sqrt does not exceed 0.5.
  // Thus the range of angleHeur is in [0,0.7]
  double angle_rad = nextDir.angleWith(actDir);
  double angleHeur = (1 - params.heur_dist_weight) * sqrt(std::abs(angle_rad) / M_PI_2);    // Range in [0,1], 0->best, 1->worst

  // 2. Distance Heuristic
  double distHeur = params.heur_dist_weight * Point::dist(actPos, nextPos);  // Dist in [min_dist_between_midpoints, search_radius]

  // 3. Track width heuristic
  double trackWidthDiff = actTrace ? std::abs(nextEdge.trackWidth(nextDir) - actTrace->avgTrackWidth()) / actTrace->avgTrackWidth() : 0.0;
  double trackWidthDiffHeur = params.heur_track_width_diff_weight * trackWidthDiff;

  // FINAL HEURISTIC VALUE:
  // This value is a linear interpolation between distance and angle heuristics
  // plus a weighted track width difference heuristic.
  double heur = distHeur + angleHeur + trackWidthDiffHeur;

  // FOR DEBUG
  // std::cout << " a: " << angle_rad << " ah: " << angleHeur;
  // std::cout << " dh: " << distHeur;
  // std::cout << " twd: " << trackWidthDiff << " twdh: " << trackWidthDiffHeur;
  // std::cout << " h: " << heur << std::endl;
  return {heur, angle_rad};
}

void WayComputer::findNextEdges(std::vector<HeurInd> &nextEdges, const Trace *actTrace, const KDTree &midpointsKDT, const std::vector<Edge> &edges, const Params::WayComputer::Search &params) const {
  nextEdges.clear();

  const Edge *actEdge = nullptr;  // Last valid Edge (starting point)
  Point actPos(0, 0);
  Point lastPos(0, 0);

  // Set actual and last position
  if (actTrace and not actTrace->empty()) {
    actEdge = &actTrace->edge();
    actPos = actEdge->midPoint();
    if (actTrace->size() >= 2) {
      lastPos = actTrace->before().edge().midPoint();
    }
  }

  // Set actual dir vector
  Vector actDir;
  if (actTrace and actTrace->size() >= 2)
    actDir = Vector(lastPos, actPos);
  else
    actDir = Vector(1, 0);

  // Find all possible edges in a specified radius
  std::unordered_set<size_t> nextPossibleEdges = midpointsKDT.neighborhood_indices_set(actPos, params.search_radius);

  // Discard edges by specifications
  auto it = nextPossibleEdges.begin();
  while (it != nextPossibleEdges.end()) {
    const Edge &nextPossibleEdge = edges[*it];
    const Vector nextDir(actPos, nextPossibleEdge.midPoint());
    // The currently-iterated Edge will be removed if any of the below conditions is true
    bool removeConditions = actEdge and (
      // 1. Remove itself from being the next one
      nextPossibleEdge == *actEdge or

      // 2. Remove any edge whose distance with the last is too small
      Point::distSq(actPos, nextPossibleEdge.midPoint()) < params.min_dist_between_midpoints * params.min_dist_between_midpoints or

      // 3. Remove any edge whose midpoint create an angle too closed with last one
      std::abs(actDir.angleWith(Vector(actPos, nextPossibleEdge.midPoint()))) > params.max_angle_diff or

      // 4. Remove any edge whose midpoint and lastPos are in the same side of actEdge (avoid bouncing on a track limit)
      (actTrace->size() >= 2 and Vector::pointBehind(actEdge->midPoint(), lastPos, actEdge->normal()) == Vector::pointBehind(actEdge->midPoint(), nextPossibleEdge.midPoint(), actEdge->normal())) or

      // 5. Remove any edge whose track width is too small
      (nextPossibleEdge.trackWidth(nextDir) < params.min_track_width) or

      // 6. [Only before appending the edge that closes the loop] Remove any edge that is already contained in the path but is not the one that closes the loop
      (!actTrace->isLoopClosed() and !actTrace->closesLoopWith(nextPossibleEdge) and actTrace->containsEdge(nextPossibleEdge)) or

      // 7. [If not allow_intersection, only before closing the loop] Remove any Edge which appended would create an intersection
      (!params.allow_intersection and !actTrace->isLoopClosed() and actTrace->intersectsWith(nextPossibleEdge)));

    if (removeConditions) {
      it = nextPossibleEdges.erase(it);
    }
    else
      it++;
  }

  // Get the heuristics for all possible next edges and filter them (only the
  // ones having a heuristic small enough will prevail)
  std::vector<HeurInd> privilege_runner;
  privilege_runner.reserve(nextPossibleEdges.size());
  for (const size_t &nextPossibleEdgeInd : nextPossibleEdges) {
    // FOR DEBUG
    // std::cout << "FROM: ";
    // if (actEdge) std::cout << *actEdge;
    // else std::cout << "NONE";
    // std::cout << " TO: " << edges[nextPossibleEdgeInd];
    const double extraCost = candidateCost ? candidateCost(actTrace, edges[nextPossibleEdgeInd]) : 0.0;
    if (extraCost < 0.0) continue;
    std::pair<double, double> heuristic = this->getHeuristic(actPos, edges[nextPossibleEdgeInd], actDir, actTrace, params);
    heuristic.first += extraCost;
    if (heuristic.first <= params.max_next_heuristic) privilege_runner.emplace_back(heuristic, nextPossibleEdgeInd);
  }

  // Copy the n best HeurInd(s) into the nextEdges vector, according to
  // cppreference.com, this is O(nlogn)
  const size_t options = traceCost ? std::min(beamWidth, size_t(8)) : size_t(params.max_search_options);
  nextEdges.resize(std::min(privilege_runner.size(), options));
  std::partial_sort_copy(privilege_runner.begin(), privilege_runner.end(), nextEdges.begin(), nextEdges.end());

  // Filter by angle, try to remove midpoints that should be the overnext one.
  // This is to avoid taking two midpoints where one is the next of the other.
  // If we do not do this, we will have a lot of paths that are essentially the
  // same but with a small variation. If when midpoint_0 is our last midpoint,
  // midpoint_1 and midpoint_2 are added at the same time, when we process
  // midpoint_1, we will add midpoint_2 again and therefore we will have:
  // -> midpoint_0 -> midpoint_2
  // -> midpoint_0 -> midpoint_1 -> midpoint_2
  // If this is done again, this grows exponentially.
  auto iter = nextEdges.begin();
  while (!traceCost and nextEdges.size() > 1 and iter != nextEdges.end()) {
    if (iter == nextEdges.begin()) {
      iter++;
      continue;
    }
    double best_angle_rad = nextEdges[0].first.second;
    double angle_rad = iter->first.second;
    if (std::abs(best_angle_rad - angle_rad) < params.overnext_midpoint_angle)
      iter = nextEdges.erase(iter);
    else
      iter++;
  }
  
}

bool WayComputer::treeSearch(TraceBuffer &traceBuffer, const KDTree &midpointsKDT, const std::vector<Edge> &edges, const Params::WayComputer::Search &params) {
  std::vector<HeurInd> nextEdges;
  
  if (traceBuffer.empty()) {
    // Get first set of possible Edges
    this->findNextEdges(nextEdges, nullptr, midpointsKDT, edges, params);
    if (nextEdges.empty()) return false;
    for (const HeurInd &nextEdge : nextEdges) {
      traceBuffer.emplace_back(Trace(edges[nextEdge.second], nextEdge.first.first), &edges[nextEdge.second]);
    }
  }

  // This loop will realize one tree search step, i.e. extend each Trace
  // by one and add the extensions to the 'queue' traceBuffer.
  bool didSth = false;
  auto it_buff = traceBuffer.begin();
  while (it_buff != traceBuffer.end()) {
    TraceWithBuffer &twb = *it_buff;  // Reference to current iterated trace

    this->findNextEdges(nextEdges, &twb.trace, midpointsKDT, edges, params);

    for (const HeurInd &nextEdge : nextEdges) {
      TraceWithBuffer twb_updated = twb;
      twb_updated.trace.addEdge(edges[nextEdge.second], nextEdge.first.first);
      twb_updated.buffer.push_back(&edges[nextEdge.second]);
      traceBuffer.emplace(it_buff, twb_updated);
    }

    if (!nextEdges.empty()) {
      it_buff = traceBuffer.erase(it_buff);
      didSth = true;
    } else it_buff++;
  }
  return didSth;
}

void WayComputer::computeWay(const std::vector<Edge> &edges, const Params::WayComputer::Search &params) {
  // Get rid of all edges from closest to car (included) to last
  this->way_.trimByLocal(this->localTf_.translation());

  if (this->way_.isLoopClosed()) {
    // Loop already closed, this should only happen if the car is just passing
    // by the starting point and the closest midpoint is the one closing the
    // loop, hence no computation is done.");
    this->isLoopClosed_ = true;
    this->wayToPublish_ = this->way_.restructureClosure();
    return;
  }

  // Build a k-d tree of all midpoints so is cheaper to find closest points
  std::vector<Point> midpoints(edges.size());
  std::transform(edges.begin(), edges.end(), midpoints.begin(),
                 [](const Edge &e) -> Point { return e.midPoint(); });
  KDTree midpointsKDT(midpoints);

  if (traceCost) {
    // Keep terminal prefixes as options: an extra midpoint must not silently
    // overrule a more consistent path. Depth and beam width bound the work.
    std::vector<Trace> frontier(1), next;
    Trace best;
    double bestCost=std::numeric_limits<double>::infinity();
    const size_t depthLimit=params.max_way_horizon_size ? params.max_way_horizon_size : 12;
    auto less=[&](const Trace &a,const Trace &b) {
      const double x=traceCost(a), y=traceCost(b);
      return x==y ? a.length()>b.length() : x<y;
    };
    for (size_t depth=0;depth<depthLimit && !frontier.empty();++depth) {
      next.clear();
      for (const Trace &trace:frontier) {
        std::vector<HeurInd> choices;
        findNextEdges(choices,trace.empty() ? nullptr : &trace,midpointsKDT,edges,params);
        for (const auto &choice:choices) {
          Trace extended=trace;
          extended.addEdge(edges[choice.second],choice.first.first);
          if (extended.size()>=2) {
            const double cost=traceCost(extended);
            if (cost<bestCost) {bestCost=cost;best=extended;}
          }
          next.push_back(extended);
        }
      }
      std::stable_sort(next.begin(),next.end(),less);
      if (next.size()>beamWidth) next.resize(beamWidth);
      frontier.swap(next);
    }
    way_=best;wayToPublish_=best;isLoopClosed_=false;
    return;
  }

  // Find the longest and with lower heuristic Trace. Search will be conducted
  // through a tree. All traces will be stored in a trace buffer and only the
  // n best traces will be maintained.
  TraceBuffer traceBuffer(params);
  if (!this->way_.empty()) traceBuffer.emplace_back(this->way_);

  // Main outer loop, every iteration of this loop will involve adding one
  // midpoint to the path.
  while ((!params.max_way_horizon_size or traceBuffer.bestTrace().sizeAheadOfCar() <= params.max_way_horizon_size)) {
    // Perform tree search and break the loop if no next edges are found
    bool canContinue = this->treeSearch(traceBuffer, midpointsKDT, edges, params);
    
    // Stop search because no more Traces can be extended
    if (!canContinue)
      break;

    // Stop search because loop has been closed with enough confidence
    if (traceBuffer.bestTrace().connectionsSinceLoopClosed() >= params.tree_search_max_height + 1)
      break;

    // Prune buffer
    traceBuffer.prune();

    // If the search tree height (best Trace buffer size) is above the max:
    // Mark the first Edge of the buffer as definitive and get rid of all
    // subpaths not containing that Edge as first.
    if (traceBuffer.bestTraceWithBuffer().buffer.size() >= params.tree_search_max_height) {
      traceBuffer.setEdgeAsDefinitive(*(traceBuffer.bestTraceWithBuffer().buffer.front()));
    }
  }
  // Now take best Trace as our next Way
  this->way_ = traceBuffer.bestTrace().trimLoopClosure();
  this->isLoopClosed_ = this->way_.isLoopClosed();
  this->wayToPublish_ = this->isLoopClosed_ ? this->way_.restructureClosure() : this->way_;
}

/* ----------------------------- Public Methods ----------------------------- */

WayComputer::WayComputer(const Params::WayComputer &params) : params_(params) {
  Trace::init(params.trace);
  this->generalFailsafe_.initGeneral(this->params_.search, this->params_.general_failsafe_safetyFactor, this->params_.failsafe_max_way_horizon_size);
}

void WayComputer::setLocalFrame() {
  this->localTf_ = Eigen::Affine3d::Identity();
  this->localTfValid_ = true;
}

void WayComputer::update(TriangleSet &triangulation) {
  // #0: Update last way (this will be used to calculate the raplan flag).
  //     And update stamp.
  this->lastWay_ = this->way_;
  this->relaxationUsed = false;
  
  // #1: Remove all triangles which we know will not be part of the track.
  this->filterTriangulation(triangulation);
  this->triangleCount = triangulation.size();
  
  // #2: Extract all midpoints without repetitions, do that through an EdgeSet
  // so no midpoint is got twice.
  EdgeSet edgeSet;
  for (const Triangle &t : triangulation) {
    for (const Edge &e : t.edges) {
      edgeSet.insert(e);
    }
  }
  // Convert this set to a vector
  std::vector<Edge> edgeVec;
  edgeVec.reserve(edgeSet.size());
  for (const Edge &e : edgeSet) {
    edgeVec.push_back(e);
  }
  
  // #3: Update all local positions (way and edges) with car tf
  this->way_.updateLocal(this->localTf_);
  for (const Edge &e : edgeVec) {
    e.updateLocal(this->localTf_);
  }
  
  // #4: Perform the search through the midpoints in order to obtain a way
  //     using normal parameters.
  this->computeWay(edgeVec, this->params_.search);

  this->normalPathSize = this->way_.size();
  // #5: Check failsafe(s)
  if (this->params_.general_failsafe and this->way_.sizeAheadOfCar() < MIN_FAILSAFE_WAY_SIZE and !this->isLoopClosed_) {
    this->relaxationUsed = true;
    const Trace normal = this->way_;
    this->computeWay(edgeVec, this->generalFailsafe_);
    if (traceCost && normal.size()>=2 && (way_.size()<2 || traceCost(normal)<=traceCost(way_))) {
      way_=normal;wayToPublish_=normal;
    }
  }


  // #6: Visualize
}

const bool &WayComputer::isLoopClosed() const {
  return this->isLoopClosed_;
}

void WayComputer::writeWayToFile(const std::string &file_path) const {
  std::ofstream oStreamToWrite(file_path);
  oStreamToWrite << this->wayToPublish_;
  oStreamToWrite.close();
}

const bool &WayComputer::isLocalTfValid() const {
  return this->localTfValid_;
}

const Eigen::Affine3d &WayComputer::getLocalTf() const {
  return this->localTf_;
}

std::vector<Point> WayComputer::getPath() const {
  return this->wayToPublish_.getPath();
}

Tracklimits WayComputer::getTracklimits() const {
  return this->wayToPublish_.getTracklimits();
}

#pragma once

#include "slam/core/types.hpp"

namespace slam::core {

// Static 3D world of planes, boxes and poles (spec/data_formats.md, "3D world"). It answers
// one question: how far does a ray travel before it hits a surface? `config` must outlive it.
class World {
 public:
  explicit World(const WorldConfig& config) : config_(config) {}

  // Distance to the nearest surface along the unit direction d, infinity for none.
  double cast(const Vec3& o, const Vec3& d) const;

  // Does a surface lie between the eye and the point?
  bool blocked(const Vec3& eye, const Vec3& point) const;

 private:
  const WorldConfig& config_;
};

}  // namespace slam::core

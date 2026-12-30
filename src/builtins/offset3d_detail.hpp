#pragma once
// Steps of the 3D offset() (offset3d.cpp) that answer for rounding: what they guard against comes
// out of Manifold only now and then, so the tests hand it to them.
#include <manifold/manifold.h>

#include <functional>
#include <vector>

namespace oscadeval::offset3d_detail {

using manifold::Manifold;
using manifold::vec3;

std::vector<vec3> cornerPoints(const vec3& pv, const std::vector<vec3>& ns, double d);

Manifold cleanShells(const Manifold& out, const Manifold& A, const std::function<std::vector<Manifold>()>& makePieces,
                     double d);

bool isConvexOffset(const Manifold& h, const std::vector<vec3>& points, const std::vector<vec3>& fn,
                    const std::vector<double>& fc, double tol);

} // namespace oscadeval::offset3d_detail

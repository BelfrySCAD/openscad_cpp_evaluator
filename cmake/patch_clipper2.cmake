# Patches the Clipper2 source Manifold fetches (46f63917); run from the root
# CMakeLists.txt, in the source directory.
#
# When two crossings round to one point, a small hole of a union can become a
# loop of the path around it. ClipperBase::DoSplitOp() cuts such a loop off
# and discards it if it is the smaller part and turns the other way: right for
# a stray twist outside the path, but inside it that loop is a hole, and
# discarding it filled the hole. BOSL2's sparse_wall() lost a triangle so.
# This is AngusJohnson/Clipper2#1109 (JuFrolov), which keeps a loop that lies
# inside the path. Open there as of 2026-12; drop this patch when Manifold's
# pin is past it.
#
# Idempotent, and an error when the code around it has changed, as
# patch_manifold.cmake is.
set(file CPP/Clipper2Lib/src/clipper.engine.cpp)
file(READ ${file} src)
string(FIND "${src}" "TriangleInsidePath" at)
if(NOT at EQUAL -1)
  message(STATUS "patch_clipper2.cmake: already applied")
  return()
endif()

set(before_function "  void ReverseOutPts(OutPt* op)\n")
set(function [=[
  // returns true when the triangle's centroid has a non-zero winding number
  // relative to the closed path at op (the centroid is kept in doubles so that
  // it isn't rounded outside a very thin triangle)
  inline bool TriangleInsidePath(const OutPt* op,
    const Point64& pt1, const Point64& pt2, const Point64& pt3)
  {
    const double x = (static_cast<double>(pt1.x) + pt2.x + pt3.x) / 3;
    const double y = (static_cast<double>(pt1.y) + pt2.y + pt3.y) / 3;
    int winding = 0;
    const OutPt* op2 = op;
    do
    {
      const Point64& p = op2->pt;
      const Point64& q = op2->next->pt;
      const double cross = static_cast<double>(q.x - p.x) * (y - p.y) -
        (x - p.x) * static_cast<double>(q.y - p.y);
      if (p.y <= y)
      {
        if (q.y > y && cross > 0) ++winding;
      }
      else if (q.y <= y && cross < 0) --winding;
      op2 = op2->next;
    } while (op2 != op);
    return winding != 0;
  }

]=])
set(test "(absArea2 > absArea1 || (area2 > 0) == (area1 > 0)))\n")
set(new_test "(absArea2 > absArea1 || (area2 > 0) == (area1 > 0) ||\n        TriangleInsidePath(prevOp, ip, splitOp->pt, splitOp->next->pt)))\n")

foreach(anchor IN ITEMS "${before_function}" "${test}")
  string(FIND "${src}" "${anchor}" first)
  string(FIND "${src}" "${anchor}" last REVERSE)
  if(first EQUAL -1 OR NOT first EQUAL last)
    message(FATAL_ERROR "patch_clipper2.cmake: ${file} changed around DoSplitOp(); update the patch")
  endif()
endforeach()
string(REPLACE "${before_function}" "${function}${before_function}" src "${src}")
string(REPLACE "${test}" "${new_test}" src "${src}")
file(WRITE ${file} "${src}")
message(STATUS "patch_clipper2.cmake: DoSplitOp() keeps a hole it splits off")

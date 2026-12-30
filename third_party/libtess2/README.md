# libtess2

Mikko Mononen's libtess2 (SGI Free Software License B 2.0, see LICENSE.txt), from
https://github.com/memononen/libtess2: commit c655ececd59c2227b4fb2a1138c8087cd4ac980b
(2015-01-13) with that repository's own next fixes, all of the same day:

- e8cac53: the normal of a collinear contour uses the shortest axis;
- 7e004eb and d7c34ac: an empty bounding box cannot make the sweep's sentinels coincide.

and one of ours: `Margin()` in `sweep.c` keeps the sentinels off the outline when that is only a few
float steps wide, which crashed.

Later revisions split differently (fe8e02c, 2018, tests an edge another way), so an update changes
how polyhedron() faces that are not flat fold. Compiled as C with warnings off; see src/CMakeLists.txt.

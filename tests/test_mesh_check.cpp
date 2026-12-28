// The four manifoldness conditions fail independently, so each fixture
// here breaks exactly one and asserts the others stay clean. A fixture that
// breaks two cannot show which condition the code is actually detecting.
#include <gtest/gtest.h>

#include "openscad_cpp_evaluator/mesh_check.hpp"

#include <algorithm>
#include <cmath>

using namespace oscadeval;

namespace {

manifold::MeshGL build(const std::vector<float>& verts, const std::vector<uint32_t>& tris) {
    manifold::MeshGL m;
    m.numProp = 3;
    m.vertProperties = verts;
    m.triVerts = tris;
    return m;
}

// A closed tetrahedron, wound consistently outward.
manifold::MeshGL tetra() {
    return build({0, 0, 0,  1, 0, 0,  0, 1, 0,  0, 0, 1},
                 {0, 2, 1,  0, 1, 3,  1, 2, 3,  0, 3, 2});
}

}  // namespace

TEST(MeshCheck, ACleanTetrahedronPassesEveryCondition) {
    const MeshDiagnosis d = checkMesh(tetra());
    EXPECT_TRUE(d.ok()) << d.summary();
    EXPECT_TRUE(d.watertight());
    EXPECT_TRUE(d.manifold());
    EXPECT_TRUE(d.orientable());
    EXPECT_EQ(d.summary(), "");
}

TEST(MeshCheck, AMissingFaceIsThreeBoundaryEdges) {
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);       // drop the last face
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.boundaryEdges, 3u) << d.summary();
    EXPECT_FALSE(d.watertight());
    // Only this condition: the remaining faces are still wound together and
    // no vertex pinches.
    EXPECT_EQ(d.nonManifoldEdges, 0u);
    EXPECT_EQ(d.inconsistentEdges, 0u);
    EXPECT_EQ(d.pinchedVertices, 0u);
}

TEST(MeshCheck, AThirdFaceOnAnEdgeIsNonManifoldButStillWatertightByEdgeCount) {
    manifold::MeshGL m = tetra();
    // A flap hanging off edge 0-1, sharing it with the two faces already
    // there. Watertight is about holes; this is the opposite problem.
    m.vertProperties.insert(m.vertProperties.end(), {1.0f, 1.0f, 1.0f});
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 4u});
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.nonManifoldEdges, 1u) << d.summary();
    EXPECT_FALSE(d.manifold());
}

TEST(MeshCheck, TwoTetrahedraSharingOneVertexPinchThere) {
    // Every edge still has exactly two faces, which is why the edge test
    // alone cannot see this and the vertex link has to be walked.
    manifold::MeshGL m = tetra();
    const uint32_t base = 4;
    m.vertProperties.insert(m.vertProperties.end(),
                            {0, 0, -1,  1, 0, -1,  0, 1, -1});
    // Second tetrahedron, meeting the first only at vertex 0.
    m.triVerts.insert(m.triVerts.end(), {
        0u, base + 1, base,      0u, base, base + 2,
        0u, base + 2, base + 1,  base, base + 1, base + 2});
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.pinchedVertices, 1u) << d.summary();
    EXPECT_EQ(d.boundaryEdges, 0u) << "still closed: " << d.summary();
    EXPECT_EQ(d.nonManifoldEdges, 0u) << "no edge has three faces: " << d.summary();
    EXPECT_FALSE(d.manifold());
}

TEST(MeshCheck, ThreeTetrahedraOnOneVertexAreStillOnePinchedVertex) {
    // The link at vertex 0 falls into THREE pieces, not two. The count is of
    // pinched VERTICES, so this is still 1 -- worth pinning because the walk
    // only has to notice that the link is not one piece, and an
    // implementation that counts pieces instead would say 2 here and agree
    // with the two-tetrahedron case by luck.
    manifold::MeshGL m = tetra();
    for (int k = 0; k < 2; ++k) {
        const uint32_t base = static_cast<uint32_t>(m.vertProperties.size() / 3);
        const float z = -1.0f - static_cast<float>(k) * 2.0f;
        m.vertProperties.insert(m.vertProperties.end(),
                                {0, 0, z,  1, 0, z,  0, 1, z});
        m.triVerts.insert(m.triVerts.end(), {
            0u, base + 1, base,      0u, base, base + 2,
            0u, base + 2, base + 1,  base, base + 1, base + 2});
    }
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.pinchedVertices, 1u) << d.summary();
}

TEST(MeshCheck, AReversedFaceIsCaughtAsInconsistentWinding) {
    manifold::MeshGL m = tetra();
    std::swap(m.triVerts[1], m.triVerts[2]);      // flip one face
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.inconsistentEdges, 3u) << d.summary();
    EXPECT_FALSE(d.orientable());
    // Reversing a face does not open a hole -- the edges are still used
    // twice each, just the wrong way round.
    EXPECT_EQ(d.boundaryEdges, 0u) << d.summary();
    EXPECT_EQ(d.nonManifoldEdges, 0u) << d.summary();
}

TEST(MeshCheck, DegenerateAndDuplicateFacesAreReportedSeparately) {
    manifold::MeshGL m = tetra();
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 1u});     // repeated index
    m.triVerts.insert(m.triVerts.end(), {0u, 2u, 1u});     // same as face 0
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.degenerateFaces, 1u) << d.summary();
    EXPECT_EQ(d.duplicateFaces, 1u) << d.summary();
}

// duplicateFaces counts REPEATS, not distinct faces that happen to repeat --
// a face present three times is two duplicates. Worth its own case because
// the count is no longer produced one insertion at a time (a std::set whose
// insert() reported "already there"); it now comes from the length of a run
// in a sorted list, where an off-by-one is easy and silent.
TEST(MeshCheck, AFacePresentThreeTimesIsTwoDuplicates) {
    manifold::MeshGL m = tetra();
    m.triVerts.insert(m.triVerts.end(), {0u, 2u, 1u}); // same as face 0
    m.triVerts.insert(m.triVerts.end(), {2u, 1u, 0u}); // same again, rotated
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.duplicateFaces, 2u) << d.summary();
}

// A sliver is still a face. Dropping zero-area triangles before building
// the edge map leaves their edges with one face each, which reads as a hole
// that is not there -- a level-4 Menger sponge is manifold with every face
// present and reported 722 boundary edges without them.
TEST(MeshCheck, AZeroAreaFaceIsReportedWithoutInventingHoles) {
    // A closed cube whose top face is fanned through Q, a point sitting
    // exactly on the diagonal 4-6. That makes face {4,8,6} zero-area while
    // every edge it owns is still shared with a real neighbour -- which is
    // the shape CSG actually produces. Drop the sliver and edges 4-8, 8-6
    // and 4-6 each lose a face, so three holes appear that were never there.
    manifold::MeshGL m = build(
        {0, 0, 0,  1, 0, 0,  1, 1, 0,  0, 1, 0,
         0, 0, 1,  1, 0, 1,  1, 1, 1,  0, 1, 1,
         0.5f, 0.5f, 1},                      // 8: on the diagonal 4-6
        {
            0, 2, 1,  0, 3, 2,                // bottom
            4, 5, 8,  5, 6, 8,  4, 8, 6,      // top, fanned; {4,8,6} is the sliver
            4, 6, 7,
            0, 1, 5,  0, 5, 4,                // sides
            1, 2, 6,  1, 6, 5,
            2, 3, 7,  2, 7, 6,
            3, 0, 4,  3, 4, 7,
        });
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.degenerateFaces, 1u) << "fixture has no sliver: " << d.summary();
    EXPECT_EQ(d.boundaryEdges, 0u)
        << "dropping the sliver invented holes: " << d.summary();
    EXPECT_TRUE(d.watertight()) << d.summary();
}

// A face naming the same vertex twice is different: its self-edge cannot be
// matched by anything, so it does have to leave the topology.
TEST(MeshCheck, AFaceWithARepeatedVertexIsExcludedFromTheTopology) {
    manifold::MeshGL m = tetra();
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 1u});
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.degenerateFaces, 1u) << d.summary();
    EXPECT_EQ(d.boundaryEdges, 0u) << "its self-edge leaked in: " << d.summary();
    EXPECT_TRUE(d.watertight()) << d.summary();
}

TEST(MeshCheck, CoincidentButDistinctVerticesAreReported) {
    manifold::MeshGL m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, 0});   // copy of vertex 0
    const MeshDiagnosis d = checkMesh(m);
    EXPECT_EQ(d.unweldedVertices, 1u) << d.summary();
}

TEST(MeshCheck, TheSummaryNamesWhatIsWrong) {
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);
    const std::string s = checkMesh(m).summary();
    EXPECT_NE(s.find("3 boundary edges"), std::string::npos) << s;
}

// -- repair ---------------------------------------------------------------

TEST(MeshRepair, FillsAMissingFace) {
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);
    ASSERT_EQ(checkMesh(m).boundaryEdges, 3u);

    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.filledHoles, 1u) << r.summary();
    const MeshDiagnosis d = checkMesh(fixed);
    EXPECT_EQ(d.boundaryEdges, 0u) << d.summary();
    EXPECT_TRUE(d.ok()) << d.summary();
}

TEST(MeshRepair, WeldsSplitVerticesThatWereFakingAHole) {
    // The usual reason a mesh "looks closed but isn't": the two halves use
    // different indices for the same corner, so the shared edges are really
    // pairs of boundary edges.
    manifold::MeshGL m = tetra();
    const uint32_t dup = 4;
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, 0});   // == vertex 0
    for (size_t i = 0; i < m.triVerts.size(); ++i) {
        if (m.triVerts[i] == 0 && i >= 6) m.triVerts[i] = dup;    // later faces only
    }
    EXPECT_GT(checkMesh(m).boundaryEdges, 0u);

    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.weldedVertices, 1u) << r.summary();
    EXPECT_EQ(checkMesh(fixed).boundaryEdges, 0u) << checkMesh(fixed).summary();
}

// Faces that fill a hole count towards the volume of the piece they close.
// They used to count towards the first piece, which turned the second one,
// or only its faces, the wrong way round.
TEST(MeshRepair, FillsAHoleInALaterPiece) {
    manifold::MeshGL m = tetra();
    for (const float v : {5, 0, 0,  6, 0, 0,  5, 1, 0,  5, 0, 1}) m.vertProperties.push_back(v);
    for (const uint32_t v : {4, 6, 5,  4, 5, 7,  5, 6, 7}) m.triVerts.push_back(v);  // no {4, 7, 6}
    MeshRepairReport r;
    const manifold::MeshGL out = repairMesh(m, r);
    EXPECT_EQ(r.filledHoles, 1u);
    EXPECT_EQ(r.reversedFaces, 0u);
    EXPECT_TRUE(checkMesh(out).ok()) << checkMesh(out).summary();
    const manifold::Manifold solid(out);
    ASSERT_EQ(solid.Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(solid.Volume(), 1.0 / 3, 1e-6);
}

TEST(MeshRepair, RewindsAReversedFace) {
    manifold::MeshGL m = tetra();
    std::swap(m.triVerts[1], m.triVerts[2]);
    ASSERT_EQ(checkMesh(m).inconsistentEdges, 3u);

    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.reversedFaces, 1u) << r.summary();
    EXPECT_TRUE(checkMesh(fixed).orientable()) << checkMesh(fixed).summary();
}

// Consistency and outwardness are different properties, and the fix for
// one can break the other: flood-filling the winding from a seed face that
// was itself reversed turns the whole component inside out, consistently.
// That is what this caught the first time round.
TEST(MeshRepair, LeavesTheMeshFacingOutwardNotMerelyConsistent) {
    manifold::MeshGL m = tetra();
    std::swap(m.triVerts[1], m.triVerts[2]);      // reverse face 0, the seed
    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);

    EXPECT_TRUE(checkMesh(fixed).orientable());
    // Positive signed volume == normals point out.
    double vol = 0;
    for (size_t t = 0; t + 2 < fixed.triVerts.size(); t += 3) {
        const float* a = &fixed.vertProperties[fixed.triVerts[t] * 3];
        const float* b = &fixed.vertProperties[fixed.triVerts[t + 1] * 3];
        const float* c = &fixed.vertProperties[fixed.triVerts[t + 2] * 3];
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1])
                - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
    }
    EXPECT_GT(vol, 0.0) << "inside out; volume " << vol;
    // And it should say it moved one face, not the three it turned over on
    // the way to that answer.
    EXPECT_EQ(r.reversedFaces, 1u) << r.summary();
}

TEST(MeshRepair, DropsDegenerateAndDuplicateFaces) {
    manifold::MeshGL m = tetra();
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 1u});
    m.triVerts.insert(m.triVerts.end(), {0u, 2u, 1u});
    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.droppedDegenerate, 1u) << r.summary();
    EXPECT_EQ(r.droppedDuplicate, 1u) << r.summary();
    EXPECT_TRUE(checkMesh(fixed).ok()) << checkMesh(fixed).summary();
}

TEST(MeshRepair, LeavesAGoodMeshAlone) {
    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(tetra(), r);
    EXPECT_FALSE(r.didAnything()) << r.summary();
    EXPECT_EQ(fixed.triVerts, tetra().triVerts);
    EXPECT_TRUE(checkMesh(fixed).ok());
}

TEST(MeshRepair, ReportsWhatItDid) {
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);
    MeshRepairReport r;
    repairMesh(m, r);
    EXPECT_NE(r.summary().find("hole filled"), std::string::npos) << r.summary();
}

// -- sliver stripping -----------------------------------------------------

// The cube whose top face is fanned through a point on its diagonal, from
// the check tests above: manifold, with one zero-area face.
namespace {
manifold::MeshGL cubeWithSliver() {
    return build(
        {0, 0, 0,  1, 0, 0,  1, 1, 0,  0, 1, 0,
         0, 0, 1,  1, 0, 1,  1, 1, 1,  0, 1, 1,
         0.5f, 0.5f, 1},
        {
            0, 2, 1,  0, 3, 2,
            4, 5, 8,  5, 6, 8,  4, 8, 6,
            4, 6, 7,
            0, 1, 5,  0, 5, 4,
            1, 2, 6,  1, 6, 5,
            2, 3, 7,  2, 7, 6,
            3, 0, 4,  3, 4, 7,
        });
}

double signedVolume(const manifold::MeshGL& m) {
    double vol = 0;
    for (size_t t = 0; t + 2 < m.triVerts.size(); t += 3) {
        const float* a = &m.vertProperties[m.triVerts[t] * 3];
        const float* b = &m.vertProperties[m.triVerts[t + 1] * 3];
        const float* c = &m.vertProperties[m.triVerts[t + 2] * 3];
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1])
                - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
    }
    return vol;
}
}  // namespace

TEST(SliverStrip, RemovesTheSliverAndRestitchesTheTJoint) {
    const manifold::MeshGL m = cubeWithSliver();
    ASSERT_EQ(checkMesh(m).degenerateFaces, 1u);
    ASSERT_TRUE(checkMesh(m).manifold());

    SliverStripReport r;
    const manifold::MeshGL out = stripSlivers(m, r);
    EXPECT_EQ(r.removed, 1u) << "sliver not removed";
    EXPECT_EQ(r.restitched, 1u) << "neighbour not split";

    const MeshDiagnosis d = checkMesh(out);
    EXPECT_EQ(d.degenerateFaces, 0u) << d.summary();
    // The point of restitching: simply deleting the face would leave the
    // middle vertex sitting on the neighbour's edge, and three holes.
    EXPECT_EQ(d.boundaryEdges, 0u) << "deleting alone left holes: " << d.summary();
    EXPECT_TRUE(d.manifold()) << d.summary();
}

TEST(SliverStrip, MovesNoGeometry) {
    // A retriangulation, not a repair: the solid must be identical.
    const manifold::MeshGL m = cubeWithSliver();
    SliverStripReport r;
    const manifold::MeshGL out = stripSlivers(m, r);
    EXPECT_NEAR(signedVolume(out), signedVolume(m), 1e-9);
    // Two faces out -- the sliver and the neighbour it was stuck to -- and
    // the neighbour's two halves in. The count is unchanged.
    EXPECT_EQ(out.triVerts.size() / 3, m.triVerts.size() / 3);
}

TEST(SliverStrip, LeavesACleanMeshUntouched) {
    SliverStripReport r;
    const manifold::MeshGL out = stripSlivers(tetra(), r);
    EXPECT_EQ(r.removed, 0u);
    EXPECT_EQ(r.passes, 0u) << "walked a mesh with nothing to do";
    EXPECT_EQ(out.triVerts, tetra().triVerts);
}

// A zero-area face with two corners at one point is a needle, not a
// T-joint: its two long edges run between the same pair of points, so the
// faces on either side already meet once it is gone. Splitting a neighbour
// for it would be wrong -- there is no middle vertex to split at.
TEST(SliverStrip, ANeedleIsRemovedWithoutSplittingAnything) {
    manifold::MeshGL m = tetra();
    // Vertex 4 sits exactly on vertex 1, and the needle {0,1,4} has two
    // corners at that one point.
    m.vertProperties.insert(m.vertProperties.end(), {1, 0, 0});
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 4u});
    ASSERT_GT(checkMesh(m).degenerateFaces, 0u);

    SliverStripReport r;
    const manifold::MeshGL out = stripSlivers(m, r);
    EXPECT_EQ(r.needles, 1u) << "not recognised as a needle: " << r.removed;
    EXPECT_EQ(r.restitched, 0u) << "split a neighbour it did not need to";

    const MeshDiagnosis d = checkMesh(out);
    EXPECT_EQ(d.degenerateFaces, 0u) << d.summary();
    EXPECT_EQ(d.boundaryEdges, 0u) << "removal left holes: " << d.summary();
    EXPECT_TRUE(d.manifold()) << d.summary();
}

// A pyramid whose apex is a vertex of its own for each side, with a needle
// between each side and the next. All of those vertices must become one,
// whatever order the needles come in: a corner folded a second time used to
// forget the first, and a chain of more than 8 was given up on.
TEST(SliverStrip, AnApexOfManyCoincidentVerticesBecomesOne) {
    const auto pyramid = [](const std::vector<uint32_t>& apex) {  // which copy side i has
        const uint32_t n = static_cast<uint32_t>(apex.size());
        manifold::MeshGL m = build({}, {});
        for (uint32_t i = 0; i < n; ++i) {
            const double a = i * 2 * 3.14159265358979 / n;
            for (const double v : {std::cos(a), std::sin(a), 0.0}) m.vertProperties.push_back(static_cast<float>(v));
        }
        for (uint32_t i = 0; i < n; ++i) m.vertProperties.insert(m.vertProperties.end(), {0, 0, 1});
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t j = (i + 1) % n;
            m.triVerts.insert(m.triVerts.end(), {i, j, n + apex[i]});
            m.triVerts.insert(m.triVerts.end(), {j, n + apex[j], n + apex[i]});  // the needle
            if (i > 1) m.triVerts.insert(m.triVerts.end(), {0, i, i - 1});       // the base
        }
        // The needles' third edges close the hole at the apex.
        for (uint32_t i = 2; i < n; ++i)
            m.triVerts.insert(m.triVerts.end(), {n + apex[0], n + apex[i - 1], n + apex[i]});
        return m;
    };
    const auto check = [&](const std::vector<uint32_t>& apex) {
        const manifold::MeshGL m = pyramid(apex);
        ASSERT_TRUE(checkMesh(m).manifold()) << checkMesh(m).summary();
        SliverStripReport r;
        const MeshDiagnosis d = checkMesh(stripSlivers(m, r));
        EXPECT_EQ(d.boundaryEdges, 0u) << ::testing::PrintToString(apex) << ": " << d.summary();
        EXPECT_EQ(d.degenerateFaces, 0u) << d.summary();
    };
    std::vector<uint32_t> apex = {0, 1, 2, 3, 4};
    do check(apex);
    while (std::next_permutation(apex.begin(), apex.end()));
    check({11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0});
}

// Three copies of one position is TWO welds, not one, and the survivor is the
// lowest-numbered of them. Both facts used to fall out of inserting into a
// std::map and keeping whatever was already there; they now come from run
// lengths in a sorted list, where an off-by-one or a wrong representative
// would be silent -- the geometry is identical either way, only the indices
// differ.
TEST(MeshCheck, ThreeCoincidentVerticesAreTwoWeldsOntoTheLowestIndex) {
    manifold::MeshGL m = tetra();
    const uint32_t a = 4, b = 5;
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, 0});   // == vertex 0
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, 0});   // == vertex 0 again
    bool usedA = false;
    for (size_t i = 0; i < m.triVerts.size(); ++i) {
        if (m.triVerts[i] != 0 || i < 6) continue;
        m.triVerts[i] = usedA ? b : a;                            // spread over both copies
        usedA = !usedA;
    }

    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.weldedVertices, 2u) << r.summary();
    for (uint32_t v : fixed.triVerts) {
        EXPECT_NE(v, a) << "welded away, so no face may still name it";
        EXPECT_NE(v, b) << "welded away, so no face may still name it";
    }
}

// import(repair=true) goes through repairMesh, so it has to deal with
// slivers too -- an imported STL is exactly where they turn up.
TEST(MeshRepair, StripsSliversAndRestitchesThem) {
    const manifold::MeshGL m = cubeWithSliver();
    ASSERT_EQ(checkMesh(m).degenerateFaces, 1u);

    MeshRepairReport r;
    const manifold::MeshGL out = repairMesh(m, r);
    const MeshDiagnosis d = checkMesh(out);
    EXPECT_EQ(d.degenerateFaces, 0u) << "sliver survived repair: " << d.summary();
    EXPECT_EQ(d.boundaryEdges, 0u) << "removal left holes: " << d.summary();
    EXPECT_TRUE(d.manifold()) << d.summary();
}

// A needle needs no restitching, and welding alone already handles it:
// collapsing the coincident pair turns the face into one naming a vertex
// twice, which repair drops. Worth pinning, because it is the reason
// repair coped with needles before it knew about slivers at all.
TEST(MeshRepair, WeldingAloneDisposesOfANeedle) {
    manifold::MeshGL m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {1, 0, 0});   // == vertex 1
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 4u});

    MeshRepairReport r;
    const manifold::MeshGL out = repairMesh(m, r);
    EXPECT_GT(r.weldedVertices, 0u) << r.summary();
    EXPECT_GT(r.droppedDegenerate, 0u) << r.summary();
    const MeshDiagnosis d = checkMesh(out);
    EXPECT_EQ(d.degenerateFaces, 0u) << d.summary();
    EXPECT_TRUE(d.manifold()) << d.summary();
}

// -- both precisions ------------------------------------------------------

namespace {

manifold::MeshGL64 to64(const manifold::MeshGL& m) {
    manifold::MeshGL64 r;
    r.numProp = m.numProp;
    r.vertProperties.assign(m.vertProperties.begin(), m.vertProperties.end());
    r.triVerts.assign(m.triVerts.begin(), m.triVerts.end());
    return r;
}

std::vector<std::pair<std::string, manifold::MeshGL>> fixtures() {
    std::vector<std::pair<std::string, manifold::MeshGL>> out;
    out.emplace_back("clean", tetra());
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);
    out.emplace_back("missing face", m);
    m.numProp = 0;  // means three
    out.emplace_back("missing face, numProp 0", m);
    m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {1.0f, 1.0f, 1.0f});
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 4u});
    out.emplace_back("flap", m);
    m = tetra();
    std::swap(m.triVerts[1], m.triVerts[2]);
    out.emplace_back("reversed face", m);
    m = tetra();
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 1u, 1u, 0u, 1u, 1u, 1u, 0u, 0u, 2u, 1u, 2u, 1u, 0u});
    out.emplace_back("degenerate and duplicate", m);
    m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, -1, 1, 0, -1, 0, 1, -1});
    m.triVerts.insert(m.triVerts.end(), {0u, 5u, 4u, 0u, 4u, 6u, 0u, 6u, 5u, 4u, 5u, 6u});
    out.emplace_back("pinched", m);
    m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {0, 0, 0});
    for (size_t i = 6; i < m.triVerts.size(); ++i)
        if (m.triVerts[i] == 0) m.triVerts[i] = 4;
    out.emplace_back("split vertex", m);
    out.emplace_back("sliver", cubeWithSliver());
    m = tetra();
    m.vertProperties.insert(m.vertProperties.end(), {1, 0, 0});
    m.triVerts.insert(m.triVerts.end(), {0u, 1u, 4u});
    out.emplace_back("needle", m);
    out.emplace_back("lone sliver", build({0, 0, 0, 1, 0, 0, 2, 0, 0}, {0, 1, 2}));
    out.emplace_back("sliver pair", build({0, 0, 0, 1, 0, 0, 3, 0, 0, 2, 0, 0}, {0, 1, 2, 0, 2, 3}));
    return out;
}

}  // namespace

// MeshGL64 is what a caller holding real coordinates passes; every check,
// repair and strip must come out the same as for MeshGL on the same mesh.
TEST(MeshCheck, BothPrecisionsAgreeOnEveryFixture) {
    for (const auto& [name, m] : fixtures()) {
        const manifold::MeshGL64 m64 = to64(m);
        const MeshDiagnosis d = checkMesh(m), d64 = checkMesh(m64);
        EXPECT_EQ(d.summary(), d64.summary()) << name;
        EXPECT_EQ(d.ok(), d64.ok()) << name;
        EXPECT_EQ(d.unweldedVertices, d64.unweldedVertices) << name;
        EXPECT_EQ(d.degenerateFaces, d64.degenerateFaces) << name;

        MeshRepairReport r, r64;
        const manifold::MeshGL fixed = repairMesh(m, r);
        const manifold::MeshGL64 fixed64 = repairMesh(m64, r64);
        EXPECT_EQ(r.summary(), r64.summary()) << name;
        EXPECT_EQ(r.didAnything() || r.unfilledHoles, !r.summary().empty()) << name;
        EXPECT_EQ(std::vector<uint64_t>(fixed.triVerts.begin(), fixed.triVerts.end()), fixed64.triVerts) << name;
        EXPECT_EQ(checkMesh(fixed).summary(), checkMesh(fixed64).summary()) << name;

        SliverStripReport s, s64;
        const manifold::MeshGL stripped = stripSlivers(m, s);
        const manifold::MeshGL64 stripped64 = stripSlivers(m64, s64);
        EXPECT_EQ(s.removed, s64.removed) << name;
        EXPECT_EQ(s.restitched, s64.restitched) << name;
        EXPECT_EQ(s.needles, s64.needles) << name;
        EXPECT_EQ(std::vector<uint64_t>(stripped.triVerts.begin(), stripped.triVerts.end()), stripped64.triVerts)
            << name;
    }
}

// A stride other than three: numProp 0 means three, and extra properties
// after the position are skipped.
TEST(MeshCheck, VertexStrideIsHonoured) {
    manifold::MeshGL m = tetra();
    m.triVerts.resize(9);
    manifold::MeshGL zero = m;
    zero.numProp = 0;
    EXPECT_EQ(checkMesh(zero).summary(), checkMesh(m).summary());
    manifold::MeshGL four = m;
    four.numProp = 4;
    four.vertProperties.clear();
    for (size_t v = 0; v < 4; ++v) {
        four.vertProperties.insert(four.vertProperties.end(), m.vertProperties.begin() + static_cast<long>(v * 3),
                                   m.vertProperties.begin() + static_cast<long>(v * 3 + 3));
        four.vertProperties.push_back(7.0f);  // a property every vertex shares
    }
    EXPECT_EQ(checkMesh(four).summary(), checkMesh(m).summary());
    EXPECT_EQ(checkMesh(four).unweldedVertices, 0u);
}

// Every face wound inward is consistent but inside out: repair turns the
// whole component over and says it re-wound all four.
TEST(MeshRepair, TurnsAnInsideOutSolidRightSideOut) {
    manifold::MeshGL m = tetra();
    for (size_t t = 0; t < 4; ++t) std::swap(m.triVerts[t * 3 + 1], m.triVerts[t * 3 + 2]);
    ASSERT_TRUE(checkMesh(m).ok());
    ASSERT_LT(signedVolume(m), 0.0);
    MeshRepairReport r;
    const manifold::MeshGL fixed = repairMesh(m, r);
    EXPECT_EQ(r.summary(), "4 faces re-wound");
    EXPECT_GT(signedVolume(fixed), 0.0);
}

TEST(MeshRepair, SummaryCountsInTheSingularAndPlural) {
    MeshRepairReport one;
    one.weldedVertices = one.droppedDegenerate = one.droppedDuplicate = one.reversedFaces = one.splitVertices =
        one.filledHoles = one.strippedSlivers = one.unfilledHoles = 1;
    one.filledTriangles = 1;
    EXPECT_EQ(one.summary(),
              "1 vertex welded, 1 degenerate face dropped, 1 duplicate face dropped, 1 face re-wound, "
              "1 pinched vertex split, 1 hole filled (1 triangles), 1 zero-area face stripped, 1 hole left open");
    // Each kind of change on its own counts as having done something; a hole
    // it could not fill does not.
    for (size_t MeshRepairReport::*field :
         {&MeshRepairReport::weldedVertices, &MeshRepairReport::droppedDegenerate, &MeshRepairReport::droppedDuplicate,
          &MeshRepairReport::reversedFaces, &MeshRepairReport::filledHoles, &MeshRepairReport::splitVertices,
          &MeshRepairReport::strippedSlivers, &MeshRepairReport::unfilledHoles}) {
        MeshRepairReport only;
        only.*field = 1;
        EXPECT_EQ(only.didAnything(), field != &MeshRepairReport::unfilledHoles) << only.summary();
    }
    MeshRepairReport two;
    two.weldedVertices = two.droppedDegenerate = two.droppedDuplicate = two.reversedFaces = two.splitVertices =
        two.filledHoles = two.strippedSlivers = two.unfilledHoles = 2;
    two.filledTriangles = 3;
    EXPECT_EQ(two.summary(),
              "2 vertices welded, 2 degenerate faces dropped, 2 duplicate faces dropped, 2 faces re-wound, "
              "2 pinched vertices split, 2 holes filled (3 triangles), 2 zero-area faces stripped, 2 holes left open");
}

// Tolerance 0 welds exactly equal positions only, -0 and 0 being one; a
// positive tolerance also welds across a grid-cell boundary, but only a
// point within reach on every axis.
TEST(MeshCheck, WeldPointsExactAndAcrossCellBoundaries) {
    const std::vector<double> exact = {0, 0, 0, -0.0, 0, 0, 1e-12, 0, 0};
    EXPECT_EQ(weldPoints(exact.data(), 3, 3, 0.0), (std::vector<size_t>{0, 0, 2}));
    const std::vector<float> exactF = {1, 2, 3, 1, 2, 3};
    EXPECT_EQ(weldPoints(exactF.data(), 2, 3, 0.0), (std::vector<size_t>{0, 0}));

    // Tolerance 0.1: x=0.049 rounds into cell 0 and leans toward cell 1,
    // where a point within reach (1/320) on every axis welds to it and one
    // out of reach on any single axis does not.
    // Too far out for a grid cell to have a number: only equal points weld.
    const std::vector<double> far{0, 0, 0, 0, 0, 2e13, 0, 0, 3e13, 0, 0, 1e300, 0, 0, 2e13, 0, 0, -1e300};
    EXPECT_EQ(weldPoints(far.data(), 6, 3, 1e-6), (std::vector<size_t>{0, 1, 2, 3, 1, 5}));
    const auto weldTwo = [](std::vector<double> p) { return weldPoints(p.data(), 2, 3, 0.1); };
    EXPECT_EQ(weldTwo({0.049, 0, 0, 0.051, 0, 0}), (std::vector<size_t>{0, 0}));
    EXPECT_EQ(weldTwo({0.049, 0, 0, 0.055, 0, 0}), (std::vector<size_t>{0, 1}));
    EXPECT_EQ(weldTwo({0.049, 0, 0, 0.051, 0.004, 0}), (std::vector<size_t>{0, 1}));
    EXPECT_EQ(weldTwo({0.049, 0, 0, 0.051, 0, 0.004}), (std::vector<size_t>{0, 1}));
    const std::vector<float> f = {0.049f, 0, 0, 0.051f, 0, 0, 0.049f, 1, 0, 0.055f, 1, 0};
    EXPECT_EQ(weldPoints(f.data(), 4, 3, 0.1), (std::vector<size_t>{0, 0, 2, 3}));
}

// A sliver with no face across its long edge has nothing to be stitched
// into: it is left, counted, and the pass ends instead of looping.
TEST(SliverStrip, ASliverWithNoNeighbourIsLeftBehind) {
    const manifold::MeshGL m = build({0, 0, 0, 1, 0, 0, 2, 0, 0}, {0, 1, 2});
    SliverStripReport r;
    const manifold::MeshGL out = stripSlivers(m, r);
    EXPECT_EQ(r.leftBehind, 1u);
    EXPECT_EQ(r.removed, 0u);
    EXPECT_EQ(r.passes, 1u);
    EXPECT_EQ(out.triVerts, m.triVerts);
}

// Two slivers sharing their long edge are each other's only candidate; one
// is split into the other rather than both being left forever, and the
// second, consumed by that split, is not visited again.
TEST(SliverStrip, TwoSliversOnOneLongEdgeFallBackOnEachOther) {
    const manifold::MeshGL m = build({0, 0, 0, 1, 0, 0, 3, 0, 0, 2, 0, 0}, {0, 1, 2, 0, 2, 3});
    SliverStripReport r;
    stripSlivers(m, r);
    // Pass 1 splits the second at x=1 into two halves; those halves share no
    // long edge with anything, so pass 2 leaves both and stops.
    EXPECT_EQ(r.restitched, 1u);
    EXPECT_EQ(r.removed, 1u);
    EXPECT_EQ(r.leftBehind, 2u);
    EXPECT_EQ(r.passes, 2u);
}

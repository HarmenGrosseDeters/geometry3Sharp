// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for Lever S2 (#2226): single-walk KeepClearOf with per-triangle exact closed box cull
    /// and cached degeneracy. Covers toggle bit-identity, individual rejection by each of the three
    /// checks, single-visit guarantee, degenerate/coplanar obstacles, reuse, parallelism, and Similarity.All().
    /// </summary>
    public class ReducerKeepClearOfSingleWalkTests
    {
        static DMesh3 MakeSphere(double radius, int subdivisions, Vector3d center)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (center != Vector3d.Zero)
                MeshTransforms.Translate(m, center);
            return m;
        }

        // Subclass exposing protected collapse_creates_intersection for surgical single-collapse checks.
        class ProbeReducer : Reducer
        {
            public ProbeReducer(DMesh3 m) : base(m)
            {
                PreventSelfIntersections = true;
                ensure_triangle_grid();
            }
            public bool TestCollapse(int a, int b, int vKeep, Vector3d newPos)
            {
                return collapse_creates_intersection(a, b, vKeep, newPos);
            }
        }

        // Open 6-triangle tent over square rim in z = 0 with top ridge edge (a, b) at z = 1:
        //   rim: r0=(-2,-2,0), r1=(2,-2,0), r2=(2,2,0), r3=(-2,2,0)
        //   ridge: a=(-0.5, 0, 1), b=(0.5, 0, 1)
        // Collapsing (a, b) to newPos=(0, 0, 0) removes (a, b, r0/r1)? Wait: triangles are:
        //   (r0, r1, a), (r1, b, a) [wait: shared edge (a,b) has two triangles (a,b,r1?) -> use (r0,r1,a)? No, symmetric:]
        //   Two triangles sharing (a, b): (a, r1_mid?, b) -> use 4 rim verts:
        //     rS=(0,-2,0), rE=(2,0,0), rN=(0,2,0), rW=(-2,0,0)
        //     (a, b, rN), (b, a, rS)  [removed by collapse (a,b)]
        //     (a, rN, rW), (a, rW, rS)  [kept -> become (newPos, rN, rW), (newPos, rW, rS) in z=0]
        //     (b, rS, rE), (b, rE, rN)  [kept -> become (newPos, rS, rE), (newPos, rE, rN) in z=0]
        static (DMesh3 mesh, int a, int b) MakeTentMesh()
        {
            var m = new DMesh3();
            int rS = m.AppendVertex(new Vector3d(0, -2, 0));
            int rE = m.AppendVertex(new Vector3d(2, 0, 0));
            int rN = m.AppendVertex(new Vector3d(0, 2, 0));
            int rW = m.AppendVertex(new Vector3d(-2, 0, 0));
            int a = m.AppendVertex(new Vector3d(-0.5, 0, 1));
            int b = m.AppendVertex(new Vector3d(0.5, 0, 1));
            Assert.True(m.AppendTriangle(a, b, rN) >= 0);
            Assert.True(m.AppendTriangle(b, a, rS) >= 0);
            Assert.True(m.AppendTriangle(a, rN, rW) >= 0);
            Assert.True(m.AppendTriangle(a, rW, rS) >= 0);
            Assert.True(m.AppendTriangle(b, rS, rE) >= 0);
            Assert.True(m.AppendTriangle(b, rE, rN) >= 0);
            return (m, a, b);
        }

        static DMesh3 MakeSingleTriangleMesh(Vector3d p0, Vector3d p1, Vector3d p2)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(p0);
            int v1 = m.AppendVertex(p1);
            int v2 = m.AppendVertex(p2);
            Assert.True(m.AppendTriangle(v0, v1, v2) >= 0);
            return m;
        }

        [Fact]
        public void EachOfTheThreeChecks_RejectsCollapseIndependently()
        {
            Vector3d newPos = new Vector3d(0, 0, 0);

            // --- Case 1: ONLY Check 1 (new triangle touches obstacle) rejects ---
            // Obstacle lies strictly in z <= 0 and touches the interior of new triangle (newPos, rN, rW) in z = 0
            // at (-0.6, 0.6, 0). Old triangles and swept tets lie strictly in z >= 0 (interior z > 0), and no swept
            // side face contains (-0.6, 0.6, 0) (side faces intersect z = 0 only along segments from newPos to rN/rW/rS/rE).
            {
                var (mesh, a, b) = MakeTentMesh();
                DMesh3 obs = MakeSingleTriangleMesh(
                    new Vector3d(-0.6, 0.6, 0),
                    new Vector3d(-0.7, 0.6, -0.2),
                    new Vector3d(-0.6, 0.7, -0.2));
                var tree = new DMeshAABBTree3(obs, true);

                // Verify independently: newTris hits (KeepClearOfSwept=false -> true), swept faces & interior miss!
                var rNewOnly = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = true };
                var rRefNewOnly = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = false };
                Assert.True(rNewOnly.TestCollapse(a, b, a, newPos));
                Assert.True(rRefNewOnly.TestCollapse(a, b, a, newPos));

                // Full single-walk and 3-walk both reject
                var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = true };
                var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rSingle.TestCollapse(a, b, a, newPos));
                Assert.True(rRef.TestCollapse(a, b, a, newPos));

                // Confirm swept faces and swept interior ALONE do NOT hit this obstacle (pure Check 1 isolation)
                var sweptCorners = new List<Vector3d>();
                var sweptFaces = new List<Triangle3d>();
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    sweptCorners.Add(mesh.GetVertex(t.a)); sweptCorners.Add(mesh.GetVertex(t.b));
                    sweptCorners.Add(mesh.GetVertex(t.c)); sweptCorners.Add(newPos);
                }
                foreach (int eid in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    if (ev.a == a || ev.b == a || ev.a == b || ev.b == b)
                        sweptFaces.Add(new Triangle3d(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), newPos));
                }
                Assert.False(Reducer.TrianglesTouch(tree, sweptFaces));
                Assert.False(Reducer.TetrahedraMeet(tree, sweptCorners, new List<Triangle3d>()));
            }

            // --- Case 2: ONLY Check 2 (swept side face touches obstacle) rejects ---
            // Open 2-triangle gable: edge (a, b) with a=(0,0,1), b=(0,1,1), wings at (-2,0.5,0) and (2,0.5,0),
            // collapsing to newPos=(0,0.5,0). Both triangles are removed so newTris is EMPTY (Check 1 == false).
            // Swept volume lies in y >= 0; front gable side face is (a=(0,0,1), (-2,0.5,0), newPos=(0,0.5,0)).
            // Its midpoint is (-2/3, 1/3, 1/3). A triangle lying strictly outside the gable (in the half-space
            // away from b=(0,1,1), touching the gable face at a single point (-2/3, 1/3, 1/3)) triggers ONLY Check 2!
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 1));
                int b = m.AppendVertex(new Vector3d(0, 1, 1));
                int wL = m.AppendVertex(new Vector3d(-2, 0.5, 0));
                int wR = m.AppendVertex(new Vector3d(2, 0.5, 0));
                Assert.True(m.AppendTriangle(a, b, wL) >= 0);
                Assert.True(m.AppendTriangle(b, a, wR) >= 0);
                Vector3d np = new Vector3d(0, 0.5, 0);

                // Point on interior of side face (a, wL, np): (a + wL + np)/3 = (-2/3, 1/3, 1/3).
                // Outward normal of (a, wL, np) away from b=(0,1,1): (wL - a) x (np - a) = (-2, 0.5, -1) x (0, 0.5, -1) = (0, -2, -1).
                // Note dot((0,-2,-1), b - a) = dot((0,-2,-1), (0,1,0)) = -2 < 0 -> (0, -2, -1) points strictly OUTWARD!
                Vector3d touchPt = new Vector3d(-0.5, 0.375, 0.25); // 0.25*a + 0.25*wL + 0.5*np (exact binary!)
                Vector3d out1 = touchPt + new Vector3d(0, -0.5, -0.25);
                Vector3d out2 = touchPt + new Vector3d(-0.25, -0.5, -0.25);
                DMesh3 obs = MakeSingleTriangleMesh(touchPt, out1, out2);
                var tree = new DMeshAABBTree3(obs, true);

                // Check 1 alone is false (KeepClearOfSwept = false)
                var rNoSwept = new ProbeReducer(m) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = true };
                Assert.False(rNoSwept.TestCollapse(a, b, a, np));

                // Check 3 alone is false (no vertex or centroid of obs is strictly inside any swept tet)
                var sweptCorners = new List<Vector3d>();
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    sweptCorners.Add(m.GetVertex(t.a)); sweptCorners.Add(m.GetVertex(t.b));
                    sweptCorners.Add(m.GetVertex(t.c)); sweptCorners.Add(np);
                }
                Assert.False(Reducer.TetrahedraMeet(tree, sweptCorners, new List<Triangle3d>()));

                // Full single-walk and 3-walk both reject via Check 2!
                var rSingle = new ProbeReducer(m) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = true };
                var rRef = new ProbeReducer(m) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rSingle.TestCollapse(a, b, a, np));
                Assert.True(rRef.TestCollapse(a, b, a, np));
            }

            // --- Case 3: ONLY Check 3 (obstacle strictly inside a swept tetrahedron) rejects ---
            // Tiny obstacle triangle strictly inside the swept tet (a, rN, rW, newPos) of MakeTentMesh(),
            // clear of z = 0 (newTris) and clear of all swept side faces!
            {
                var (mesh, a, b) = MakeTentMesh();
                // Tet (a=(-0.5,0,1), rN=(0,2,0), rW=(-2,0,0), newPos=(0,0,0)) has centroid (-0.625, 0.5, 0.25).
                Vector3d c = new Vector3d(-0.625, 0.5, 0.25);
                DMesh3 obs = MakeSingleTriangleMesh(
                    c + new Vector3d(-0.01, -0.01, 0),
                    c + new Vector3d(0.01, -0.01, 0),
                    c + new Vector3d(0, 0.01, 0.01));
                var tree = new DMeshAABBTree3(obs, true);

                // Check 1 alone is false
                var rNoSwept = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = true };
                Assert.False(rNoSwept.TestCollapse(a, b, a, newPos));

                // Check 2 alone is false (swept side faces do not touch the tiny interior obstacle)
                var sweptFaces = new List<Triangle3d>();
                foreach (int eid in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    if (ev.a == a || ev.b == a || ev.a == b || ev.b == b)
                        sweptFaces.Add(new Triangle3d(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), newPos));
                }
                Assert.False(Reducer.TrianglesTouch(tree, sweptFaces));

                // Full single-walk and 3-walk both reject via Check 3!
                var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = true };
                var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rSingle.TestCollapse(a, b, a, newPos));
                Assert.True(rRef.TestCollapse(a, b, a, newPos));
            }
        }

        [Fact]
        public void SingleWalk_VisitsEachObstacleTriangleOnceInsteadOfThreeTimes()
        {
            // Kills any mutant that silently disables KeepClearOfSingleWalk and falls back to 3 walks.
            var (mesh, a, b) = MakeTentMesh();
            // Clear obstacle triangle whose box overlaps the tent's union box so all 3 old walks visit it,
            // while none of the 3 checks hits.
            DMesh3 obs = MakeSingleTriangleMesh(
                new Vector3d(-1.9, 1.9, 0.9),
                new Vector3d(-1.8, 1.9, 0.9),
                new Vector3d(-1.9, 1.8, 0.9));
            var tree = new DMeshAABBTree3(obs, true);

            int visitsSingle = 0, visitsRef = 0;
            tree.TriangleFilterF = (tid) => { visitsSingle++; return true; };
            // Do not assign KeepClearOfSingleWalk explicitly: verifies the shipped default is true (kills M4)
            var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true };
            Assert.True(rSingle.KeepClearOfSingleWalk);
            Assert.False(rSingle.TestCollapse(a, b, a, Vector3d.Zero));

            tree.TriangleFilterF = (tid) => { visitsRef++; return true; };
            var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
            Assert.False(rRef.TestCollapse(a, b, a, Vector3d.Zero));

            Assert.Equal(1, visitsSingle);
            Assert.Equal(3, visitsRef);
        }

        [Fact]
        public void CoplanarAxisPlaneTouch_AndDegenerateObstacle_AreNotCulledAway()
        {
            // Flat patch in z = 0: closed BoxesTouch must still detect touch when min.z == max.z == 0
            // (kills mutant replacing BoxesTouch with open AxisAlignedBox3d.Intersects) AND when obstacle
            // contains a degenerate (collinear) triangle cached across repeated collapses.
            var (mesh, a, b) = MakeTentMesh();
            // Flatten tent into z = 0 so every new triangle has flat box [min.z = 0, max.z = 0]
            mesh.SetVertex(a, new Vector3d(-0.5, 0, 0));
            mesh.SetVertex(b, new Vector3d(0.5, 0, 0));

            // Degenerate (collinear segment) obstacle in z = 0 touching new triangle (newPos, rN, rW)
            DMesh3 obsDeg = MakeSingleTriangleMesh(
                new Vector3d(-0.6, 0.6, 0),
                new Vector3d(-0.5, 0.5, 0),
                new Vector3d(-0.4, 0.4, 0));
            var treeDeg = new DMeshAABBTree3(obsDeg, true);

            var rSingle = new ProbeReducer(mesh) { KeepClearOf = treeDeg, KeepClearOfSwept = true, KeepClearOfSingleWalk = true };
            var rRef = new ProbeReducer(mesh) { KeepClearOf = treeDeg, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
            // Call twice on the same Reducer instance so second call hits the cached obstacleDegCache == 2 path!
            Assert.True(rSingle.TestCollapse(a, b, a, Vector3d.Zero));
            Assert.True(rSingle.TestCollapse(a, b, a, Vector3d.Zero));
            Assert.True(rRef.TestCollapse(a, b, a, Vector3d.Zero));

            // Also verify a non-degenerate coplanar triangle in z = 0 touching only at a boundary point (-1, 1, 0)
            DMesh3 obsFlat = MakeSingleTriangleMesh(
                new Vector3d(-1.0, 1.0, 0),
                new Vector3d(-2.0, 2.0, 0),
                new Vector3d(-1.5, 2.0, 0));
            var treeFlat = new DMeshAABBTree3(obsFlat, true);
            // Reuse rSingle with a DIFFERENT KeepClearOf tree to exercise cache invalidation!
            rSingle.KeepClearOf = treeFlat;
            Assert.True(rSingle.TestCollapse(a, b, a, Vector3d.Zero));
            Assert.True(rSingle.TestCollapse(a, b, a, Vector3d.Zero));
        }

        [Fact]
        public void ObstacleDegCache_InvalidationAndCachedDegeneracy_KillCacheMutants()
        {
            // Small tent with rim at z = +0.5 and collapse target newPos = (0, 0, -0.5):
            // new triangles pierce z = 0 strictly inside |x|, |y| <= 1, far from edges of obsBig (radius >= 5).
            var (tent, a, b) = MakeTentMesh();
            foreach (int vid in tent.VertexIndices()) {
                Vector3d p = tent.GetVertex(vid);
                tent.SetVertex(vid, new Vector3d(p.x * 0.5, p.y * 0.5, p.z + 0.5));
            }
            Vector3d newPos = new Vector3d(0, 0, -0.5);

            // Large non-degenerate triangle in z = 0 pierced strictly in its interior (no boundary edge near tent):
            // if stale degO == true is used, degenerate_case tests only boundary edges and falsely returns false!
            Vector3d big0 = new Vector3d(-10, -10, 0), big1 = new Vector3d(10, -10, 0), big2 = new Vector3d(0, 10, 0);
            // Collinear obstacle at tid = 0 crossing new triangles' z = 0 slice (|x| + |y| = 0.5) (populates cache[0] = 2)
            Vector3d deg0 = new Vector3d(-0.5, 0.5, 0), deg1 = new Vector3d(0, 0, 0), deg2 = new Vector3d(0.5, -0.5, 0);

            // 1. Kill M5a (remove obstacleDegTree != KeepClearOf): swap to different tree with same timestamp & MaxTriangleID
            {
                DMesh3 obsDeg = MakeSingleTriangleMesh(deg0, deg1, deg2);
                DMesh3 obsBig = MakeSingleTriangleMesh(big0, big1, big2);
                Assert.Equal(obsDeg.ShapeTimestamp, obsBig.ShapeTimestamp);
                Assert.Equal(obsDeg.MaxTriangleID, obsBig.MaxTriangleID);
                var treeDeg = new DMeshAABBTree3(obsDeg, true);
                var treeBig = new DMeshAABBTree3(obsBig, true);

                var r = new ProbeReducer(tent) { KeepClearOf = treeDeg, KeepClearOfSwept = false };
                Assert.True(r.TestCollapse(a, b, a, newPos));
                r.KeepClearOf = treeBig;
                Assert.True(r.TestCollapse(a, b, a, newPos));
            }

            // 2. Kill M5b (remove obstacleDegTimestamp != ts): mutate same obstacle mesh in place + rebuild same tree
            {
                DMesh3 obsMut = MakeSingleTriangleMesh(deg0, deg1, deg2);
                var treeMut = new DMeshAABBTree3(obsMut, true);
                var r = new ProbeReducer(tent) { KeepClearOf = treeMut, KeepClearOfSwept = false };
                Assert.True(r.TestCollapse(a, b, a, newPos));

                obsMut.SetVertex(0, big0);
                obsMut.SetVertex(1, big1);
                obsMut.SetVertex(2, big2);
                treeMut.Build();
                Assert.True(r.TestCollapse(a, b, a, newPos));
            }

            // 3. Kill M5c (cache[tid] = (byte)1 instead of 2): single kept tilted new triangle A = ((0,0,0), (0,2,0), (-2,0,1))
            // on plane z = -x/2 (dominant axis z -> XY projection) and collinear obstacle O straddling A's plane
            // (crossing z = -x/2 at y = -0.325 < 0, outside A in 3D) while ending at (-0.5, 0.5, 0.8) inside A's XY projection.
            // True answer = false; stale degO = false falls into coplanar(z-drop) and falsely returns true on 2nd call!
            {
                var tilted = new DMesh3();
                int rN = tilted.AppendVertex(new Vector3d(0, 2, 0));
                int rW = tilted.AppendVertex(new Vector3d(-2, 0, 1));
                int ta = tilted.AppendVertex(new Vector3d(-0.5, 0.5, 1));
                int tb = tilted.AppendVertex(new Vector3d(0.5, 0.5, 1));
                Assert.True(tilted.AppendTriangle(ta, tb, rN) >= 0);
                Assert.True(tilted.AppendTriangle(tb, ta, rW) >= 0);
                Assert.True(tilted.AppendTriangle(ta, rN, rW) >= 0);

                // Exact dyadic (power-of-2) collinear points: q - p == r - q == (-0.25, 0.5, 0.5)
                var skewTri = new Triangle3d(
                    new Vector3d(-0.125, -0.5, 0.0),
                    new Vector3d(-0.375, 0.0, 0.5),
                    new Vector3d(-0.625, 0.5, 1.0));
                Assert.True(ExactTriangleIntersection.IsDegenerate(ref skewTri));
                DMesh3 obsSkew = MakeSingleTriangleMesh(skewTri.V0, skewTri.V1, skewTri.V2);
                var treeSkew = new DMeshAABBTree3(obsSkew, true);

                var r = new ProbeReducer(tilted) { KeepClearOf = treeSkew, KeepClearOfSwept = false };
                var rRef = new ProbeReducer(tilted) { KeepClearOf = treeSkew, KeepClearOfSwept = false, KeepClearOfSingleWalk = false };
                Assert.False(rRef.TestCollapse(ta, tb, ta, Vector3d.Zero));
                Assert.False(r.TestCollapse(ta, tb, ta, Vector3d.Zero)); // populates cache[0] = 2
                Assert.False(r.TestCollapse(ta, tb, ta, Vector3d.Zero)); // reads cache[0] == 2 (kills M5c)
            }
        }

        [Fact]
        public void FlatTetSkip_DegenerateSweptFace_FaceUnionAndResizeOver32_KillRemainingMutants()
        {
            // 1. Kill M8 (remove `if (s == 0) continue;` flat-tet skip):
            // Flat 2-triangle gable in z = 0 collapsing (a, b) to newPos=(0, 0.5, 0): newTris empty, all tets flat.
            // Obstacle in z = 0 strictly inside flat tet AABB [-2, 0] x [0, 1] x [0, 0] yet outside all swept faces.
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0));
                int b = m.AppendVertex(new Vector3d(0, 1, 0));
                int wL = m.AppendVertex(new Vector3d(-2, 0.5, 0));
                int wR = m.AppendVertex(new Vector3d(2, 0.5, 0));
                Assert.True(m.AppendTriangle(a, b, wL) >= 0);
                Assert.True(m.AppendTriangle(b, a, wR) >= 0);
                Vector3d np = new Vector3d(0, 0.5, 0);

                DMesh3 obsClear = MakeSingleTriangleMesh(
                    new Vector3d(-1.8, 0.05, 0),
                    new Vector3d(-1.7, 0.05, 0),
                    new Vector3d(-1.8, 0.10, 0));
                var treeClear = new DMeshAABBTree3(obsClear, true);
                var r = new ProbeReducer(m) { KeepClearOf = treeClear, KeepClearOfSwept = true };
                var rRef = new ProbeReducer(m) { KeepClearOf = treeClear, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.False(rRef.TestCollapse(a, b, a, np));
                Assert.False(r.TestCollapse(a, b, a, np));

                // 2. Kill M15 (remove allUnion.Contain(faceUnion)):
                // Same flat gable (newCount == 0, tetCount == 0, faceCount > 0) against a multi-box obstacle tree (> 4 tris)
                // so NextBox actually executes, with one triangle touching swept face (a, wL, np) at (-0.5, 0.375, 0).
                var obsMulti = new DMesh3();
                int t0 = obsMulti.AppendVertex(new Vector3d(-0.5, 0.375, -0.1));
                int t1 = obsMulti.AppendVertex(new Vector3d(-0.5, 0.375, 0.1));
                int t2 = obsMulti.AppendVertex(new Vector3d(-0.4, 0.375, 0.0));
                obsMulti.AppendTriangle(t0, t1, t2);
                for (int k = 0; k < 10; ++k) {
                    double x = 20.0 + 3.0 * k;
                    int d0 = obsMulti.AppendVertex(new Vector3d(x, 0, 0));
                    int d1 = obsMulti.AppendVertex(new Vector3d(x + 1, 0, 0));
                    int d2 = obsMulti.AppendVertex(new Vector3d(x, 1, 0));
                    obsMulti.AppendTriangle(d0, d1, d2);
                }
                var treeMulti = new DMeshAABBTree3(obsMulti, true);
                var rMulti = new ProbeReducer(m) { KeepClearOf = treeMulti, KeepClearOfSwept = true };
                var rMultiRef = new ProbeReducer(m) { KeepClearOf = treeMulti, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rMultiRef.TestCollapse(a, b, a, np));
                Assert.True(rMulti.TestCollapse(a, b, a, np));
            }

            // 3. Kill M12 (keepFaceDeg[faceCount] = false):
            // Tilted 2-triangle gable where edge (a, b) = ((-1,0,0), (1,2,2)) collapses to midpoint (0,1,1),
            // so swept face f = (a, b, mid) is collinear along (t-1, t, t). Obstacle O in plane y = 1 with x in [0.2, 0.8],
            // z in [0.5, 1.5] straddles f in y, overlaps f's box and YZ projection (projection_axis of degenerate f drops X!),
            // yet misses f in 3D (f hits y = 1 at x = 0).
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(-1, 0, 0));
                int b = m.AppendVertex(new Vector3d(1, 2, 2));
                int wL = m.AppendVertex(new Vector3d(-3, 1, 1));
                Assert.True(m.AppendTriangle(a, b, wL) >= 0);
                Vector3d mid = new Vector3d(0, 1, 1);

                DMesh3 obsMiss = MakeSingleTriangleMesh(
                    new Vector3d(0.2, 1.0, 0.5),
                    new Vector3d(0.8, 1.0, 0.5),
                    new Vector3d(0.5, 1.0, 1.5));
                var treeMiss = new DMeshAABBTree3(obsMiss, true);
                var r = new ProbeReducer(m) { KeepClearOf = treeMiss, KeepClearOfSwept = true };
                var rRef = new ProbeReducer(m) { KeepClearOf = treeMiss, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.False(rRef.TestCollapse(a, b, a, mid));
                Assert.False(r.TestCollapse(a, b, a, mid));
            }

            // 4. Kill M13 (Array.Resize -> new[] losing indices 0..31):
            // High-valence fan (> 36 triangles around a, b) collapsing to z = 0 with obstacle touching triangle index 0.
            {
                const int spokes = 40;
                var fan = new DMesh3();
                int a = fan.AppendVertex(new Vector3d(0, 0, 1));
                int[] rim = new int[spokes];
                for (int k = 0; k < spokes; ++k) {
                    double ang = 2.0 * Math.PI * k / spokes;
                    rim[k] = fan.AppendVertex(new Vector3d(2.0 * Math.Cos(ang), 2.0 * Math.Sin(ang), 0));
                }
                for (int k = 0; k < spokes; ++k)
                    Assert.True(fan.AppendTriangle(a, rim[k], rim[(k + 1) % spokes]) >= 0);

                int b = rim[spokes / 2]; // edge (a, b) has 40 ring tris (> 32), 38 kept newTris (> 32), > 32 non-flat tets, > 40 faces
                Vector3d np = new Vector3d(0, 0, 0);

                // Hit newTri 0 (between rim[0] and rim[1] in z = 0)
                Vector3d pTri0 = (fan.GetVertex(rim[0]) + fan.GetVertex(rim[1]) + np) / 3.0;
                DMesh3 obsNew0 = MakeSingleTriangleMesh(pTri0, pTri0 + new Vector3d(0, 0, -0.2), pTri0 + new Vector3d(0.05, 0, -0.2));
                var rNew0 = new ProbeReducer(fan) { KeepClearOf = new DMeshAABBTree3(obsNew0, true), KeepClearOfSwept = false };
                Assert.True(rNew0.TestCollapse(a, b, a, np));

                // Hit tet 0 strictly inside (a, rim[0], rim[1], np) (clear of z = 0 and clear of swept faces)
                Vector3d cTet0 = (fan.GetVertex(a) + fan.GetVertex(rim[0]) + fan.GetVertex(rim[1]) + np) * 0.25;
                DMesh3 obsTet0 = MakeSingleTriangleMesh(
                    cTet0 + new Vector3d(-0.005, -0.005, 0),
                    cTet0 + new Vector3d(0.005, -0.005, 0),
                    cTet0 + new Vector3d(0, 0.005, 0.005));
                var rTet0 = new ProbeReducer(fan) { KeepClearOf = new DMeshAABBTree3(obsTet0, true), KeepClearOfSwept = true };
                var rTet0Ref = new ProbeReducer(fan) { KeepClearOf = new DMeshAABBTree3(obsTet0, true), KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rTet0Ref.TestCollapse(a, b, a, np));
                Assert.True(rTet0.TestCollapse(a, b, a, np));

                // Hit swept face 0 (a, rim[0], np) strictly above z = 0 (exercises keepFaceBoxes/keepFaceDeg resize > 32)
                Vector3d pFace0 = (fan.GetVertex(a) + fan.GetVertex(rim[0]) + np) / 3.0;
                DMesh3 obsFace0 = MakeSingleTriangleMesh(
                    pFace0 + new Vector3d(0, -0.02, 0),
                    pFace0 + new Vector3d(0, 0.02, 0),
                    pFace0 + new Vector3d(0, 0, 0.02));
                var rFace0 = new ProbeReducer(fan) { KeepClearOf = new DMeshAABBTree3(obsFace0, true), KeepClearOfSwept = true };
                var rFace0Ref = new ProbeReducer(fan) { KeepClearOf = new DMeshAABBTree3(obsFace0, true), KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
                Assert.True(rFace0Ref.TestCollapse(a, b, a, np));
                Assert.True(rFace0.TestCollapse(a, b, a, np));
            }
        }

        [Fact]
        public void ExactTriangleIntersection_PrecomputedDegeneracyOverload_MatchesReference()
        {
            var tris = new[] {
                // Non-degenerate 3D triangles
                new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 2, 0)),
                new Triangle3d(new Vector3d(0.5, 0.5, -1), new Vector3d(0.5, 0.5, 1), new Vector3d(1.5, 0.5, 0)),
                new Triangle3d(new Vector3d(3, 0, 0), new Vector3d(4, 0, 0), new Vector3d(3, 1, 0)),
                new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0)), // vertex touch
                // Collinear (degenerate segment)
                new Triangle3d(new Vector3d(0.2, 0.2, 0), new Vector3d(0.5, 0.5, 0), new Vector3d(0.8, 0.8, 0)),
                new Triangle3d(new Vector3d(0.2, 0.2, 1), new Vector3d(0.5, 0.5, 1), new Vector3d(0.8, 0.8, 1)),
                // Point (degenerate point)
                new Triangle3d(new Vector3d(0.5, 0.5, 0), new Vector3d(0.5, 0.5, 0), new Vector3d(0.5, 0.5, 0)),
                new Triangle3d(new Vector3d(5, 5, 5), new Vector3d(5, 5, 5), new Vector3d(5, 5, 5))
            };
            foreach (double scale in new[] { 1.0, 1e150, 1e-150 }) {
                var scaled = new Triangle3d[tris.Length];
                bool[] deg = new bool[tris.Length];
                for (int i = 0; i < tris.Length; ++i) {
                    scaled[i] = new Triangle3d(tris[i].V0 * scale, tris[i].V1 * scale, tris[i].V2 * scale);
                    deg[i] = ExactTriangleIntersection.IsDegenerate(ref scaled[i]);
                }
                for (int i = 0; i < scaled.Length; ++i) {
                    for (int j = 0; j < scaled.Length; ++j) {
                        Triangle3d a = scaled[i], b = scaled[j];
                        bool expected = ExactTriangleIntersection.Intersects(ref a, ref b);
                        bool actual = ExactTriangleIntersection.Intersects(ref a, deg[i], ref b, deg[j]);
                        Assert.Equal(expected, actual);
                    }
                }
            }
        }

        [Fact]
        public void ToggleBitIdentity_WrapSettings_SerialParallelReuseAndPerTriangleMode()
        {
            DMesh3 obstacle = MakeSphere(0.90, 10, Vector3d.Zero);
            // Append a degenerate triangle near the obstacle surface so visited obstacles include both cache states
            int dv0 = obstacle.AppendVertex(new Vector3d(0.90, 0, 0));
            int dv1 = obstacle.AppendVertex(new Vector3d(0.90, 0.05, 0));
            int dv2 = obstacle.AppendVertex(new Vector3d(0.90, 0.10, 0));
            obstacle.AppendTriangle(dv0, dv1, dv2);
            var clearTree = new DMeshAABBTree3(obstacle, true);
            DMesh3 src = MakeSphere(1.0, 14, Vector3d.Zero);

            foreach (bool swept in new[] { true, false }) {
                foreach (bool unionQuery in new[] { true, false }) {
                    DMesh3 mOn = new DMesh3(src), mOff = new DMesh3(src);
                    var rOn = new Reducer(mOn) {
                        KeepClearOf = clearTree,
                        KeepClearOfSwept = swept,
                        KeepClearOfSingleWalk = true,
                        PreventSelfIntersections = true,
                        SelfIntersectionUnionQuery = unionQuery,
                        AreaWeightedQuadrics = false,
                        MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                        CollapseQualityAgainstWorst = true,
                        EdgeFlipTolerance = 0.5
                    };
                    var rOff = new Reducer(mOff) {
                        KeepClearOf = clearTree,
                        KeepClearOfSwept = swept,
                        KeepClearOfSingleWalk = false,
                        PreventSelfIntersections = true,
                        SelfIntersectionUnionQuery = unionQuery,
                        AreaWeightedQuadrics = false,
                        MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                        CollapseQualityAgainstWorst = true,
                        EdgeFlipTolerance = 0.5
                    };
                    rOn.ReduceToMaxQuadricError(0.002);
                    rOff.ReduceToMaxQuadricError(0.002);

                    Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mOn, true), true));
                    Assert.Equal(ReducerPairedContactsTests.Hash(mOff), ReducerPairedContactsTests.Hash(mOn));
                }
            }

            // PartitionedReduction serial == parallel bit-identity and toggle identity
            Action<Reducer> cfgOn = (r) => {
                r.KeepClearOf = clearTree; r.KeepClearOfSingleWalk = true;
                r.PreventSelfIntersections = true; r.AreaWeightedQuadrics = false;
                r.MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality;
                r.CollapseQualityAgainstWorst = true; r.EdgeFlipTolerance = 0.5;
            };
            Action<Reducer> cfgOff = (r) => {
                r.KeepClearOf = clearTree; r.KeepClearOfSingleWalk = false;
                r.PreventSelfIntersections = true; r.AreaWeightedQuadrics = false;
                r.MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality;
                r.CollapseQualityAgainstWorst = true; r.EdgeFlipTolerance = 0.5;
            };
            DMesh3 pSerial = new PartitionedReduction { Slabs = 4, MaxThreads = 1, Configure = cfgOn }.Reduce(src, 0.002);
            DMesh3 pPar = new PartitionedReduction { Slabs = 4, MaxThreads = 4, Configure = cfgOn }.Reduce(src, 0.002);
            DMesh3 pRef = new PartitionedReduction { Slabs = 4, MaxThreads = 4, Configure = cfgOff }.Reduce(src, 0.002);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pSerial, true));
            Assert.Equal(ReducerPairedContactsTests.Hash(pRef), ReducerPairedContactsTests.Hash(pSerial));
            Assert.Equal(ReducerPairedContactsTests.Hash(pRef), ReducerPairedContactsTests.Hash(pPar));
        }

        [Fact]
        public void SingleWalk_SimilarityInvariance_MatchesReference()
        {
            DMesh3 obstacleBase = MakeSphere(0.88, 8, Vector3d.Zero);
            DMesh3 inputBase = MakeSphere(1.0, 10, Vector3d.Zero);
            double baseMaxErr = 0.002;

            DMesh3 RunOnce(DMesh3 input, DMesh3 obstacle, double maxErr, bool singleWalk)
            {
                DMesh3 m = new DMesh3(input);
                var tree = new DMeshAABBTree3(obstacle, true);
                var r = new Reducer(m) {
                    KeepClearOf = tree,
                    KeepClearOfSingleWalk = singleWalk,
                    PreventSelfIntersections = true,
                    AreaWeightedQuadrics = false,
                    MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                    CollapseQualityAgainstWorst = true,
                    EdgeFlipTolerance = 0.5
                };
                r.ReduceToMaxQuadricError(maxErr);
                return new DMesh3(m, true);
            }

            DMesh3 reference = RunOnce(inputBase, obstacleBase, baseMaxErr, singleWalk: true);
            Assert.Equal(
                ReducerPairedContactsTests.Hash(RunOnce(inputBase, obstacleBase, baseMaxErr, singleWalk: false)),
                ReducerPairedContactsTests.Hash(reference));

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tIn = Invariance.Transformed(inputBase, s);
                DMesh3 tObs = Invariance.Transformed(obstacleBase, s);
                double lenScale = s.ApplyLength(1.0);
                double err = baseMaxErr * lenScale * lenScale;
                DMesh3 tOn = RunOnce(tIn, tObs, err, singleWalk: true);
                DMesh3 tOff = RunOnce(tIn, tObs, err, singleWalk: false);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(tOn, true));
                Assert.Equal(ReducerPairedContactsTests.Hash(tOff), ReducerPairedContactsTests.Hash(tOn));
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(tOn, s);
                    Assert.Equal("", Invariance.Difference(reference, back));
                }
            }
        }

        // Kills M5 (AllUnion omitting newPos): tent vertices lie in z in [0, 1], newPos = (0, 0, -1) lies strictly
        // below both one-ring boxes, and the obstacle sits at z = -0.5 where only the swept region / new triangles meet it.
        [Fact]
        public void SingleWalk_NewPosOutsideOneRingBoxes_StillRejectsObstacle()
        {
            var (mesh, a, b) = MakeTentMesh();
            Vector3d newPos = new Vector3d(0, 0, -1);
            DMesh3 obs = MakeSingleTriangleMesh(
                new Vector3d(-1.2, -1.2, -0.5),
                new Vector3d(1.2, -1.2, -0.5),
                new Vector3d(0.0, 1.2, -0.5));
            var tree = new DMeshAABBTree3(obs, true);

            foreach (bool swept in new[] { true, false }) {
                var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = true };
                var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = false };
                Assert.True(rRef.TestCollapse(a, b, a, newPos), $"ref swept={swept}");
                Assert.True(rSingle.TestCollapse(a, b, a, newPos), $"single swept={swept}");
            }
        }

        // Kills M7 (Check 3 omitting the obstacle centroid, k < 3 instead of k < 4):
        // Single-triangle mesh (a=(1,0,0), b=(0,1,0), w=(0,0,1)) collapsing (a,b) to newPos=(0,0,0) has empty newTris
        // and swept side faces on x=0, y=0, z=0. The obstacle vertices p0=(0.5,0.25,0.25), p1=(0.25,0.5,0.25),
        // p2=(0.25,0.25,0.5) all satisfy x+y+z == 1 exactly (on the old triangle boundary, NOT strictly inside the tet)
        // and stay strictly >= 0.25 away from x=0, y=0, z=0 (no face contact). In IEEE-754 double, (p0+p1+p2)/3 =
        // (1/3, 1/3, 1/3) rounds down by 1/3 ulp per coordinate so its sum is 1 - 2^-54 < 1 (strictly inside the tet).
        [Fact]
        public void SingleWalk_Check3CentroidOnly_RejectsCollapse()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int w = mesh.AppendVertex(new Vector3d(0, 0, 1));
            Assert.True(mesh.AppendTriangle(a, b, w) >= 0);
            Vector3d newPos = Vector3d.Zero;

            DMesh3 obs = MakeSingleTriangleMesh(
                new Vector3d(0.5, 0.25, 0.25),
                new Vector3d(0.25, 0.5, 0.25),
                new Vector3d(0.25, 0.25, 0.5));
            var tree = new DMeshAABBTree3(obs, true);

            // Confirm no vertex is strictly inside the tet, while the floating-point centroid IS strictly inside
            Vector3d va = mesh.GetVertex(a), vb = mesh.GetVertex(b), vw = mesh.GetVertex(w);
            int s = ExactPredicates.Orient3d(va, vb, vw, newPos);
            Assert.NotEqual(0, s);
            Vector3d p0 = obs.GetVertex(0), p1 = obs.GetVertex(1), p2 = obs.GetVertex(2);
            Assert.Equal(0, ExactPredicates.Orient3d(va, vb, vw, p0));
            Assert.Equal(0, ExactPredicates.Orient3d(va, vb, vw, p1));
            Assert.Equal(0, ExactPredicates.Orient3d(va, vb, vw, p2));
            Vector3d centroid = (p0 + p1 + p2) / 3.0;
            Assert.Equal(s, ExactPredicates.Orient3d(va, vb, vw, centroid));

            var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = false };
            var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = true, KeepClearOfSingleWalk = true };
            Assert.True(rRef.TestCollapse(a, b, a, newPos));
            Assert.True(rSingle.TestCollapse(a, b, a, newPos));
        }

        // Kills M18 (new-triangle cull checking NewBoxes[0] instead of NewBoxes[i]):
        // 1. Surgical: on MakeTentMesh (4 new triangles, one per XY quadrant in z=0), test a small obstacle in each
        //    quadrant so at least 3 of the 4 hit newTris[i>0] strictly outside NewBoxes[0].
        // 2. Seeded near-contact randomized toggle-identity checks across multiple perturbed meshes.
        [Fact]
        public void SingleWalk_NewTriangleCullEveryIndex_AndNearContactToggleIdentity()
        {
            var (mesh, a, b) = MakeTentMesh();
            Vector3d newPos = Vector3d.Zero;
            var quadrants = new[] {
                new Vector3d(-0.6,  0.6, 0),
                new Vector3d(-0.6, -0.6, 0),
                new Vector3d( 0.6, -0.6, 0),
                new Vector3d( 0.6,  0.6, 0)
            };
            foreach (Vector3d q in quadrants) {
                DMesh3 obs = MakeSingleTriangleMesh(
                    q,
                    q + new Vector3d(0.05 * Math.Sign(q.x), 0, -0.2),
                    q + new Vector3d(0, 0.05 * Math.Sign(q.y), -0.2));
                var tree = new DMeshAABBTree3(obs, true);
                var rRef = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = false };
                var rSingle = new ProbeReducer(mesh) { KeepClearOf = tree, KeepClearOfSwept = false, KeepClearOfSingleWalk = true };
                Assert.True(rRef.TestCollapse(a, b, a, newPos));
                Assert.True(rSingle.TestCollapse(a, b, a, newPos));
            }

            // Seeded near-contact randomized differential check (single-walk vs 3-walk)
            var rnd = new Random(2450);
            for (int seed = 0; seed < 6; ++seed) {
                DMesh3 obs = MakeSphere(0.95, 8, Vector3d.Zero);
                DMesh3 src = MakeSphere(1.0, 10, Vector3d.Zero);
                foreach (int v in src.VertexIndices()) {
                    Vector3d p = src.GetVertex(v);
                    src.SetVertex(v, p * (1.0 + 0.03 * (rnd.NextDouble() - 0.5)));
                }
                var tree = new DMeshAABBTree3(obs, true);
                foreach (bool swept in new[] { true, false }) {
                    DMesh3 mOn = new DMesh3(src), mOff = new DMesh3(src);
                    var rOn = new Reducer(mOn) {
                        KeepClearOf = tree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = true,
                        PreventSelfIntersections = true, AreaWeightedQuadrics = false,
                        MinCollapseTriangleQuality = 0.05, EdgeFlipTolerance = 0.5
                    };
                    var rOff = new Reducer(mOff) {
                        KeepClearOf = tree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = false,
                        PreventSelfIntersections = true, AreaWeightedQuadrics = false,
                        MinCollapseTriangleQuality = 0.05, EdgeFlipTolerance = 0.5
                    };
                    rOn.ReduceToMaxQuadricError(0.01);
                    rOff.ReduceToMaxQuadricError(0.01);
                    Assert.Equal(ReducerPairedContactsTests.Hash(mOff), ReducerPairedContactsTests.Hash(mOn));
                }
            }
        }
    }
}

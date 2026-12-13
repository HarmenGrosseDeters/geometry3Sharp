using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R58 (RegionOperator/RegionRemesher.BackPropropagate aborted reinsert and MeshTrimLoop.Trim failure after partial edits).
    /// </summary>
    public class PartialEditRollbackTests
    {
        static DMesh3 TwoTrianglePillow(Func<Vector3d, Vector3d> map)
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(map(Vector3d.Zero));
            mesh.AppendVertex(map(Vector3d.AxisX));
            mesh.AppendVertex(map(Vector3d.AxisY));
            int t0 = mesh.AppendTriangle(0, 1, 2);
            int t1 = mesh.AppendTriangle(0, 2, 1);
            Assert.Equal(0, t0);
            Assert.Equal(1, t1);
            return mesh;
        }

        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = n }.Generate().MakeDMesh();

        static DCurve3 CircleXZ(double radius, int count, Func<Vector3d, Vector3d> map)
        {
            var line = new DCurve3 { Closed = true };
            for (int k = 0; k < count; ++k) {
                double a = k * MathUtil.TwoPI / count;
                line.AppendVertex(map(new Vector3d(radius * Math.Cos(a), 0, radius * Math.Sin(a))));
            }
            return line;
        }

        [Fact]
        public void RegionOperator_AbortedReinsert_DoesNotPolluteCurrentBaseTrianglesOrSubToBaseMap()
        {
            DMesh3 mesh = TwoTrianglePillow(p => p);
            var op = new RegionOperator(mesh, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            bool ok = op.BackPropropagate(false);
            Assert.False(ok);
            Assert.Empty(op.CurrentBaseTriangles);
            Assert.DoesNotContain(0, op.CurrentBaseTriangles);
            Assert.Equal(DMesh3.InvalidID, op.ReinsertSubToBaseMapT[0]);
            Assert.True(mesh.IsTriangle(0));

            // A second BackPropropagate must NOT delete unrelated triangle 0.
            Assert.False(op.BackPropropagate(false));
            Assert.True(mesh.IsTriangle(0));
            Assert.Equal(1, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void RegionRemesher_AbortedReinsert_DoesNotPolluteCurrentBaseTriangles()
        {
            DMesh3 mesh = TwoTrianglePillow(p => p);
            var remesh = new RegionRemesher(mesh, new[] { 1 }) { MinTriangleQuality = 0, PreventSelfIntersections = false,
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            bool ok = remesh.BackPropropagate(false);
            Assert.False(ok);
            Assert.Empty(remesh.CurrentBaseTriangles);
            Assert.DoesNotContain(0, remesh.CurrentBaseTriangles);
            Assert.True(mesh.IsTriangle(0));

            Assert.False(remesh.BackPropropagate(false));
            Assert.True(mesh.IsTriangle(0));
            Assert.Equal(1, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        static DMesh3 ThreeTrianglePartialAbortMesh()
        {
            // t0 = (0,1,2) outside region; region = {t2=(3,4,5), t1=(0,2,1)}.
            // On reinsert, submesh tri 0 (t2) inserts cleanly while submesh tri 1 (t1) duplicates t0 and aborts.
            var mesh = new DMesh3();
            mesh.AppendVertex(Vector3d.Zero);
            mesh.AppendVertex(Vector3d.AxisX);
            mesh.AppendVertex(Vector3d.AxisY);
            mesh.AppendVertex(new Vector3d(2, 0, 0));
            mesh.AppendVertex(new Vector3d(3, 0, 0));
            mesh.AppendVertex(new Vector3d(2, 1, 0));
            int t0 = mesh.AppendTriangle(0, 1, 2);
            int t1 = mesh.AppendTriangle(0, 2, 1);
            int t2 = mesh.AppendTriangle(3, 4, 5);
            Assert.Equal(0, t0);
            Assert.Equal(1, t1);
            Assert.Equal(2, t2);
            return mesh;
        }

        [Fact]
        public void RegionOperatorAndRemesher_PartialReinsertAbort_TrackOnlyInsertedTriangles()
        {
            // Kills replacing the !bOK filter loop with Array.Empty<int>() in both RegionOperator and RegionRemesher.
            DMesh3 mOp = ThreeTrianglePartialAbortMesh();
            var op = new RegionOperator(mOp, new[] { 2, 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(op.BackPropropagate(false));
            Assert.Single(op.CurrentBaseTriangles);
            int insertedOp = op.CurrentBaseTriangles[0];
            Assert.NotEqual(0, insertedOp);
            Assert.True(mOp.IsTriangle(0));
            Assert.True(mOp.IsTriangle(insertedOp));
            Assert.Equal(insertedOp, op.ReinsertSubToBaseMapT[0]);
            Assert.Equal(DMesh3.InvalidID, op.ReinsertSubToBaseMapT[1]);
            // Second BackPropropagate removes insertedOp and re-attempts cleanly without deleting triangle 0.
            Assert.False(op.BackPropropagate(false));
            Assert.True(mOp.IsTriangle(0));
            Assert.Equal(2, mOp.TriangleCount);
            Assert.True(mOp.CheckValidity(false, FailMode.ReturnOnly));

            DMesh3 mRem = ThreeTrianglePartialAbortMesh();
            var remesh = new RegionRemesher(mRem, new[] { 2, 1 }) { MinTriangleQuality = 0, PreventSelfIntersections = false,
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(remesh.BackPropropagate(false));
            Assert.Single(remesh.CurrentBaseTriangles);
            int insertedRem = remesh.CurrentBaseTriangles[0];
            Assert.NotEqual(0, insertedRem);
            Assert.True(mRem.IsTriangle(0));
            Assert.True(mRem.IsTriangle(insertedRem));
            Assert.False(remesh.BackPropropagate(false));
            Assert.True(mRem.IsTriangle(0));
            Assert.Equal(2, mRem.TriangleCount);
            Assert.True(mRem.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void MeshTrimLoop_OpenMeshAndEmptyRemainderFailure_LeaveMeshBitIdentical()
        {
            // 1. Open grid: cutting an interior circle produces 2 boundary loops -> Trim returns false and leaves Mesh untouched.
            DMesh3 grid = Grid(9);
            DMesh3 snapshot = new DMesh3(grid);
            DCurve3 loop = CircleXZ(0.2, 16, p => p);

            var trim = new MeshTrimLoop(grid, loop, Vector3d.Zero);
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snapshot, grid));
            Assert.Equal(snapshot.TriangleCount, grid.TriangleCount);
            Assert.Equal(snapshot.VertexCount, grid.VertexCount);
            Assert.True(grid.CheckValidity(false, FailMode.ReturnOnly));
            // Repeated Trim() on the same instance after failure also returns false and keeps Mesh bit-identical.
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snapshot, grid));

            // 2. Empty remainder (loops.Count == 0): tiny collapsed trim curve does not enclose a cap, so flood fill
            //    selects the whole closed sphere. Master deleted all triangles and threw ArgumentOutOfRangeException;
            //    now Trim returns false and leaves the sphere bit-identical (kills reverting loops.Count != 1 / == 1).
            DMesh3 emptySphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 emptySnap = new DMesh3(emptySphere);
            var tinyLoop = new DCurve3(new[] {
                new Vector3d(0, 1.0, 0),
                new Vector3d(1e-4, 1.0, 0),
                new Vector3d(0, 1.0, 1e-4)
            }, true);
            var emptyTrim = new MeshTrimLoop(emptySphere, tinyLoop, new Vector3d(0, -1.0, 0));
            Assert.False(emptyTrim.Trim());
            Assert.Equal("", Invariance.Difference(emptySnap, emptySphere));
            Assert.Equal(emptySnap.TriangleCount, emptySphere.TriangleCount);
            Assert.True(emptySphere.CheckValidity(false, FailMode.ReturnOnly));

            // 3. Closed sphere with a valid trim still succeeds and yields a valid single-loop open mesh.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 12 }.Generate().MakeDMesh();
            double y0 = 0.5, ring = Math.Sqrt(0.75);
            var pts = new List<Vector3d>();
            for (int k = 0; k < 32; ++k) {
                double a = k * MathUtil.TwoPI / 32;
                pts.Add(new Vector3d(ring * Math.Cos(a), y0, ring * Math.Sin(a)));
            }
            var sphereTrim = new MeshTrimLoop(sphere, new DCurve3(pts, true), new Vector3d(0, 1.0, 0));
            Assert.True(sphereTrim.Trim());
            Assert.True(sphere.CheckValidity(false, FailMode.ReturnOnly));
            var loops = new MeshBoundaryLoops(sphere);
            Assert.True(loops.Compute());
            Assert.Equal(1, loops.Count);
            foreach (int v in sphere.VertexIndices())
                Assert.True(sphere.GetVertex(v).IsFinite);

            // 4. Two-component closed mesh (large sphere + small sphere): exercises the fallback probe path
            //    (readonly single-component check returns false). Trimming the smaller sphere leaves the larger
            //    closed sphere as LargestByCount (0 loops) -> returns false leaving both spheres bit-identical.
            DMesh3 twoSpheres = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 smallSphere = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(smallSphere, new Vector3d(5, 0, 0));
            MeshEditor.Append(twoSpheres, smallSphere);
            DMesh3 twoSnap = new DMesh3(twoSpheres);
            var smallLoopPts = new List<Vector3d>();
            double sy0 = 0.25, sring = Math.Sqrt(0.25 - sy0 * sy0);
            for (int k = 0; k < 16; ++k) {
                double a = k * MathUtil.TwoPI / 16;
                smallLoopPts.Add(new Vector3d(5.0 + sring * Math.Cos(a), sy0, sring * Math.Sin(a)));
            }
            var smallTrim = new MeshTrimLoop(twoSpheres, new DCurve3(smallLoopPts, true), new Vector3d(5.0, 0.5, 0));
            Assert.False(smallTrim.Trim());
            Assert.Equal("", Invariance.Difference(twoSnap, twoSpheres));
            Assert.Equal(twoSnap.TriangleCount, twoSpheres.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_AbortedBackPropropagateAndFailedTrim_KeepMeshIntact(string name)
        {
            Similarity s = Similarity.ByName(name);

            // RegionOperator aborted reinsert
            DMesh3 pillow = TwoTrianglePillow(s.Apply);
            var op = new RegionOperator(pillow, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(op.BackPropropagate(false));
            Assert.Empty(op.CurrentBaseTriangles);
            Assert.True(pillow.IsTriangle(0));

            // RegionRemesher aborted reinsert
            DMesh3 pillowR = TwoTrianglePillow(s.Apply);
            var remesh = new RegionRemesher(pillowR, new[] { 1 }) { MinTriangleQuality = 0, PreventSelfIntersections = false,
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(remesh.BackPropropagate(false));
            Assert.Empty(remesh.CurrentBaseTriangles);
            Assert.True(pillowR.IsTriangle(0));

            // MeshTrimLoop failed open-grid trim leaves mesh bit-identical
            DMesh3 grid = Invariance.Transformed(Grid(9), s);
            DMesh3 snap = new DMesh3(grid);
            DCurve3 loop = CircleXZ(0.2, 16, s.Apply);
            var trim = new MeshTrimLoop(grid, loop, s.Apply(Vector3d.Zero));
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snap, grid));
            Assert.True(grid.CheckValidity(false, FailMode.ReturnOnly));
        }

        static DMesh3 BuildTorus(double R, double r, int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i) {
                double u = i * MathUtil.TwoPI / nu;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nv; ++j) {
                    double v = j * MathUtil.TwoPI / nv;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    double rad = R + r * cv;
                    mesh.AppendVertex(new Vector3d(rad * cu, r * sv, rad * su));
                }
            }
            for (int i = 0; i < nu; ++i) {
                int i1 = (i + 1) % nu;
                for (int j = 0; j < nv; ++j) {
                    int j1 = (j + 1) % nv;
                    int a = i * nv + j;
                    int b = i1 * nv + j;
                    int c = i1 * nv + j1;
                    int d = i * nv + j1;
                    mesh.AppendTriangle(a, c, b);
                    mesh.AppendTriangle(a, d, c);
                }
            }
            return mesh;
        }

        static DCurve3 CircleXZAtY(double y, double radius, int count)
        {
            var pts = new List<Vector3d>(count);
            for (int k = 0; k < count; ++k) {
                double a = k * MathUtil.TwoPI / count;
                pts.Add(new Vector3d(radius * Math.Cos(a), y, radius * Math.Sin(a)));
            }
            return new DCurve3(pts, true);
        }

        static DMesh3 PinchTwoVerticesOnSphere(DMesh3 src, int keepV, int mergeV)
        {
            var dst = new DMesh3();
            int[] map = new int[src.MaxVertexID];
            for (int i = 0; i < map.Length; ++i) map[i] = DMesh3.InvalidID;
            foreach (int vid in src.VertexIndices()) {
                if (vid == mergeV) continue;
                map[vid] = dst.AppendVertex(src.GetVertex(vid));
            }
            map[mergeV] = map[keepV];
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int a = map[t.a], b = map[t.b], c = map[t.c];
                Assert.True(dst.AppendTriangle(a, b, c) >= 0);
            }
            return dst;
        }

        [Fact]
        public void MeshTrimLoop_ClosedPinchBowtieMesh_MatchesFallbackAndKillsSkipBowtie()
        {
            // N1 Part A: Single edge-connected closed sphere with two non-adjacent lower-hemisphere vertices welded
            // into one bowtie pinch vertex. Trimming the north cap far from the pinch: fallback runs RemoveAllBowtieVertices
            // (opening a second hole at the pinch -> loops.Count == 2 -> returns false, leaving mesh unchanged).
            // Kills skipping the IsBowtieVertex check in try_verify_single_trim_loop_readonly (which would accept the
            // fast path, skip RemoveAllBowtieVertices, return true, and mutate the mesh).
            DMesh3 baseSphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            int keepV = baseSphere.VertexIndices().OrderBy(v => baseSphere.GetVertex(v).DistanceSquared(new Vector3d(-0.6, -0.7, 0))).First();
            int mergeV = baseSphere.VertexIndices().OrderBy(v => baseSphere.GetVertex(v).DistanceSquared(new Vector3d(0.6, -0.7, 0))).First();
            DMesh3 pinched = PinchTwoVerticesOnSphere(baseSphere, keepV, mergeV);
            Assert.True(pinched.IsClosed());
            Assert.Contains(pinched.VertexIndices(), v => pinched.IsBowtieVertex(v));
            DMesh3 pinchedSnap = new DMesh3(pinched);

            double y0 = 0.5, ring = Math.Sqrt(1.0 - y0 * y0);
            DCurve3 northCapCurve = CircleXZAtY(y0, ring, 32);
            var pinchedTrim = new MeshTrimLoop(pinched, northCapCurve, new Vector3d(0, 1.0, 0));
            Assert.False(pinchedTrim.Trim());
            Assert.Equal("", Invariance.Difference(pinchedSnap, pinched));

            // N1 Part B: Two spheres sharing one pinch vertex at (0, -1, 0); trim north cap of the larger sphere
            // far from the pinch and verify result matches master's fallback path bit-for-bit.
            DMesh3 sphereA = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 sphereB = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphereB, new Vector3d(0, -2.0, 0));
            int poleA = sphereA.VertexIndices().OrderBy(v => sphereA.GetVertex(v).DistanceSquared(new Vector3d(0, -1, 0))).First();
            int poleB = sphereB.VertexIndices().OrderBy(v => sphereB.GetVertex(v).DistanceSquared(new Vector3d(0, -1, 0))).First();
            var twoPinched = new DMesh3(sphereA);
            int[] mapB = new int[sphereB.MaxVertexID];
            for (int i = 0; i < mapB.Length; ++i) mapB[i] = DMesh3.InvalidID;
            foreach (int vid in sphereB.VertexIndices())
                mapB[vid] = (vid == poleB) ? poleA : twoPinched.AppendVertex(sphereB.GetVertex(vid));
            foreach (int tid in sphereB.TriangleIndices()) {
                Index3i t = sphereB.GetTriangle(tid);
                Assert.True(twoPinched.AppendTriangle(mapB[t.a], mapB[t.b], mapB[t.c]) >= 0);
            }
            Assert.True(twoPinched.IsClosed());
            Assert.True(twoPinched.IsBowtieVertex(poleA));

            // Run MeshTrimLoop on twoPinched and compare bit-for-bit against the explicit fallback path
            // (RemoveTriangles + MeshConnectedComponents + RemoveAllBowtieVertices + MeshBoundaryLoops + remesh).
            DMesh3 mPr = new DMesh3(twoPinched);
            var spPr = new DMeshAABBTree3(new DMesh3(twoPinched, false, MeshComponents.None));
            spPr.Build();
            Assert.True(new MeshTrimLoop(mPr, northCapCurve, new Vector3d(0, 1.0, 0), spPr).Trim());
            Assert.True(mPr.CheckValidity(false, FailMode.ReturnOnly));
            Assert.False(mPr.VertexIndices().Any(v => mPr.IsBowtieVertex(v)));
            var prLoops = new MeshBoundaryLoops(mPr);
            Assert.True(prLoops.Compute());
            Assert.Equal(1, prLoops.Count);

            DMesh3 mFb = new DMesh3(twoPinched);
            var spFb = new DMeshAABBTree3(new DMesh3(twoPinched, false, MeshComponents.None));
            spFb.Build();
            int fbSeed = spFb.FindNearestTriangle(new Vector3d(0, 1.0, 0));
            MeshFaceSelection fbSel = new MeshFacesFromLoop(mFb, northCapCurve, spFb, fbSeed).ToSelection();
            fbSel.LocalOptimize(true, true);
            var fbEditor = new MeshEditor(mFb);
            fbEditor.RemoveTriangles(fbSel, true);
            var fbComps = new MeshConnectedComponents(mFb);
            fbComps.FindConnectedT();
            int keepComp = fbComps.LargestByCount;
            for (int ci = 0; ci < fbComps.Count; ++ci)
                if (ci != keepComp)
                    fbEditor.RemoveTriangles(fbComps[ci].Indices, true);
            fbEditor.RemoveAllBowtieVertices(true);
            var fbLoops = new MeshBoundaryLoops(mFb);
            Assert.True(fbLoops.Compute());
            Assert.Equal(1, fbLoops.Count);
            int[] fbLoopV = fbLoops[0].Vertices;
            var fbBorder = new MeshFaceSelection(mFb);
            fbBorder.SelectVertexOneRings(fbLoopV);
            fbBorder.ExpandToOneRingNeighbours(2);
            var fbRemesh = new RegionRemesher(mFb, fbBorder.ToArray()) { MinTriangleQuality = 0, PreventSelfIntersections = false };
            fbRemesh.Region.MapVerticesToSubmesh(fbLoopV);
            MeshQueries.EdgeLengthStatsFromEdges(mFb, fbLoops[0].Edges, out _, out _, out double fbAvge);
            var fbMeshTarget = new MeshProjectionTarget(spFb.Mesh, spFb);
            fbRemesh.SetProjectionTarget(fbMeshTarget);
            fbRemesh.SetTargetEdgeLength(fbAvge);
            fbRemesh.SmoothSpeedT = 1.0;
            var fbMulti = new SequentialProjectionTarget(new DCurveProjectionTarget(new DCurve3(northCapCurve)), fbMeshTarget);
            MeshConstraintUtil.ConstrainVtxLoopTo(fbRemesh, fbLoopV, fbMulti, 3);
            for (int ri = 0; ri < 20; ++ri)
                fbRemesh.BasicRemeshPass();
            fbRemesh.BackPropropagate();

            Assert.Equal("", Invariance.Difference(mFb, mPr));
            foreach (int v in mPr.VertexIndices())
                Assert.True(mPr.GetVertex(v).IsFinite);
        }

        [Fact]
        public void MeshTrimLoop_TorusMeridianBelt_ReturnsFalseLeavingTorusIntactAndKillsSkipWalk()
        {
            // N2 (public API): Closed genus-1 torus trimmed by a meridian ring with a small enclosed lobe; seed_tri is
            // inside the lobe so FloodFill stays bounded, making selection = meridian belt + lobe.
            // Kept complement is 1 connected cylinder (visitedCount == keptCount), with 2 disjoint frontier cycles.
            // Trim must return false leaving the torus bit-identical; kills skipping the walk check in Trim().
            DMesh3 torus = BuildTorus(2.0, 0.7, 48, 32);
            Assert.True(torus.IsClosed());
            DMesh3 torusSnap = new DMesh3(torus);
            Vector3d TorusPt(double u, double v) {
                double rad = 2.0 + 0.7 * Math.Cos(v);
                return new Vector3d(rad * Math.Cos(u), 0.7 * Math.Sin(v), rad * Math.Sin(u));
            }
            var beltPts = new List<Vector3d>();
            for (int k = 0; k < 32; ++k)
                beltPts.Add(TorusPt(0.0, k * MathUtil.TwoPI / 32));
            for (int k = 1; k <= 8; ++k)
                beltPts.Add(TorusPt(0.45 * k / 8.0, 0.0));
            for (int k = 1; k <= 8; ++k)
                beltPts.Add(TorusPt(0.45, 0.9 * k / 8.0));
            for (int k = 1; k <= 8; ++k)
                beltPts.Add(TorusPt(0.45 * (1.0 - k / 8.0), 0.9));
            var beltCurve = new DCurve3(beltPts, true);
            var torusSpatial = new DMeshAABBTree3(new DMesh3(torus, false, MeshComponents.None));
            torusSpatial.Build();
            int lobeSeed = torusSpatial.FindNearestTriangle(TorusPt(0.22, 0.45));

            // Self-verify precondition on a scratch copy: 1 connected kept component and 2 disjoint boundary loops.
            DMesh3 scratch = new DMesh3(torus);
            MeshFaceSelection beltSel = new MeshFacesFromLoop(scratch, beltCurve, torusSpatial, lobeSeed).ToSelection();
            beltSel.LocalOptimize(true, true);
            Assert.True(beltSel.Count > 0 && beltSel.Count < scratch.TriangleCount);
            new MeshEditor(scratch).RemoveTriangles(beltSel, true);
            var comps = new MeshConnectedComponents(scratch);
            comps.FindConnectedT();
            Assert.Equal(1, comps.Count);
            var bdry = new MeshBoundaryLoops(scratch);
            Assert.True(bdry.Compute());
            Assert.Equal(2, bdry.Count);

            var torusTrim = new MeshTrimLoop(torus, beltCurve, lobeSeed, torusSpatial);
            Assert.False(torusTrim.Trim());
            Assert.Equal("", Invariance.Difference(torusSnap, torus));
        }

        [Fact]
        public void MeshTrimLoop_TorusDiscPatch_SucceedsWithSingleValidLoop()
        {
            // O2 (public API): Positive genus > 0 case — trimming a disc patch on the outer wall of a closed torus
            // produces a valid single-loop open mesh with finite vertices.
            DMesh3 torus = BuildTorus(2.0, 0.7, 48, 32);
            Assert.True(torus.IsClosed());
            var discPts = new List<Vector3d>();
            for (int k = 0; k < 32; ++k) {
                double a = k * MathUtil.TwoPI / 32;
                double u = 0.25 * Math.Cos(a);
                double v = 0.7 * Math.Sin(a);
                double rad = 2.0 + 0.7 * Math.Cos(v);
                discPts.Add(new Vector3d(rad * Math.Cos(u), 0.7 * Math.Sin(v), rad * Math.Sin(u)));
            }
            var discCurve = new DCurve3(discPts, true);
            var torusSpatial = new DMeshAABBTree3(new DMesh3(torus, false, MeshComponents.None));
            torusSpatial.Build();
            int seedTri = torusSpatial.FindNearestTriangle(new Vector3d(2.7, 0.0, 0.0));

            var trim = new MeshTrimLoop(torus, discCurve, seedTri, torusSpatial);
            Assert.True(trim.Trim());
            Assert.True(torus.CheckValidity(false, FailMode.ReturnOnly));
            var loops = new MeshBoundaryLoops(torus);
            Assert.True(loops.Compute());
            Assert.Equal(1, loops.Count);
            foreach (int v in torus.VertexIndices())
                Assert.True(torus.GetVertex(v).IsFinite);
        }
    }
}

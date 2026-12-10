using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the fast flagged-inverted component evaluator and short-circuiting in
    /// MeshRoundingRepair.remove_tiny_components (#2427): skipping the duplicate #1216 flagged_inverted
    /// pass when flaggedRemove is empty, sharing container BVH/winding trees across subsets when
    /// non-empty, KeepWhenEmptied triangle-count guard and oldFlagged reuse, and bounds_without.
    /// </summary>
    public class SafeRoundingFlaggedInvertedTests
    {
        static string MeshHash(DMesh3 m)
        {
            var sb = new StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                sb.Append(v).Append(':').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',')
                  .Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                sb.Append(t).Append(':').Append(q.a).Append(',').Append(q.b).Append(',').Append(q.c).Append(';');
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(Encoding.UTF8.GetBytes(sb.ToString()))).Replace("-", "");
        }

        static void AddNeedle(DMesh3 m)
        {
            int eid = -1;
            foreach (int e in m.EdgeIndices()) {
                eid = e;
                break;
            }
            Assert.True(eid >= 0);
            Index2i ev = m.GetEdgeV(eid);
            Vector3d p = m.GetVertex(ev.a), q = m.GetVertex(ev.b);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(eid, out DMesh3.EdgeSplitInfo info));
            m.SetVertex(info.vNew, p + 3e-10 * (q - p).Normalized);
        }

        static DMesh3 ClosedBox(Vector3d min, Vector3d max, bool inverted = false)
        {
            var m = new DMesh3();
            int[] v = {
                m.AppendVertex(new Vector3d(min.x, min.y, min.z)),
                m.AppendVertex(new Vector3d(max.x, min.y, min.z)),
                m.AppendVertex(new Vector3d(max.x, max.y, min.z)),
                m.AppendVertex(new Vector3d(min.x, max.y, min.z)),
                m.AppendVertex(new Vector3d(min.x, min.y, max.z)),
                m.AppendVertex(new Vector3d(max.x, min.y, max.z)),
                m.AppendVertex(new Vector3d(max.x, max.y, max.z)),
                m.AppendVertex(new Vector3d(min.x, max.y, max.z)),
            };
            int[,] tris = {
                {0, 2, 1}, {0, 3, 2},
                {4, 5, 6}, {4, 6, 7},
                {0, 1, 5}, {0, 5, 4},
                {1, 2, 6}, {1, 6, 5},
                {2, 3, 7}, {2, 7, 6},
                {3, 0, 4}, {3, 4, 7},
            };
            for (int i = 0; i < 12; ++i) {
                if (inverted)
                    m.AppendTriangle(v[tris[i, 0]], v[tris[i, 2]], v[tris[i, 1]]);
                else
                    m.AppendTriangle(v[tris[i, 0]], v[tris[i, 1]], v[tris[i, 2]]);
            }
            return m;
        }

        static (DMesh3 mesh, MeshRoundingRepair repair, bool clean) RunRepair(
            DMesh3 input,
            bool disableFast,
            bool check = false,
            Action<MeshRoundingRepair> configure = null)
        {
            bool prevDisable = MeshRoundingRepair.DisableFastFlaggedInvertedOnThisThread;
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.DisableFastFlaggedInvertedOnThisThread = disableFast;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var m = new DMesh3(input);
                var r = new MeshRoundingRepair(m);
                configure?.Invoke(r);
                bool clean = r.Apply();
                return (m, r, clean);
            } finally {
                MeshRoundingRepair.DisableFastFlaggedInvertedOnThisThread = prevDisable;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        static void AssertBitIdentical(
            (DMesh3 mesh, MeshRoundingRepair repair, bool clean) reference,
            (DMesh3 mesh, MeshRoundingRepair repair, bool clean) fast)
        {
            Assert.Equal(reference.clean, fast.clean);
            Assert.Equal(reference.repair.IsClean, fast.repair.IsClean);
            Assert.Equal(reference.repair.RemovedComponents, fast.repair.RemovedComponents);
            Assert.Equal(reference.repair.RemovedTriangles, fast.repair.RemovedTriangles);
            Assert.Equal(reference.repair.RemovedResolvable, fast.repair.RemovedResolvable);
            Assert.Equal(reference.repair.KeptWhenEmptied, fast.repair.KeptWhenEmptied);
            Assert.Equal(reference.repair.ScaleDisparity, fast.repair.ScaleDisparity);
            Assert.Equal(MeshHash(reference.mesh), MeshHash(fast.mesh));
        }

        // Unit sphere with needles + enclosed tiny inside-out cavity + tiny edited kept solid (#1216 -> same == false)
        static DMesh3 SphereWithCavityAndEditedKeptSliver(DMesh3 extra = null)
        {
            DMesh3 cavity = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(0.1, 0.05, 0), true);
            DMesh3 input = SafeRoundingInsideOutResidueTests.SphereWithNeedlesAndResidue(cavity);
            DMesh3 editedKept = SafeRoundingInsideOutResidueTests.Bipyramid(17, 5e-5, 5e-5, new Vector3d(3, 0, 0), false);
            AddNeedle(editedKept);
            new MeshEditor(input).AppendMesh(editedKept);
            if (extra != null)
                new MeshEditor(input).AppendMesh(extra);
            return input;
        }

        [Fact]
        public void ShortCircuitSkip_EnclosedCavityAndEditedKeptSliver_SkipsBefore1216AndMatchesReference()
        {
            DMesh3 input = SphereWithCavityAndEditedKeptSliver();
            var reference = RunRepair(input, disableFast: true);
            var fast = RunRepair(input, disableFast: false, check: true);

            Assert.Equal(1, fast.repair.FastFlaggedInvertedCalls);
            Assert.Equal(0, fast.repair.RemovedComponents);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fast.mesh));
            Assert.True(fast.mesh.IsClosed());
            Assert.True(fast.mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(fast.mesh));
            AssertBitIdentical(reference, fast);
        }

        [Fact]
        public void TwoSubsetCheck_UnenclosedResidueAndEditedKeptSliver_UsesSharedTreeAndMatchesReference()
        {
            DMesh3 residue = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(5, 0, 0), true);
            DMesh3 input = SphereWithCavityAndEditedKeptSliver(residue);
            var reference = RunRepair(input, disableFast: true);
            var fast = RunRepair(input, disableFast: false, check: true);

            Assert.Equal(2, fast.repair.FastFlaggedInvertedCalls);
            Assert.Equal(1, fast.repair.RemovedComponents);
            Assert.Equal(34, fast.repair.RemovedTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fast.mesh));
            Assert.True(fast.mesh.IsClosed());
            Assert.True(fast.mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(fast.mesh));
            AssertBitIdentical(reference, fast);
        }

        /// <summary>
        /// Depth-2 nesting: an outer sphere encloses an edited tiny kept shell (#1216: in before1216, not in remove),
        /// which encloses an untouched tiny inside-out shell. Without remove, depth is 2 (even -> flagged); without
        /// before1216, depth is 1 (odd -> cavity -> not flagged). Therefore it must stay; kills a mutant that skips the before1216 check.
        /// </summary>
        [Fact]
        public void TwoSubsetCheck_Depth2InsideBefore1216OnlyShell_StaysAndMatchesReference()
        {
            DMesh3 middleKept = SafeRoundingInsideOutResidueTests.Bipyramid(17, 5e-5, 5e-5, new Vector3d(0.2, 0.2, 0), false);
            AddNeedle(middleKept);
            DMesh3 innerInv = SafeRoundingInsideOutResidueTests.Bipyramid(17, 3e-5, 1e-9, new Vector3d(0.2, 0.2, 0), true);
            new MeshEditor(middleKept).AppendMesh(innerInv);
            DMesh3 input = SafeRoundingInsideOutResidueTests.SphereWithNeedlesAndResidue(middleKept);

            var reference = RunRepair(input, disableFast: true);
            var fast = RunRepair(input, disableFast: false, check: true);

            Assert.Equal(0, reference.repair.RemovedComponents);
            Assert.Equal(0, fast.repair.RemovedComponents);
            Assert.Equal(2, fast.repair.FastFlaggedInvertedCalls);
            Assert.Equal("inside-out components", MeshRobustRepair.NotCleanReason(fast.mesh));
            Assert.True(fast.mesh.IsClosed());
            AssertBitIdentical(reference, fast);
        }

        [Fact]
        public void KeepWhenEmptied_BelowTotalTriangles_SkipsExtraCallAndMatchesReference()
        {
            DMesh3 input = SphereWithCavityAndEditedKeptSliver();
            var reference = RunRepair(input, disableFast: true, configure: r => r.KeepWhenEmptied = true);
            var fast = RunRepair(input, disableFast: false, check: true, configure: r => r.KeepWhenEmptied = true);

            Assert.Equal(1, fast.repair.FastFlaggedInvertedCalls);
            Assert.Equal(0, fast.repair.KeptWhenEmptied);
            AssertBitIdentical(reference, fast);
        }

        static void AddThinBoxCornerNeedle(DMesh3 box, double eps = 1e-10)
        {
            // Pick a long horizontal edge on the z=0 face so splitting near an endpoint creates a degenerate wall triangle (area ~ 0.5*eps*zMax)
            int eid = -1;
            foreach (int e in box.EdgeIndices()) {
                Index2i ev = box.GetEdgeV(e);
                Vector3d a = box.GetVertex(ev.a), b = box.GetVertex(ev.b);
                if (a.z == 0 && b.z == 0 && (a.x == b.x || a.y == b.y) && (a - b).Length > 0.5) {
                    eid = e;
                    break;
                }
            }
            Assert.True(eid >= 0);
            Index2i eVerts = box.GetEdgeV(eid);
            Vector3d p = box.GetVertex(eVerts.a), q = box.GetVertex(eVerts.b);
            Assert.Equal(MeshResult.Ok, box.SplitEdge(eid, out DMesh3.EdgeSplitInfo info));
            box.SetVertex(info.vNew, p + eps * (q - p).Normalized);
        }

        [Fact]
        public void KeepWhenEmptied_AllBefore1216AndInverted_EmptiedCaseAndReuseCaseMatchReference()
        {
            // Case 1: thin edited kept solid (diag 2*sqrt(2) => 1e4*sizeArea = 8e-8, thickness 1e-10 => in before1216)
            // + unenclosed tiny inverted residue (area ~ 1.6e-8 < 8e-8, tri area ~ 4.6e-10 > areaEps) -> all kept by KeepWhenEmptied
            DMesh3 allEmptied = ClosedBox(Vector3d.Zero, new Vector3d(2, 2, 1e-10));
            AddThinBoxCornerNeedle(allEmptied);
            new MeshEditor(allEmptied).AppendMesh(SafeRoundingInsideOutResidueTests.Bipyramid(17, 5e-5, 1e-8, new Vector3d(3, 0, 0), true));

            var refAll = RunRepair(allEmptied, disableFast: true, configure: r => r.KeepWhenEmptied = true);
            var fastAll = RunRepair(allEmptied, disableFast: false, check: true, configure: r => r.KeepWhenEmptied = true);
            Assert.True(fastAll.repair.KeptWhenEmptied > 0);
            Assert.Equal(0, fastAll.repair.RemovedComponents);
            Assert.Equal(1, fastAll.repair.FastFlaggedInvertedCalls);
            AssertBitIdentical(refAll, fastAll);

            // Case 2: outer inverted tiny shell (area ~ 2.2e-8 < 8e-8) encloses inner inverted tiny shell (depth 1 -> inner stays),
            // plus thin edited kept solid -> before1216Tris + invertedTris == Mesh.TriangleCount triggers KeepWhenEmptied,
            // oldFlagged misses inner cavity so triangles < Mesh.TriangleCount and the inverted block reuses oldFlaggedComputed.
            DMesh3 outerInv = SafeRoundingInsideOutResidueTests.Bipyramid(17, 5e-5, 5e-5, new Vector3d(3, 0, 0), true);
            DMesh3 innerInv = SafeRoundingInsideOutResidueTests.Bipyramid(17, 2e-5, 1e-8, new Vector3d(3, 0, 0), true);
            DMesh3 editedKept = ClosedBox(Vector3d.Zero, new Vector3d(2, 2, 1e-10));
            AddThinBoxCornerNeedle(editedKept);
            DMesh3 reuseCase = new DMesh3(outerInv);
            new MeshEditor(reuseCase).AppendMesh(innerInv);
            new MeshEditor(reuseCase).AppendMesh(editedKept);

            var refReuse = RunRepair(reuseCase, disableFast: true, configure: r => r.KeepWhenEmptied = true);
            var fastReuse = RunRepair(reuseCase, disableFast: false, check: true, configure: r => r.KeepWhenEmptied = true);
            Assert.Equal(0, fastReuse.repair.KeptWhenEmptied);
            Assert.Equal(1, fastReuse.repair.RemovedComponents);
            Assert.Equal(2, fastReuse.repair.FastFlaggedInvertedCalls);
            AssertBitIdentical(refReuse, fastReuse);
        }

        [Fact]
        public void BoundsWithout_ExtremeGoneAndBowtieAndIsolatedVertex_ExactAndEndToEnd()
        {
            // Direct unit check on FlaggedInvertedEvaluator.bounds_without:
            // closed box [0,1]^3 + separate extreme box [100,101]^3 + surviving triangle with bowtie vertex at (-50,0,0) + pre-existing isolated vertex at (-200,-200,-200)
            var m = ClosedBox(Vector3d.Zero, Vector3d.One);
            DMesh3 extreme = ClosedBox(new Vector3d(100, 100, 100), new Vector3d(101, 101, 101));
            new MeshEditor(m).AppendMesh(extreme);

            int bowtie = m.AppendVertex(new Vector3d(-50, 0, 0));
            int kv1 = m.AppendVertex(new Vector3d(-10, 0, 0));
            int kv2 = m.AppendVertex(new Vector3d(-10, 5, 0));
            m.AppendTriangle(bowtie, kv1, kv2); // surviving triangle sharing bowtie vertex

            int gv1 = m.AppendVertex(new Vector3d(20, 0, 0));
            int gv2 = m.AppendVertex(new Vector3d(20, 5, 0));
            int goneTri = m.AppendTriangle(bowtie, gv1, gv2);

            m.AppendVertex(new Vector3d(-200, -200, -200)); // pre-existing isolated vertex (GetVtxTriangleCount == 0)

            MeshRoundingRepair.component_labels(m, out int[] compStart, out int[] compTris);
            int[] extremeComp = null;
            int[] goneBowtieComp = null;
            for (int c = 0; c + 1 < compStart.Length; ++c) {
                int len = compStart[c + 1] - compStart[c];
                int[] comp = new int[len];
                Array.Copy(compTris, compStart[c], comp, 0, len);
                if (len == 12 && m.GetVertex(m.GetTriangle(comp[0]).a).x > 50)
                    extremeComp = comp;
                else if (len == 1 && comp[0] == goneTri)
                    goneBowtieComp = comp;
            }
            Assert.NotNull(extremeComp);
            Assert.NotNull(goneBowtieComp);

            var gone = new List<int[]> { extremeComp, goneBowtieComp };
            var rest = new DMesh3(m);
            foreach (int[] g in gone)
                foreach (int t in g)
                    rest.RemoveTriangle(t);
            AxisAlignedBox3d expectedBounds = rest.GetBounds();

            var eval = new MeshPostRepairCleanup.FlaggedInvertedEvaluator(m, compStart, compTris);
            AxisAlignedBox3d actualBounds = eval.bounds_without(gone);
            Assert.Equal(expectedBounds.Min, actualBounds.Min);
            Assert.Equal(expectedBounds.Max, actualBounds.Max);

            // End-to-end repair: tiny zero-volume component at extreme coordinates removed with an inverted candidate present
            DMesh3 input = SafeRoundingInsideOutResidueTests.SphereWithNeedlesAndResidue(
                SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-18, new Vector3d(1000, 1000, 1000), false));
            new MeshEditor(input).AppendMesh(SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(3, 0, 0), true));

            var reference = RunRepair(input, disableFast: true);
            var fast = RunRepair(input, disableFast: false, check: true);
            Assert.Equal(2, fast.repair.RemovedComponents);
            AssertBitIdentical(reference, fast);
        }

        [Fact]
        public void OpenEncloserAndTouchingContainers_MatchReference()
        {
            // Open nearly-closed box enclosing a tiny inside-out residue
            DMesh3 openBox = new GridBox3Generator {
                Box = new Box3d(new Vector3d(4, 0, 0), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 5
            }.Generate().MakeDMesh();
            int firstTri = -1;
            foreach (int t in openBox.TriangleIndices()) { firstTri = t; break; }
            openBox.RemoveTriangle(firstTri);

            DMesh3 input = SphereWithCavityAndEditedKeptSliver(openBox);
            new MeshEditor(input).AppendMesh(SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(4, 0, 0), true));

            // Touching closed box whose face touches a tiny inside-out candidate strictly inside its AABB
            DMesh3 touchingBox = ClosedBox(new Vector3d(7.9, -0.1, -0.1), new Vector3d(8.1, 0.1, 0.1));
            // Touch/cross via a shared-position closed box overlapping one triangle plane at x = 8.0
            DMesh3 touchingInner = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(8.0, 0, 0), true);
            // Pinch one vertex of touchingBox right onto the candidate apex plane to induce a surface contact/crossing
            foreach (int vid in touchingBox.VertexIndices()) {
                Vector3d p = touchingBox.GetVertex(vid);
                if (p.x > 8.0 && p.y > 0 && p.z > 0) {
                    touchingBox.SetVertex(vid, new Vector3d(8.0, 0, 0));
                    break;
                }
            }
            new MeshEditor(input).AppendMesh(touchingBox);
            new MeshEditor(input).AppendMesh(touchingInner);

            var reference = RunRepair(input, disableFast: true);
            var fast = RunRepair(input, disableFast: false, check: true);
            AssertBitIdentical(reference, fast);
        }

        [Fact]
        public void SimilarityInvariance_SerialEqualsParallel_Reuse_And_Determinism()
        {
            DMesh3 residue = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(5, 0, 0), true);
            DMesh3 input = SphereWithCavityAndEditedKeptSliver(residue);

            string expectedHash = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(input, s);
                var reference = RunRepair(transformed, disableFast: true);
                var fast = RunRepair(transformed, disableFast: false, check: ReferenceEquals(s, Similarity.Identity));
                AssertBitIdentical(reference, fast);
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(fast.mesh, s);
                    string h = MeshHash(back);
                    if (expectedHash == null)
                        expectedHash = h;
                    else
                        Assert.Equal(expectedHash, h);
                }
            }

            // Serial == Parallel
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            (DMesh3 mesh, MeshRoundingRepair repair, bool clean) serial;
            try {
                serial = RunRepair(input, disableFast: false);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            var parallel = RunRepair(input, disableFast: false);
            AssertBitIdentical(serial, parallel);

            // Determinism
            var run2 = RunRepair(input, disableFast: false);
            AssertBitIdentical(parallel, run2);

            // Reuse: second Apply() on same instance leaves result unchanged
            var reuseMesh = new DMesh3(input);
            var reuseRepair = new MeshRoundingRepair(reuseMesh);
            reuseRepair.Apply();
            string afterFirst = MeshHash(reuseMesh);
            reuseRepair.Apply();
            Assert.Equal(afterFirst, MeshHash(reuseMesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reuseMesh));
        }

        [Fact]
        public void LargeParallelBoxBlock_AndOpenGone_MatchesFindInvertedComponentsAndSerial()
        {
            // Sphere with EdgeVertices = 38 has 6 * 2 * 38^2 = 17,328 triangles (>= FlaggedInvertedEvaluator.BoxBlock = 16384),
            // exercising the gParallel.ForRange path in FlaggedInvertedEvaluator against FindInvertedComponents and SerialOnThisThread.
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 38 }.Generate().MakeDMesh();
            DMesh3 cavity = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(0.2, 0, 0), true);
            DMesh3 unenclosed = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(5, 0, 0), true);
            DMesh3 openBox = new GridBox3Generator {
                Box = new Box3d(new Vector3d(8, 0, 0), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 3
            }.Generate().MakeDMesh();
            int firstTri = -1;
            foreach (int t in openBox.TriangleIndices()) { firstTri = t; break; }
            openBox.RemoveTriangle(firstTri);
            DMesh3 insideOpen = SafeRoundingInsideOutResidueTests.Bipyramid(17, 1e-4, 1e-8, new Vector3d(8, 0, 0), true);

            new MeshEditor(m).AppendMesh(cavity);
            new MeshEditor(m).AppendMesh(unenclosed);
            new MeshEditor(m).AppendMesh(openBox);
            new MeshEditor(m).AppendMesh(insideOpen);

            MeshRoundingRepair.component_labels(m, out int[] compStart, out int[] compTris);
            var candidates = new List<int[]>();
            var openGone = new List<int[]>();
            var state = new byte[m.MaxTriangleID];
            var stack = new List<int>();
            for (int c = 0; c + 1 < compStart.Length; ++c) {
                int len = compStart[c + 1] - compStart[c];
                if (len == 34 || len == openBox.TriangleCount) {
                    var walk = new List<int>(len);
                    MeshRoundingRepair.walk_component(m, compTris[compStart[c]], state, stack, walk);
                    if (len == 34)
                        candidates.Add(walk.ToArray());
                    else
                        openGone.Add(walk.ToArray());
                }
            }
            Assert.Equal(3, candidates.Count);
            Assert.Single(openGone);

            // Parallel evaluator (hits >= BoxBlock parallel branch)
            var evalParallel = new MeshPostRepairCleanup.FlaggedInvertedEvaluator(m, compStart, compTris);
            List<int[]> resWithOpen = evalParallel.Evaluate(candidates, new List<int[]>());
            List<int[]> resOpenGone = evalParallel.Evaluate(candidates, openGone);

            // Direct comparison against MeshPostRepairCleanup.FindInvertedComponents
            List<int[]> expectedWithOpen = MeshPostRepairCleanup.FindInvertedComponents(m);
            var restNoOpen = new DMesh3(m);
            foreach (int t in openGone[0])
                restNoOpen.RemoveTriangle(t);
            List<int[]> expectedOpenGone = MeshPostRepairCleanup.FindInvertedComponents(restNoOpen);

            Assert.Single(resWithOpen);
            Assert.Equal(expectedWithOpen.Count, resWithOpen.Count);
            Assert.Equal(expectedWithOpen[0][0], resWithOpen[0][0]);

            Assert.Equal(2, resOpenGone.Count);
            Assert.Equal(expectedOpenGone.Count, resOpenGone.Count);
            for (int i = 0; i < expectedOpenGone.Count; ++i)
                Assert.Equal(expectedOpenGone[i][0], resOpenGone[i][0]);

            // Serial == Parallel inside FlaggedInvertedEvaluator
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var evalSerial = new MeshPostRepairCleanup.FlaggedInvertedEvaluator(m, compStart, compTris);
                List<int[]> serWithOpen = evalSerial.Evaluate(candidates, new List<int[]>());
                List<int[]> serOpenGone = evalSerial.Evaluate(candidates, openGone);
                Assert.Single(serWithOpen);
                Assert.Equal(resWithOpen[0][0], serWithOpen[0][0]);
                Assert.Equal(2, serOpenGone.Count);
                for (int i = 0; i < resOpenGone.Count; ++i)
                    Assert.Equal(resOpenGone[i][0], serOpenGone[i][0]);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }
    }
}

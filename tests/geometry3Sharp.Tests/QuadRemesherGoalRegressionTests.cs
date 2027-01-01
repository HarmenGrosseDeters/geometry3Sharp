// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP004
using System;
using System.Collections.Generic;
using System.IO;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, invariance, reuse, and determinism tests for the QuadRemesher
    /// default-path improvements (feat/quad-goal, #2535). All test meshes are generated procedurally.
    /// </summary>
    public class QuadRemesherGoalRegressionTests
    {
        static DMesh3 MakeBox(double sx, double sy, double sz)
            => new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx / 2, sy / 2, sz / 2))
            }.Generate().MakeDMesh();

        static DMesh3 MakeHollowCollar(double rInner, double rOuter, double height, int segs)
        {
            var m = new DMesh3();
            int ring = segs;
            // Rings: 0=outer-bottom, 1=outer-top, 2=inner-bottom, 3=inner-top
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                m.AppendVertex(new Vector3d(rOuter * ca, rOuter * sa, 0));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                m.AppendVertex(new Vector3d(rOuter * ca, rOuter * sa, height));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                m.AppendVertex(new Vector3d(rInner * ca, rInner * sa, 0));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                m.AppendVertex(new Vector3d(rInner * ca, rInner * sa, height));
            }
            for (int i = 0; i < segs; ++i) {
                int j = (i + 1) % segs;
                int ob0 = i, ob1 = j;
                int ot0 = ring + i, ot1 = ring + j;
                int ib0 = 2 * ring + i, ib1 = 2 * ring + j;
                int it0 = 3 * ring + i, it1 = 3 * ring + j;
                // Outer wall (+r outward)
                m.AppendTriangle(ob0, ob1, ot1);
                m.AppendTriangle(ob0, ot1, ot0);
                // Inner wall (-r outward)
                m.AppendTriangle(ib1, ib0, it0);
                m.AppendTriangle(ib1, it0, it1);
                // Top cap (+Z outward)
                m.AppendTriangle(ot0, ot1, it1);
                m.AppendTriangle(ot0, it1, it0);
                // Bottom cap (-Z outward)
                m.AppendTriangle(ob1, ob0, ib0);
                m.AppendTriangle(ob1, ib0, ib1);
            }
            Assert.True(m.IsClosed());
            Assert.True(Invariance.Volume(m) > 0);
            return m;
        }

        static string Hash(DPolyMesh m)
        {
            using var sha = SHA256.Create();
            using var ms = new MemoryStream();
            using var bw = new BinaryWriter(ms);
            bw.Write(m.VertexCount);
            for (int v = 0; v < m.VertexCount; ++v) {
                Vector3d p = m.GetVertex(v);
                bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                bw.Write(BitConverter.DoubleToInt64Bits(p.z));
            }
            bw.Write(m.FaceCount);
            for (int f = 0; f < m.FaceCount; ++f) {
                int[] fv = m.GetFace(f);
                bw.Write(fv.Length);
                for (int k = 0; k < fv.Length; ++k) bw.Write(fv[k]);
            }
            bw.Flush();
            return BitConverter.ToString(sha.ComputeHash(ms.GetBuffer(), 0, (int)ms.Length)).Replace("-", "");
        }

        static void AssertCleanClosed(QuadRemesher qr, DMesh3 input, double edge, int expectedEuler)
        {
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.NotNull(qr.Result);
            Assert.True(qr.Result.FaceCount > 0);
            Assert.Null(qr.NotCleanReason);
            Assert.Equal(0, qr.FoldedFaces);
            Assert.True(qr.ResultDistance <= 1.0, $"ResultDistance={qr.ResultDistance}");

            for (int v = 0; v < qr.Result.VertexCount; ++v)
                Assert.True(qr.Result.GetVertex(v).IsFinite);

            PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(pm.IsManifold);
            Assert.Equal(0, pm.BoundaryVertices);
            Assert.Equal(expectedEuler, pm.EulerCharacteristic);

            var skipped = new List<int>();
            DMesh3 tris = qr.Result.ToDMesh3(out int[] _, skipped);
            Assert.Empty(skipped);
            Assert.True(tris.IsClosed());
            Assert.Equal(expectedEuler, QuadRemesher.UsedEulerCharacteristic(tris));
            Assert.Equal(QuadRemesher.ConnectedComponentCount(input), QuadRemesher.ConnectedComponentCount(qr.Result));
        }

        static DMesh3 Transform(DMesh3 src, Quaterniond rot, Vector3d offset)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, rot * m.GetVertex(v) + offset);
            return m;
        }

        static DMesh3 ScalePow2(DMesh3 src, int exp)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d(
                    ExactPoint3.ScaleB(p.x, exp),
                    ExactPoint3.ScaleB(p.y, exp),
                    ExactPoint3.ScaleB(p.z, exp)));
            }
            return m;
        }

        // ---- Iteration 1: feature-preserving 45 deg wall-keeping copy fallback ----

        [Fact]
        public void ThinSharpPlate_DefaultPath_ClosesCleanly()
        {
            // Longest edge of 1.2 x 1.2 x 0.02 box is sqrt(2)*1.2 ~= 1.697 in [1, 2), so unscaled path runs.
            // On origin/master this returned NoFaces; with TryCreaseAlignedCopyClean it closes cleanly.
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            double edge = 0.2;

            var qr = new QuadRemesher(plate) { TargetEdgeLength = edge };
            qr.Compute();

            AssertCleanClosed(qr, plate, edge, 2);
            Assert.True(qr.RemeshedRun);
            Assert.Equal(0.0, qr.CurvatureAlignment);
            Assert.False(qr.AlignCreases);
            Assert.Equal(30.0, qr.CreaseAngleDegrees);
        }

        // ---- Iteration 2: curvature-aligned retry on cached copy preserves caller options ----

        [Fact]
        public void HollowCollar_DefaultPath_ClosesWithGenusOne_AndPreservesOptions()
        {
            DMesh3 collar = MakeHollowCollar(rInner: 0.72, rOuter: 1.0, height: 0.6, segs: 32);
            double edge = 0.14;

            var qr = new QuadRemesher(collar) { TargetEdgeLength = edge };
            qr.Compute();

            AssertCleanClosed(qr, collar, edge, 0);
            Assert.Equal(edge, qr.TargetEdgeLength);
            Assert.Equal(0.0, qr.CurvatureAlignment);
            Assert.False(qr.AlignCreases);
            Assert.False(qr.PreserveCreases);
            Assert.Equal(30.0, qr.CreaseAngleDegrees);
        }

        // ---- Iteration 3: normal-guarded Extract & CleanupGraph ----

        [Fact]
        public void CleanupGraph_NormalGuard_BlocksOppositeNormalCollapseOnly()
        {
            // Two disjoint triangles (so PruneDangling does not remove isolated edges):
            // triangle 1 has one short same-normal edge (0.3 < 0.6);
            // triangle 2 has one short opposite-normal edge (0.3 < 0.6).
            var gUn = new QuadRemesher.PolyGraph();
            int a0 = gUn.Add(new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), 1);
            int b0 = gUn.Add(new Vector3d(0.3, 0, 0), new Vector3d(0, 0, 1), 1);
            int e0 = gUn.Add(new Vector3d(0.15, 1.0, 0), new Vector3d(0, 0, 1), 1);
            gUn.Link(a0, b0); gUn.Link(b0, e0); gUn.Link(e0, a0);

            int c0 = gUn.Add(new Vector3d(2, 0, 0), new Vector3d(0, 0, 1), 1);
            int d0 = gUn.Add(new Vector3d(2, 0, 0.3), new Vector3d(0, 0, -1), 1);
            int f0 = gUn.Add(new Vector3d(2, 1.0, 0.15), new Vector3d(0, 1, 0), 1);
            gUn.Link(c0, d0); gUn.Link(d0, f0); gUn.Link(f0, c0);

            var gGuard = QuadRemesher.CopyGraph(gUn);

            QuadRemesher.CleanupGraph(gUn, s: 1.0, collapseLength: 0.6, out int colUn, out int _);
            Assert.Equal(2, colUn);

            QuadRemesher.CleanupGraph(gGuard, s: 1.0, collapseLength: 0.6, out int colGuard, out int _, preserveCreases: false, normalGuardDot: 0.0);
            Assert.Equal(1, colGuard);
            Assert.True(gGuard.Has(c0, d0), "opposite-normal short edge must not collapse under normalGuardDot = 0.0");
            Assert.False(gGuard.Has(a0, b0), "same-normal short edge should still collapse");
        }

        [Fact]
        public void Extract_WithNormalGuard_ProducesFiniteClosedResultOnThinBox()
        {
            DMesh3 box = MakeBox(1.0, 1.0, 0.08);
            DMesh3 copy = QuadRemesher.RemeshedCopy(box, maxEdge: 0.06, featureAngle: 45.0, keepWalls: true, parallel: false);
            Assert.NotNull(copy);

            var cf = new CrossField(copy) { AlignCreases = true, CreaseAngleDegrees = 45.0 };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var pf = new PositionField(copy, cf) { TargetEdgeLength = 0.12, Parallel = false };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());

            var qr = new QuadRemesher(copy) { TargetEdgeLength = 0.12 };
            var mExtract = typeof(QuadRemesher).GetMethod(
                "Extract",
                System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic,
                null,
                new[] { typeof(PositionField), typeof(double) },
                null);
            Assert.NotNull(mExtract);
            DPolyMesh poly = (DPolyMesh)mExtract.Invoke(qr, new object[] { pf, 0.0 });
            Assert.NotNull(poly);
            Assert.True(poly.FaceCount > 0);
            for (int v = 0; v < poly.VertexCount; ++v)
                Assert.True(poly.GetVertex(v).IsFinite);
        }

        // ---- Iteration 4 & 6: PositionField.Coarsen normal guard (0.0 and 0.7) ----

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.7)]
        public void PositionField_CoarsenNormalDot_PreventsMergingAcrossCreases(double minDot)
        {
            DMesh3 box = MakeBox(1.0, 1.0, 0.08);
            DMesh3 copy = QuadRemesher.RemeshedCopy(box, maxEdge: 0.08, featureAngle: 45.0, keepWalls: true, parallel: false);
            Assert.NotNull(copy);

            var cf = new CrossField(copy) { AlignCreases = true, CreaseAngleDegrees = 45.0 };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());

            var pf = new PositionField(copy, cf) {
                TargetEdgeLength = 0.16,
                Parallel = false,
                CoarsenNormalDot = minDot
            };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.Levels >= 1);
            for (int i = 0; i < pf.Origins.Length; ++i)
                Assert.True(pf.Origins[i].IsFinite);

            // Verify level 0 -> level 1 coarsening never merges two vertices whose normal dot < minDot.
            if (pf.LevelList.Count >= 2) {
                PositionField.Level l0 = pf.LevelList[0];
                var coarseMembers = new Dictionary<int, List<int>>();
                for (int i = 0; i < l0.N; ++i) {
                    int c = l0.ToCoarse[i];
                    if (!coarseMembers.TryGetValue(c, out var list)) coarseMembers[c] = list = new List<int>();
                    list.Add(i);
                }
                foreach (var kv in coarseMembers) {
                    if (kv.Value.Count < 2) continue;
                    int a = kv.Value[0], b = kv.Value[1];
                    Assert.True(l0.Nrm[a].Dot(l0.Nrm[b]) >= minDot - 1e-12,
                        $"merged pair ({a},{b}) had normal dot {l0.Nrm[a].Dot(l0.Nrm[b])} < {minDot}");
                }
            }
        }

        // ---- Iteration 5: parallel-transport CompatOrientFor & SafeMiddlePoint ----

        [Fact]
        public void CompatOrientFor_ParallelTransport_RemovesSharpCreaseTwist()
        {
            // 90-degree edge: q0 = +X aligns directly with n1 = +X, so plain CompatOrient
            // sees q0.q1 == 0 and q0.t1 == 0 and arbitrarily returns q1 = +Y (90 deg twist).
            // Parallel transport maps q0 = +X along n0 (+Z) -> n1 (+X) to -Z = -t1.
            var n0 = new Vector3d(0, 0, 1);
            var n1 = new Vector3d(1, 0, 0);
            var q0 = new Vector3d(1, 0, 0);
            var q1 = new Vector3d(0, 1, 0);

            PositionField.CompatOrient(q0, n0, q1, n1, out _, out Vector3d bPlain);
            PositionField.CompatOrientFor(q0, n0, q1, n1, parallelTransport: true, out _, out Vector3d bPt);

            Assert.True(bPlain.Distance(new Vector3d(0, 1, 0)) < 1e-12);
            Assert.True(bPt.Distance(new Vector3d(0, 0, -1)) < 1e-12, $"expected (0,0,-1), got {bPt}");
        }

        [Fact]
        public void SafeMiddlePoint_AvoidsTangentPlaneBlowupOnNearlyAntiparallelWalls()
        {
            double ang = 5.0 * Math.PI / 180.0;
            var n0 = new Vector3d(0, Math.Sin(ang), Math.Cos(ang)).Normalized;
            var n1 = new Vector3d(0, Math.Sin(ang), -Math.Cos(ang)).Normalized;
            var p0 = new Vector3d(0, 0, 0.01);
            var p1 = new Vector3d(0, 0, -0.01);
            Vector3d mid = 0.5 * (p0 + p1);

            Vector3d unstable = PositionField.MiddlePoint(p0, n0, p1, n1, 0.05);
            Assert.True(unstable.Distance(mid) > 0.025,
                $"expected MiddlePoint to overshoot on nearly antiparallel walls, got dist={unstable.Distance(mid)}");

            // Build a 3-vertex single-triangle mesh containing that nearly antiparallel edge.
            var m = new DMesh3();
            int v0 = m.AppendVertex(p0);
            int v1 = m.AppendVertex(p1);
            int v2 = m.AppendVertex(new Vector3d(0.05, 0, 0));
            m.AppendTriangle(v0, v1, v2);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var pf = new PositionField(m, cf) {
                TargetEdgeLength = 0.05,
                Parallel = false,
                SafeMiddlePoint = true
            };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.HasPosition(v0) && pf.HasPosition(v1));
            Assert.True(pf.Origin(v0).IsFinite && pf.Origin(v1).IsFinite);
        }

        // ---- Determinism, Reuse, Scale & Rigid Invariance on the Fallback Path ----

        [Fact]
        public void ThinSharpPlate_Determinism_Reuse_And_Invariance()
        {
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            double edge = 0.2;

            // 1. Thread invariance (Parallel = false vs true)
            var serial = new QuadRemesher(plate) { TargetEdgeLength = edge, Parallel = false };
            var parallel = new QuadRemesher(plate) { TargetEdgeLength = edge, Parallel = true };
            Assert.Equal(QuadRemeshStatus.Success, serial.Compute());
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            string hSerial = Hash(serial.Result);
            string hParallel = Hash(parallel.Result);
            Assert.Equal(hSerial, hParallel);

            // 2. Reuse (calling Compute() twice on the same instance)
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            Assert.Equal(hParallel, Hash(parallel.Result));
            Assert.Equal(edge, parallel.TargetEdgeLength);
            Assert.Equal(0.0, parallel.CurvatureAlignment);
            Assert.False(parallel.AlignCreases);

            // 3. Exact power-of-two scale invariance (2^-3 and 2^4)
            foreach (int exp in new[] { -3, 4 }) {
                DMesh3 scaled = ScalePow2(plate, exp);
                double scaledEdge = ExactPoint3.ScaleB(edge, exp);
                var qrS = new QuadRemesher(scaled) { TargetEdgeLength = scaledEdge };
                qrS.Compute();
                AssertCleanClosed(qrS, scaled, scaledEdge, 2);
                Assert.Equal(serial.Result.VertexCount, qrS.Result.VertexCount);
                Assert.Equal(serial.Result.FaceCount, qrS.Result.FaceCount);
                for (int v = 0; v < serial.Result.VertexCount; ++v) {
                    Vector3d expected = serial.Result.GetVertex(v);
                    Vector3d got = qrS.Result.GetVertex(v);
                    Assert.Equal(ExactPoint3.ScaleB(expected.x, exp), got.x);
                    Assert.Equal(ExactPoint3.ScaleB(expected.y, exp), got.y);
                    Assert.Equal(ExactPoint3.ScaleB(expected.z, exp), got.z);
                }
            }

            // 4. Rigid rotation + translation invariance (valid clean closed mesh, exact topology)
            var rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, -1).Normalized, 37.0);
            var offset = new Vector3d(1.75, -2.5, 0.8);
            DMesh3 moved = Transform(plate, rot, offset);
            var qrM = new QuadRemesher(moved) { TargetEdgeLength = edge };
            qrM.Compute();
            AssertCleanClosed(qrM, moved, edge, 2);
        }
    }
}

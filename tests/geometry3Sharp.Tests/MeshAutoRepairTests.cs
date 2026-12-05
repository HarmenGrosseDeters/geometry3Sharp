using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAutoRepair: erosion rollback on open/emptied meshes, ErosionIterations = 0, flip-guarded short edge
    /// collapse, null/empty/non-finite inputs (including Smoothed mode), core pipeline features (cracks, holes,
    /// bowties, RemoveMode, PostRepairCleanup, ProgressCancel), reuse, Similarity.All() invariance and determinism.
    /// </summary>
    public class MeshAutoRepairTests
    {
        static DMesh3 Sphere(int ev = 10)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = ev };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 HoledSphere(int ev = 10, double holeRadius = 0.3)
        {
            DMesh3 m = Sphere(ev);
            Vector3d c = new Vector3d(0.3, 0.2, 0.93).Normalized;
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(c) < holeRadius)
                    m.RemoveTriangle(t, true, false);
            return m;
        }

        // A non-orientable Mobius strip of `cols` segments around the circle and `rows` quads across its width:
        // OrientComponents cannot make it consistently oriented, so with CutOrientationSeams = false its boundary
        // loop has IsConsistentlyOriented == false and MeshAutoRepair reaches the erosion stage.
        static DMesh3 MobiusStrip(int cols, int rows)
        {
            var m = new DMesh3();
            int[,] vid = new int[cols, rows + 1];
            double R = 2.0, halfW = 0.4;
            for (int i = 0; i < cols; ++i) {
                double u = 2.0 * Math.PI * i / cols;
                double halfU = 0.5 * u;
                for (int j = 0; j <= rows; ++j) {
                    double v = halfW * (2.0 * j / rows - 1.0);
                    double r = R + v * Math.Cos(halfU);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), v * Math.Sin(halfU)));
                }
            }
            for (int i = 0; i < cols; ++i) {
                int i1 = (i + 1) % cols;
                for (int j = 0; j < rows; ++j) {
                    int a = vid[i, j];
                    int b = (i + 1 < cols) ? vid[i1, j] : vid[0, rows - j];
                    int c = (i + 1 < cols) ? vid[i1, j + 1] : vid[0, rows - (j + 1)];
                    int d = vid[i, j + 1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        [Fact]
        public void Erosion_DoesNotEmptyASmallOpenMesh()
        {
            // A 1-quad-wide Mobius strip (every triangle touches the boundary): with CutOrientationSeams = false,
            // erosion deletes ALL triangles in round 1. Previously IsClosed() was then true on 0 triangles and
            // Apply() silently returned an empty mesh; now erosion rolls back.
            DMesh3 m = MobiusStrip(12, 1);
            int origTris = m.TriangleCount;
            var stages = new List<string>();
            var repair = new MeshAutoRepair(m) {
                CutOrientationSeams = false,
                ErosionIterations = 5,
                OnStage = (s, _) => stages.Add(s)
            };
            Assert.True(repair.Apply());
            Assert.Contains("erosion", stages);
            Assert.Contains("erosion_rollback", stages);
            Assert.True(stages.IndexOf("erosion_rollback") < stages.IndexOf("fill_inconsistent_loops"),
                "erosion_rollback must restore the un-eroded mesh before fill_inconsistent_loops: " + string.Join(", ", stages));
            Assert.True(repair.Mesh.IsClosed());
            Assert.True(repair.Mesh.TriangleCount >= origTris, $"erosion emptied the mesh: {repair.Mesh.TriangleCount} vs {origTris}");
            Assert.True(Invariance.AllFinite(repair.Mesh));
        }

        [Fact]
        public void Erosion_ClosesMeshWhenRemovingUnfillableFragmentLeavesClosedSolid()
        {
            // A closed sphere plus an unfillable 1-row Mobius fragment (CutOrientationSeams = false):
            // 1 erosion round deletes the unfillable fragment while keeping the closed sphere intact,
            // so the mesh becomes closed with TriangleCount > 0 and erosion must NOT roll back.
            DMesh3 sphere = Sphere(8);
            int sphereTris = sphere.TriangleCount;
            DMesh3 combined = new DMesh3(sphere);
            DMesh3 frag = MobiusStrip(12, 1);
            MeshTransforms.Translate(frag, new Vector3d(5, 0, 0));
            MeshEditor.Append(combined, frag);

            var stages = new List<string>();
            var repair = new MeshAutoRepair(combined) {
                CutOrientationSeams = false,
                ErosionIterations = 2,
                OnStage = (s, _) => stages.Add(s)
            };
            Assert.True(repair.Apply());
            Assert.Contains("erosion", stages);
            Assert.DoesNotContain("erosion_rollback", stages);
            Assert.True(repair.Mesh.IsClosed());
            Assert.Equal(sphereTris, repair.Mesh.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
        }

        [Fact]
        public void ErosionIterationsZero_SkipsErosionStage()
        {
            DMesh3 m = MobiusStrip(12, 1);
            var stages = new List<string>();
            var repair = new MeshAutoRepair(m) {
                CutOrientationSeams = false,
                ErosionIterations = 0,
                OnStage = (s, _) => stages.Add(s)
            };
            Assert.True(repair.Apply());
            Assert.DoesNotContain("erosion", stages);
            Assert.True(repair.Mesh.TriangleCount >= 24);
        }

        [Fact]
        public void CollapseDegenerateEdges_DoesNotInvertIncidentTriangles()
        {
            // Closed prism whose z=0 top cap has exactly one short interior edge (u, v) of length 0.02 < 0.025.
            // Two incident triangles (u, wL1, wL2) and (v, wR1, wR2) both have +z normals, yet collapsing (u, v)
            // to its midpoint flips both, collapsing to v flips (u, wL1, wL2), and collapsing to u flips (v, wR1, wR2).
            // The flip guard must skip the collapse so no top-cap triangle inverts.
            var m = new DMesh3();
            int u = m.AppendVertex(new Vector3d(0.0, 0.0, 0));
            int v = m.AppendVertex(new Vector3d(0.02, 0.0, 0));
            int wL1 = m.AppendVertex(new Vector3d(0.004, 0.03, 0));
            int wL2 = m.AppendVertex(new Vector3d(0.008, 0.08, 0));
            int wR1 = m.AppendVertex(new Vector3d(0.016, -0.03, 0));
            int wR2 = m.AppendVertex(new Vector3d(0.012, -0.08, 0));
            int oL = m.AppendVertex(new Vector3d(-0.5, 0.0, 0));
            int oR = m.AppendVertex(new Vector3d(0.52, 0.0, 0));
            int oTop = m.AppendVertex(new Vector3d(0.2, 0.5, 0));
            int oBot = m.AppendVertex(new Vector3d(-0.18, -0.5, 0));

            // All top-cap triangles oriented CCW (+z); N(u) intersect N(v) == {wL1, wR1} so link condition passes
            m.AppendTriangle(u, v, wL1);
            m.AppendTriangle(u, wL1, wL2);     // flips if u -> mid or u -> v
            m.AppendTriangle(wL1, oTop, wL2);
            m.AppendTriangle(v, oTop, wL1);
            m.AppendTriangle(v, oR, oTop);
            m.AppendTriangle(u, wL2, oL);
            m.AppendTriangle(wL2, oTop, oL);

            m.AppendTriangle(v, u, wR1);
            m.AppendTriangle(v, wR1, wR2);     // flips if v -> mid or v -> u
            m.AppendTriangle(wR1, oBot, wR2);
            m.AppendTriangle(u, oBot, wR1);
            m.AppendTriangle(u, oL, oBot);
            m.AppendTriangle(v, wR2, oR);
            m.AppendTriangle(wR2, oBot, oR);
            foreach (int t in m.TriangleIndices())
                Assert.True(m.GetTriNormal(t).z > 0.99, $"setup tri {t} normal {m.GetTriNormal(t)}");

            // Extrude outer ring (oL, oBot, oR, oTop) down to z = -1 to form a closed solid
            int[] ring = { oL, oBot, oR, oTop };
            int[] botRing = ring.Select(rv => {
                Vector3d p = m.GetVertex(rv);
                return m.AppendVertex(new Vector3d(p.x, p.y, -1.0));
            }).ToArray();
            int botCenter = m.AppendVertex(new Vector3d(0.01, 0.0, -1.0));
            for (int i = 0; i < ring.Length; ++i) {
                int j = (i + 1) % ring.Length;
                m.AppendTriangle(ring[j], ring[i], botRing[i]);
                m.AppendTriangle(ring[j], botRing[i], botRing[j]);
                m.AppendTriangle(botRing[j], botRing[i], botCenter);
            }
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.Volume(m) > 0);
            int trisBefore = m.TriangleCount;

            var repair = new MeshAutoRepair(m) {
                MinEdgeLengthTol = 0.025,
                RelativeRepairTolerance = 0
            };
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.IsClosed());
            Assert.True(r.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(trisBefore, r.TriangleCount);
            Assert.True(Invariance.Volume(r) > 0);
            foreach (int t in r.TriangleIndices()) {
                Index3i tv = r.GetTriangle(t);
                if (Math.Abs(r.GetVertex(tv.a).z) < 1e-9 && Math.Abs(r.GetVertex(tv.b).z) < 1e-9 && Math.Abs(r.GetVertex(tv.c).z) < 1e-9)
                    Assert.True(r.GetTriNormal(t).z > 0.99, $"top-cap triangle {t} inverted: normal {r.GetTriNormal(t)}");
            }
        }

        [Fact]
        public void NullEmptyAndCancelledInputs_HandledCleanly()
        {
            var rNull = new MeshAutoRepair(null);
            Assert.False(rNull.Apply());
            Assert.Equal(0, rNull.EffectiveRepairTolerance);
            Assert.Equal(0, rNull.EffectiveMinEdgeLength);

            var rEmpty = new MeshAutoRepair(new DMesh3());
            Assert.True(rEmpty.Apply());
            Assert.Equal(0, rEmpty.Mesh.TriangleCount);

            var cancel = new ProgressCancel(() => true);
            var rCancel = new MeshAutoRepair(HoledSphere()) { Progress = cancel };
            Assert.False(rCancel.Apply());
        }

        [Theory]
        [InlineData(MeshAutoRepair.HoleFillModes.Minimal)]
        [InlineData(MeshAutoRepair.HoleFillModes.Smoothed)]
        public void NonFiniteOutlierTriangle_DoesNotThrowOrSpreadInAnyHoleFillMode(MeshAutoRepair.HoleFillModes mode)
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 m = HoledSphere(10, 0.35);
                int badV = m.AppendVertex(new Vector3d(bad, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(5, 0, 0));
                int v2 = m.AppendVertex(new Vector3d(5, 1, 0));
                m.AppendTriangle(badV, v1, v2);

                var repair = new MeshAutoRepair(m) { HoleFillMode = mode };
                Assert.True(repair.Apply());
                int nonFinite = repair.Mesh.VertexIndices().Count(v => !repair.Mesh.GetVertex(v).IsFinite);
                Assert.True(nonFinite <= 1, $"non-finite coordinates spread: {nonFinite}");
            }
        }

        [Fact]
        public void SmoothedHoleFillMode_ClosesHoledSphereCleanly()
        {
            DMesh3 m = HoledSphere(12, 0.35);
            Assert.False(m.IsClosed());
            var repair = new MeshAutoRepair(m) {
                HoleFillMode = MeshAutoRepair.HoleFillModes.Smoothed,
                PostRepairCleanup = true
            };
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
            Assert.True(Invariance.AllFinite(r));
            Assert.True(Invariance.Volume(r) > 0);
        }

        [Fact]
        public void RemoveModeInterior_RemovesNestedInnerShell()
        {
            DMesh3 outer = Sphere(10);
            DMesh3 inner = Sphere(8);
            MeshTransforms.Scale(inner, 0.4);
            DMesh3 combined = new DMesh3(outer);
            MeshEditor.Append(combined, inner);
            Assert.Equal(outer.TriangleCount + inner.TriangleCount, combined.TriangleCount);

            var repair = new MeshAutoRepair(combined) { RemoveMode = MeshAutoRepair.RemoveModes.Interior };
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.IsClosed());
            Assert.Equal(outer.TriangleCount, r.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
            Assert.True(Invariance.Volume(r) > 0);
        }

        [Fact]
        public void BowtieVertices_AreDisconnectedAndMeshIsValid()
        {
            // Two tetrahedra sharing a single vertex (bowtie)
            DMesh3 bow = new DMesh3();
            int s0 = bow.AppendVertex(Vector3d.Zero);
            int[] tA = { bow.AppendVertex(new Vector3d(1, 0, 0)), bow.AppendVertex(new Vector3d(0, 1, 0)), bow.AppendVertex(new Vector3d(0, 0, 1)) };
            int[] tB = { bow.AppendVertex(new Vector3d(-1, 0, 0)), bow.AppendVertex(new Vector3d(0, -1, 0)), bow.AppendVertex(new Vector3d(0, 0, -1)) };
            bow.AppendTriangle(s0, tA[1], tA[0]);
            bow.AppendTriangle(s0, tA[2], tA[1]);
            bow.AppendTriangle(s0, tA[0], tA[2]);
            bow.AppendTriangle(tA[0], tA[1], tA[2]);
            bow.AppendTriangle(s0, tB[1], tB[0]);
            bow.AppendTriangle(s0, tB[2], tB[1]);
            bow.AppendTriangle(s0, tB[0], tB[2]);
            bow.AppendTriangle(tB[0], tB[1], tB[2]);
            Assert.True(bow.IsBowtieVertex(s0));

            var repair = new MeshAutoRepair(bow);
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.IsClosed());
            Assert.Equal(8, r.VertexCount);
            Assert.Equal(8, r.TriangleCount);
            Assert.False(r.VertexIndices().Any(v => r.IsBowtieVertex(v)), "bowtie was not disconnected");
            Assert.True(r.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(r));
            Assert.True(Invariance.Volume(r) > 0);
        }

        [Fact]
        public void Reuse_NullThenMesh1ThenMesh2_MatchesFreshRuns()
        {
            DMesh3 m1 = HoledSphere(10, 0.25);
            DMesh3 m2 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);

            var ref1 = new MeshAutoRepair(new DMesh3(m1));
            Assert.True(ref1.Apply());
            var ref2 = new MeshAutoRepair(new DMesh3(m2)) { RepairTolerance = 1e-3 };
            Assert.True(ref2.Apply());

            var reused = new MeshAutoRepair(null);
            Assert.False(reused.Apply());

            reused.Mesh = m1;
            Assert.True(reused.Apply());
            Assert.Equal("", Invariance.Difference(ref1.Mesh, reused.Mesh));

            reused.Mesh = m2;
            reused.RepairTolerance = 1e-3;
            Assert.True(reused.Apply());
            Assert.Equal(ref2.EffectiveRepairTolerance, reused.EffectiveRepairTolerance);
            Assert.Equal("", Invariance.Difference(ref2.Mesh, reused.Mesh));
        }
    }
}

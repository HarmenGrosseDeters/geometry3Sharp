using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Opt-in rescue-only transactional compound passes (MeshTetrahedralization.RescueCompoundPasses, default 0 = off;
    /// Klingner and Shewchuk 2007, sec. 4.2-4.3; issue #2362, TET_MESHING.md section 17.21).
    /// Covers: off-value bit-identity, zero work when standard rescue already reaches the target, exact full rollback when
    /// no compound step improves, procedural reproducers for both regimes (interior needle with 2-vertex saddle v2 and
    /// all-boundary v4 needle), contraction-seed path, Similarity.All() invariance with 2^k bit-identity, reuse,
    /// determinism across MaxThreads, CancelF/MaxVisits bounds, and MaxDihedralGuard preservation.
    /// </summary>
    public class TetRescueCompoundTests
    {
        static TetMesh3 OrientedMesh(List<Vector3d> v, List<Index4i> raw)
        {
            var oriented = new List<Index4i>(raw.Count);
            foreach (Index4i t in raw)
                oriented.Add(ExactPredicates.Orient3d(v[t.a], v[t.b], v[t.c], v[t.d]) > 0 ? t : new Index4i(t.a, t.b, t.d, t.c));
            return TetMeshingStage2Tests.FromTets(v, oriented);
        }

        // 14-vertex, 24-tet hourglass double-frustum: 12 boundary vertices (end caps at x = +-hx with half-width s,
        // waist square at x = 0 with half-width 1) and 2 interior vertices u = (-dx, 0, 0), w = (+dx, 0, 0).
        // The 4 central tets (u, w, m0, m1) are interior v2 needles; the flared waist (s > 1) makes single-step
        // contractions u->w and w->u dip against the slanted side faces, stalling standard rescue at a 2-vertex saddle.
        static TetMesh3 HourglassV2Needle(double hx = 0.30, double s = 1.40, double dx = 0.07)
        {
            var v = new List<Vector3d> {
                new Vector3d(-hx, -s, -s), new Vector3d(-hx, s, -s), new Vector3d(-hx, s, s), new Vector3d(-hx, -s, s),
                new Vector3d(hx, -s, -s), new Vector3d(hx, s, -s), new Vector3d(hx, s, s), new Vector3d(hx, -s, s),
                new Vector3d(0, -1, -1), new Vector3d(0, 1, -1), new Vector3d(0, 1, 1), new Vector3d(0, -1, 1),
                new Vector3d(-dx, 0, 0), new Vector3d(dx, 0, 0)
            };
            int u = 12, w = 13;
            var tets = new List<Index4i> {
                new Index4i(0, 1, 2, u), new Index4i(0, 2, 3, u),
                new Index4i(4, 6, 5, w), new Index4i(4, 7, 6, w)
            };
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                int l0 = i, l1 = j, r0 = 4 + i, r1 = 4 + j, m0 = 8 + i, m1 = 8 + j;
                tets.Add(new Index4i(u, w, m0, m1));
                tets.Add(new Index4i(l0, l1, m1, u));
                tets.Add(new Index4i(l0, m1, m0, u));
                tets.Add(new Index4i(m0, m1, r1, w));
                tets.Add(new Index4i(m0, r1, r0, w));
            }
            return OrientedMesh(v, tets);
        }

        // 8-vertex, 6-tet box [0, 3.5] x [0, 0.6] x [0, 0.32] with zero interior vertices (every tet is all-boundary v4)
        // and an inset InputTree. With a tiny BoundarySlideLimit (1e-4), boundary smoothing cannot resolve the ~9.75 deg
        // v4 needle and contraction cannot run (no interior vertices); an in-plane boundary edge split + local flips raises it past 10 deg.
        static (TetMesh3 mesh, DMeshAABBTree3 inputTree) AllBoundaryV4Needle()
        {
            double L = 3.5, W = 0.6, h = 0.32;
            var v = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(L, 0, 0), new Vector3d(L, W, 0), new Vector3d(0, W, 0),
                new Vector3d(0, 0, h), new Vector3d(L, 0, h), new Vector3d(L, W, h), new Vector3d(0, W, h)
            };
            var tets = new List<Index4i> {
                new Index4i(0, 1, 2, 6), new Index4i(0, 2, 3, 6), new Index4i(0, 3, 7, 6),
                new Index4i(0, 7, 4, 6), new Index4i(0, 4, 5, 6), new Index4i(0, 5, 1, 6)
            };
            TetMesh3 m = OrientedMesh(v, tets);
            Vector3d cen = Vector3d.Zero;
            foreach (Vector3d pt in v) cen += pt;
            cen /= v.Count;
            var inner = new DMesh3();
            foreach (Vector3d pt in v) inner.AppendVertex(cen + 0.5 * (pt - cen));
            foreach (Index3i f in m.BoundaryTriangles) inner.AppendTriangle(f.a, f.b, f.c);
            return (m, new DMeshAABBTree3(inner, true));
        }

        // Fast procedural torus where standard rescue leaves a bad tet below 22 deg and compound rescue resolves it (~0.5 s).
        static MeshTetrahedralization MakeTorusJob(DMesh3 input, int compoundPasses) => new MeshTetrahedralization(input) {
            RelativeAlpha = 12,
            RelativeOffset = 200,
            SliverDihedralDegrees = 22,
            ImprovePasses = 5,
            RescuePasses = 5,
            RescueCompoundPasses = compoundPasses
        };

        static void AssertValidClosedFinite(TetMesh3 m)
        {
            Assert.NotNull(m);
            Assert.Null(TetMeshQuality.NotValidReason(m));
            foreach (Vector3d p in m.Vertices) {
                Assert.False(double.IsNaN(p.x) || double.IsInfinity(p.x));
                Assert.False(double.IsNaN(p.y) || double.IsInfinity(p.y));
                Assert.False(double.IsNaN(p.z) || double.IsInfinity(p.z));
            }
        }

        static void AssertBitIdentical(TetMesh3 a, TetMesh3 b)
        {
            Assert.Equal(a.Vertices, b.Vertices);
            Assert.Equal(a.Tets, b.Tets);
            Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles);
        }

        static void AssertStandardCountsEqual(Dictionary<string, long> offCounts, Dictionary<string, long> onCounts)
        {
            foreach (var kv in offCounts) {
                Assert.True(onCounts.TryGetValue(kv.Key, out long v), "missing key " + kv.Key);
                Assert.Equal(kv.Value, v);
            }
        }

        static int WorstTetBoundaryVertexCount(TetMesh3 m, out double worstDeg, out string shape)
        {
            var bverts = new HashSet<int>();
            foreach (Index3i f in m.BoundaryTriangles) { bverts.Add(f.a); bverts.Add(f.b); bverts.Add(f.c); }
            worstDeg = 180;
            Index4i wt = default;
            foreach (Index4i t in m.Tets) {
                double q = TetMeshImprover.Quality(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]);
                if (q < worstDeg) { worstDeg = q; wt = t; }
            }
            shape = TetMeshImprover.Shape(m.Vertices[wt.a], m.Vertices[wt.b], m.Vertices[wt.c], m.Vertices[wt.d]);
            return (bverts.Contains(wt.a) ? 1 : 0) + (bverts.Contains(wt.b) ? 1 : 0)
                 + (bverts.Contains(wt.c) ? 1 : 0) + (bverts.Contains(wt.d) ? 1 : 0);
        }

        [Theory]
        [InlineData("sphere")]
        [InlineData("box")]
        public void OffDefault_AndAlreadyPassingMeshes_AreBitIdenticalWithZeroCompoundWork(string shape)
        {
            DMesh3 input = TetMeshingStage2Tests.Input(shape);
            var def = new MeshTetrahedralization(input);
            Assert.Equal(0, def.RescueCompoundPasses);
            Assert.True(def.Compute());

            var zero = new MeshTetrahedralization(input) { RescueCompoundPasses = 0 };
            var neg = new MeshTetrahedralization(input) { RescueCompoundPasses = -3 };
            var on = new MeshTetrahedralization(input) { RescueCompoundPasses = 4 };
            Assert.True(zero.Compute());
            Assert.True(neg.Compute());
            Assert.True(on.Compute());

            AssertValidClosedFinite(on.Result);
            Assert.True(TetMeshQuality.Measure(def.Result).MinDihedral.Worst >= 10);
            AssertBitIdentical(def.Result, zero.Result);
            AssertBitIdentical(def.Result, neg.Result);
            AssertBitIdentical(def.Result, on.Result);
            Assert.Equal(def.Counts, zero.Counts);
            Assert.Equal(def.Counts, neg.Counts);
            Assert.Equal(def.Counts, on.Counts);
            Assert.False(on.Counts.ContainsKey("improve_rescue_compound_passes"));
        }

        [Fact]
        public void Regime1_InteriorNeedleTwoVertexSaddle_ResolvedByCompoundRescue()
        {
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);
            AssertValidClosedFinite(m);

            var plain = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true };
            plain.Run();
            TetMesh3 rPlain = plain.Result();
            int nbv = WorstTetBoundaryVertexCount(rPlain, out double qPlain, out string shape);
            Assert.True(qPlain < 10.0, "expected standard rescue to stall below 10 deg, got " + qPlain);
            Assert.Equal(2, nbv);
            Assert.Equal("needle", shape);

            var comp = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 4 };
            comp.Run();
            TetMesh3 rComp = comp.Result();
            AssertValidClosedFinite(rComp);
            double qComp = TetMeshQuality.Measure(rComp).MinDihedral.Worst;
            Assert.True(qComp >= 10.0, qPlain + " -> " + qComp);
            Assert.True(comp.Counts["rescue_compound_accepted"] > 0);
            // Boundary vertices did not move (no InputTree / fixed boundary)
            for (int i = 0; i < 12; ++i) Assert.Contains(m.Vertices[i], rComp.Vertices);
        }

        [Fact]
        public void Regime1_ContractionSeedOnly_ImprovesStalledInteriorNeedle()
        {
            // Exercises the contraction-seed path directly (Insertion = false, Contraction = true): kills "skip contraction seeds".
            TetMesh3 m = HourglassV2Needle(0.30, 1.35, 0.075);
            AssertValidClosedFinite(m);

            var plain = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = false, Contraction = true };
            plain.Run();
            double qPlain = TetMeshQuality.Measure(plain.Result()).MinDihedral.Worst;
            Assert.True(qPlain < 10.0, "expected plain stall, got " + qPlain);

            var comp = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = false, Contraction = true, RescueCompoundPasses = 4 };
            comp.Run();
            TetMesh3 rComp = comp.Result();
            AssertValidClosedFinite(rComp);
            double qComp = TetMeshQuality.Measure(rComp).MinDihedral.Worst;
            Assert.True(qComp > qPlain + 0.1, qPlain + " -> " + qComp);
            Assert.True(comp.Counts["rescue_compound_accepted"] > 0);
        }

        [Fact]
        public void Regime2_AllBoundaryV4Needle_ResolvedByCompoundRescue()
        {
            var (m, tree) = AllBoundaryV4Needle();
            AssertValidClosedFinite(m);

            var plain = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150,
                InputTree = tree, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true
            };
            plain.Run();
            TetMesh3 rPlain = plain.Result();
            int nbv = WorstTetBoundaryVertexCount(rPlain, out double qPlain, out string shape);
            Assert.True(qPlain < 10.0, "expected standard rescue to stall below 10 deg, got " + qPlain);
            Assert.Equal(4, nbv);
            Assert.Equal("needle", shape);

            var comp = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150,
                InputTree = tree, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4
            };
            comp.Run();
            TetMesh3 rComp = comp.Result();
            AssertValidClosedFinite(rComp);
            double qComp = TetMeshQuality.Measure(rComp).MinDihedral.Worst;
            Assert.True(qComp >= 10.0, qPlain + " -> " + qComp);
            Assert.True(comp.Counts["rescue_compound_accepted"] > 0);
            Assert.True(comp.MaxDisplacement() <= 1e-4 + 1e-12);
        }

        [Fact]
        public void FullRollback_WhenNoCompoundStepImproves_IsBitIdenticalToOff()
        {
            // 1. Direct TetMeshImprover rollback on Regime 1 (interior splits + contractions) with zero local follow-up:
            //    every seed mutates the mesh and dips below old, so every candidate must roll back bit-for-bit including internal state.
            TetMesh3 m1 = HourglassV2Needle(0.30, 1.40, 0.07);
            var off1 = new TetMeshImprover(m1) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, SmoothIterations = 0 };
            off1.Run();
            var on1 = new TetMeshImprover(m1) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 2, RescueCompoundLocalPasses = 0, SmoothIterations = 0
            };
            on1.Run();
            Assert.True(on1.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on1.Counts["rescue_compound_accepted"]);
            Assert.Equal(off1.StateForTest(), on1.StateForTest());
            AssertBitIdentical(off1.Result(), on1.Result());
            AssertStandardCountsEqual(off1.Counts, on1.Counts);

            // 2. Direct TetMeshImprover rollback on Regime 2 (boundary split + grid + bfaces + vfaces + slideMargin):
            var (m2, tree2) = AllBoundaryV4Needle();
            var off2 = new TetMeshImprover(m2) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150,
                InputTree = tree2, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true, SmoothIterations = 0
            };
            off2.Run();
            var on2 = new TetMeshImprover(m2) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150,
                InputTree = tree2, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true,
                RescueCompoundPasses = 2, RescueCompoundLocalPasses = 0, SmoothIterations = 0
            };
            on2.Run();
            Assert.True(on2.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on2.Counts["rescue_compound_accepted"]);
            Assert.Equal(off2.StateForTest(), on2.StateForTest());
            AssertBitIdentical(off2.Result(), on2.Result());
            AssertStandardCountsEqual(off2.Counts, on2.Counts);

            // 3. Natural full-settings rollback (default SmoothIterations = 8, RescueCompoundLocalPasses = 8):
            //    a 7-vertex flattened octahedron with one interior vertex and fixed ~2.8 deg boundary dihedral (no valid
            //    triangulation of that fixed boundary can exceed ~5.7 deg, and at equilibrium no split/contract helps).
            var v3 = new List<Vector3d> {
                new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, 0, 0.05), new Vector3d(0, 0, -0.05), new Vector3d(0, 0, 0)
            };
            var t3 = new List<Index4i>();
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                t3.Add(new Index4i(i, j, 4, 6));
                t3.Add(new Index4i(j, i, 5, 6));
            }
            TetMesh3 m3 = OrientedMesh(v3, t3);
            var off3 = new TetMeshImprover(m3) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true };
            off3.Run();
            var on3 = new TetMeshImprover(m3) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 2 };
            on3.Run();
            Assert.True(on3.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on3.Counts["rescue_compound_accepted"]);
            Assert.Equal(off3.StateForTest(), on3.StateForTest());
            AssertBitIdentical(off3.Result(), on3.Result());
            AssertStandardCountsEqual(off3.Counts, on3.Counts);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SimilarityInvariance_AndPow2ScalesBitForBit(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 input = TetMeshingStage2Tests.Torus(24, 10, 1.0, 0.18);
            var a = MakeTorusJob(input, 2);
            Assert.True(a.Compute());
            Assert.True(a.Counts["improve_rescue_compound_accepted"] > 0);
            Assert.True(TetMeshQuality.Measure(a.Result).MinDihedral.Worst >= 22.0);

            var b = MakeTorusJob(Invariance.Transformed(input, s), 2);
            Assert.True(b.Compute());
            TetMeshingStage2Tests.Invariants(b);
            AssertValidClosedFinite(b.Result);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                Assert.Equal(a.Result.BoundaryTriangles, b.Result.BoundaryTriangles);
                Assert.Equal(a.Result.Vertices.Count, b.Result.Vertices.Count);
                for (int i = 0; i < a.Result.Vertices.Count; ++i)
                    Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            }
        }
        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Fact]
        public void Reuse_OnOffOn_MatchesFreshInstancesBitForBit()
        {
            DMesh3 input = TetMeshingStage2Tests.Torus(24, 10, 1.0, 0.18);
            var freshOff = MakeTorusJob(input, 0);
            Assert.True(freshOff.Compute());

            var tm = MakeTorusJob(input, 2);
            Assert.True(tm.Compute());
            AssertValidClosedFinite(tm.Result);
            Assert.True(tm.Counts["improve_rescue_compound_accepted"] > 0);
            Assert.True(TetMeshQuality.Measure(tm.Result).MinDihedral.Worst > TetMeshQuality.Measure(freshOff.Result).MinDihedral.Worst);
            TetMesh3 firstOn = tm.Result;
            var firstOnCounts = new Dictionary<string, long>(tm.Counts);

            tm.RescueCompoundPasses = 0;
            Assert.True(tm.Compute());
            AssertBitIdentical(freshOff.Result, tm.Result);
            Assert.Equal(freshOff.Counts, tm.Counts);
            Assert.False(tm.Counts.ContainsKey("improve_rescue_compound_passes"));

            tm.RescueCompoundPasses = 2;
            Assert.True(tm.Compute());
            AssertBitIdentical(firstOn, tm.Result);
            Assert.Equal(firstOnCounts, tm.Counts);
        }

        [Fact]
        public void Determinism_RepeatedRunsAndMaxThreads_BitForBit()
        {
            DMesh3 input = TetMeshingStage2Tests.Torus(24, 10, 1.0, 0.18);
            var serial = MakeTorusJob(input, 2);
            serial.MaxThreads = 1;
            Assert.True(serial.Compute());
            AssertValidClosedFinite(serial.Result);
            Assert.True(serial.Counts["improve_rescue_compound_accepted"] > 0);

            foreach (int threads in new[] { 1, 0, 2, 4 }) {
                var run = MakeTorusJob(input, 2);
                run.MaxThreads = threads;
                Assert.True(run.Compute());
                AssertBitIdentical(serial.Result, run.Result);
                Assert.Equal(serial.Counts, run.Counts);
            }
        }

        [Fact]
        public void WorkCapAndCancel_BoundCompoundRescueCleanly()
        {
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);

            // 1. Measure baseline visits of standard rescue, then cap MaxVisits right after standard rescue + 1 compound visit.
            var plain = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true };
            plain.Run();
            long baseVisits = plain.Visits;
            double qPlain = TetMeshQuality.Measure(plain.Result()).MinDihedral.Worst;

            var capped = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4, MaxVisits = baseVisits + 1
            };
            capped.Run();
            AssertValidClosedFinite(capped.Result());
            Assert.Equal(1, capped.Counts["work_cap_reached"]);
            Assert.True(capped.Visits <= baseVisits + 1);
            // Rolling back on budget exhaustion must never leave a degraded mesh.
            Assert.True(TetMeshQuality.Measure(capped.Result()).MinDihedral.Worst >= qPlain);

            // 2. CancelF firing mid-compound-trial rolls back the dipped trial cleanly.
            bool cancel = false;
            int checks = 0;
            var cancelled = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4,
                CancelF = () => {
                    checks++;
                    if (checks > 200) cancel = true;
                    return cancel;
                }
            };
            cancelled.Run();
            AssertValidClosedFinite(cancelled.Result());
            Assert.True(TetMeshQuality.Measure(cancelled.Result()).MinDihedral.Worst >= qPlain - 1e-12);
        }

        [Fact]
        public void MaxDihedralGuard_PreservedByCompoundRescue()
        {
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);
            var off = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxDihedralDegrees = 155, MaxDihedralGuard = true,
                MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true
            };
            off.Run();
            double offMin = TetMeshQuality.Measure(off.Result()).MinDihedral.Worst;

            var on = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxDihedralDegrees = 155, MaxDihedralGuard = true,
                MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4
            };
            on.Run();
            TetMesh3 rOn = on.Result();
            AssertValidClosedFinite(rOn);
            double onMin = TetMeshQuality.Measure(rOn).MinDihedral.Worst;
            Assert.True(onMin >= Math.Min(10.0, offMin) - 1e-12, offMin + " -> " + onMin);
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Rescue-only transactional compound passes (MeshTetrahedralization.RescueCompoundPasses, default 4, guarded by
    /// RescueCompoundMaxBadTets, default 4; Klingner and Shewchuk 2007, sec. 4.2-4.3; issue #2362, TET_MESHING.md section 17.21).
    /// Covers: default/off-value bit-identity (including negative when bad tets remain), zero work when standard rescue already
    /// reaches the target, exact guard boundary (4 vs 5 bad tets, plus opt-in 0/-1 above 4 and public MeshTetrahedralization
    /// tests on both sides of the guard), exact full rollback when no compound step improves (including hidden-state check via
    /// second Run), procedural reproducers for both regimes (interior needle with 2-vertex saddle v2 and all-boundary v4 needle),
    /// contraction-seed path, Similarity.All() invariance with 2^k bit-identity, reuse, determinism across MaxThreads,
    /// deterministic mid-trial CancelF rollback + post-cancel reuse, MaxVisits bounds, 3-size non-super-linear work growth
    /// (Class 14), and MaxDihedralGuard + MaxDihedralStaged preservation.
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

        // Dyadic k-gon (k = 4 or 5) hourglass double-frustum with k central interior v2 needle tets (u, w, m_i, m_{i+1}).
        // Exact binary coordinates avoid libm trig differences across platforms.
        static TetMesh3 HourglassV2NeedleN(int k, double hx = 0.90, double s = 1.40, double dx = 0.07)
        {
            (double y, double z)[] ring = k == 4
                ? new[] { (-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0) }
                : new[] { (1.375, 0.0), (0.375, 1.375), (-1.125, 0.875), (-1.125, -0.875), (0.375, -1.375) };
            Assert.Equal(k, ring.Length);
            var v = new List<Vector3d>(3 * k + 2);
            for (int i = 0; i < k; ++i) v.Add(new Vector3d(-hx, s * ring[i].y, s * ring[i].z));
            for (int i = 0; i < k; ++i) v.Add(new Vector3d(hx, s * ring[i].y, s * ring[i].z));
            for (int i = 0; i < k; ++i) v.Add(new Vector3d(0, ring[i].y, ring[i].z));
            int u = 3 * k, w = 3 * k + 1;
            v.Add(new Vector3d(-dx, 0, 0));
            v.Add(new Vector3d(dx, 0, 0));
            var tets = new List<Index4i>(7 * k - 4);
            for (int i = 1; i < k - 1; ++i) {
                tets.Add(new Index4i(0, i, i + 1, u));
                tets.Add(new Index4i(k, k + i + 1, k + i, w));
            }
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                int l0 = i, l1 = j, r0 = k + i, r1 = k + j, m0 = 2 * k + i, m1 = 2 * k + j;
                tets.Add(new Index4i(u, w, m0, m1));
                tets.Add(new Index4i(l0, l1, m1, u));
                tets.Add(new Index4i(l0, m1, m0, u));
                tets.Add(new Index4i(m0, m1, r1, w));
                tets.Add(new Index4i(m0, r1, r0, w));
            }
            return OrientedMesh(v, tets);
        }

        static int CountBadTets(TetMesh3 m, double floorDeg)
        {
            int n = 0;
            foreach (Index4i t in m.Tets)
                if (TetMeshImprover.Quality(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]) < floorDeg) n++;
            return n;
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

        // Connected nx x 1 x 1 thin bar (6 * nx tets, fixed boundary, height h = 0.04) where B = O(T) bad tets remain < 10 deg.
        static TetMesh3 ThinBarGrid(int nx, double h = 0.04)
        {
            var v = new List<Vector3d>();
            int idx(int ix, int iy, int iz) => (iz * 2 + iy) * (nx + 1) + ix;
            for (int iz = 0; iz <= 1; ++iz)
                for (int iy = 0; iy <= 1; ++iy)
                    for (int ix = 0; ix <= nx; ++ix)
                        v.Add(new Vector3d(ix, iy, iz * h));
            var tets = new List<Index4i>(6 * nx);
            for (int ix = 0; ix < nx; ++ix) {
                int v0 = idx(ix, 0, 0), v1 = idx(ix + 1, 0, 0), v2 = idx(ix + 1, 1, 0), v3 = idx(ix, 1, 0);
                int v4 = idx(ix, 0, 1), v5 = idx(ix + 1, 0, 1), v6 = idx(ix + 1, 1, 1), v7 = idx(ix, 1, 1);
                tets.Add(new Index4i(v0, v1, v2, v6));
                tets.Add(new Index4i(v0, v2, v3, v6));
                tets.Add(new Index4i(v0, v3, v7, v6));
                tets.Add(new Index4i(v0, v7, v4, v6));
                tets.Add(new Index4i(v0, v4, v5, v6));
                tets.Add(new Index4i(v0, v5, v1, v6));
            }
            return OrientedMesh(v, tets);
        }

        // Procedural torus where standard rescue leaves a bad tet below 22 deg and compound rescue resolves it.
        static MeshTetrahedralization MakeTorusJob(DMesh3 input, int compoundPasses) => new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
            RelativeAlpha = 12,
            RelativeOffset = 200,
            SliverDihedralDegrees = 22,
            ImprovePasses = 5,
            RescuePasses = 5,
            RescueCompoundPasses = compoundPasses
        };

        static TetMesh3 ScaleMesh(TetMesh3 m, double scale)
        {
            var r = new TetMesh3();
            foreach (Vector3d p in m.Vertices) r.Vertices.Add(scale * p);
            foreach (Index4i t in m.Tets) r.Tets.Add(t);
            foreach (Index3i f in m.BoundaryTriangles) r.BoundaryTriangles.Add(f);
            return r;
        }

        // Connected nx x ny x 1 thin slab with inset InputTree for boundary-smoothing and interior-smoothing rollback tests.
        static (TetMesh3 mesh, DMeshAABBTree3 inputTree) ThinBoxWithInsetTree(double L, double W, double h)
        {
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

        static readonly HashSet<string> CompoundCountKeys = new HashSet<string> {
            "rescue_compound_passes", "rescue_compound_attempts", "rescue_compound_accepted",
            "improve_rescue_compound_passes", "improve_rescue_compound_attempts", "improve_rescue_compound_accepted"
        };

        static void AssertStandardCountsEqual(Dictionary<string, long> offCounts, Dictionary<string, long> onCounts)
        {
            foreach (var kv in offCounts) {
                Assert.True(onCounts.TryGetValue(kv.Key, out long v), "missing key " + kv.Key);
                Assert.Equal(kv.Value, v);
            }
            foreach (string k in onCounts.Keys)
                Assert.True(offCounts.ContainsKey(k) || CompoundCountKeys.Contains(k), "unexpected extra count key " + k);
        }

        static void AssertNoBoundarySelfIntersectionOrInputTouch(TetMesh3 m, DMeshAABBTree3 inputTree)
        {
            var tris = m.BoundaryTriangles;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i ia = tris[i];
                var A = new Triangle3d(m.Vertices[ia.a], m.Vertices[ia.b], m.Vertices[ia.c]);
                Assert.False(MeshTetrahedralization.Refiner.TetTouchesMesh(inputTree, A.V0, A.V1, A.V2, A.V0));
                for (int j = i + 1; j < tris.Count; ++j) {
                    Index3i ib = tris[j];
                    var B = new Triangle3d(m.Vertices[ib.a], m.Vertices[ib.b], m.Vertices[ib.c]);
                    Assert.False(TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, ib, ref B));
                }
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
        public void DefaultAndOffValues_OnAlreadyPassingMeshes_AreBitIdenticalWithZeroCompoundWork(string shape)
        {
            DMesh3 input = TetMeshingStage2Tests.Input(shape);
            var def = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false };
            Assert.Equal(4, def.RescueCompoundPasses);
            Assert.Equal(4, def.RescueCompoundMaxBadTets);
            Assert.True(def.Compute());

            var zero = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescueCompoundPasses = 0 };
            var neg = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescueCompoundPasses = -3 };
            var uncapped = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 0 };
            Assert.True(zero.Compute());
            Assert.True(neg.Compute());
            Assert.True(uncapped.Compute());

            AssertValidClosedFinite(def.Result);
            Assert.True(TetMeshQuality.Measure(def.Result).MinDihedral.Worst >= 10);
            AssertBitIdentical(def.Result, zero.Result);
            AssertBitIdentical(def.Result, neg.Result);
            AssertBitIdentical(def.Result, uncapped.Result);
            Assert.Equal(def.Counts, zero.Counts);
            Assert.Equal(def.Counts, neg.Counts);
            Assert.Equal(def.Counts, uncapped.Counts);
            Assert.False(def.Counts.ContainsKey("improve_rescue_compound_passes"));
            Assert.False(uncapped.Counts.ContainsKey("improve_rescue_compound_passes"));
        }

        [Fact]
        public void GuardThreshold_ExactBoundaryFourVsFive_RunsAtFourAndSkipsAtFive()
        {
            // At the guard (bad == 4, cap == 4): tall-cap HourglassV2NeedleN(4, hx: 0.9) has exactly 4 bad central needle
            // tets (< 10 deg); cap == 4 runs compound rescue and resolves them past 10 deg, while cap == 3 skips bit-for-bit.
            TetMesh3 m4 = HourglassV2NeedleN(4, 0.90, 1.40, 0.07);
            AssertValidClosedFinite(m4);
            Assert.Equal(4, CountBadTets(m4, 10.0));
            var off4 = new TetMeshImprover(m4) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                RescueCompoundPasses = 0
            };
            off4.Run();
            Assert.Equal(4, CountBadTets(off4.Result(), 10.0));

            var atCap4 = new TetMeshImprover(m4) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 4
            };
            atCap4.Run();
            AssertValidClosedFinite(atCap4.Result());
            Assert.True(atCap4.Counts["rescue_compound_accepted"] > 0);
            Assert.True(TetMeshQuality.Measure(atCap4.Result()).MinDihedral.Worst >= 10.0);

            var belowCap3 = new TetMeshImprover(m4) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 3
            };
            belowCap3.Run();
            Assert.False(belowCap3.Counts.ContainsKey("rescue_compound_passes"));
            AssertBitIdentical(off4.Result(), belowCap3.Result());
            Assert.Equal(off4.FullRollbackStateForTest(), belowCap3.FullRollbackStateForTest());
            Assert.Equal(off4.Counts, belowCap3.Counts);

            // Just above the guard (bad == 5, cap == 4): tall-cap HourglassV2NeedleN(5, hx: 0.9) has exactly 5 bad central
            // needle tets (< 10 deg); cap == 4 skips compound rescue bit-for-bit, while opt-in cap == 0, -1, and 5 all run it.
            TetMesh3 m5 = HourglassV2NeedleN(5, 0.90, 1.40, 0.07);
            AssertValidClosedFinite(m5);
            Assert.Equal(5, CountBadTets(m5, 10.0));
            var off5 = new TetMeshImprover(m5) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                RescueCompoundPasses = 0
            };
            off5.Run();
            Assert.Equal(5, CountBadTets(off5.Result(), 10.0));

            var guarded5 = new TetMeshImprover(m5) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4, RescueCompoundMaxBadTets = 4
            };
            guarded5.Run();
            Assert.False(guarded5.Counts.ContainsKey("rescue_compound_passes"));
            AssertBitIdentical(off5.Result(), guarded5.Result());
            Assert.Equal(off5.FullRollbackStateForTest(), guarded5.FullRollbackStateForTest());
            Assert.Equal(off5.Counts, guarded5.Counts);

            foreach (int optInCap in new[] { 0, -1, 5 }) {
                var optIn5 = new TetMeshImprover(m5) {
                    TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0, Insertion = true, Contraction = true,
                    RescueCompoundPasses = 4, RescueCompoundMaxBadTets = optInCap
                };
                optIn5.Run();
                AssertValidClosedFinite(optIn5.Result());
                Assert.True(optIn5.Counts["rescue_compound_accepted"] > 0, "cap=" + optInCap);
                Assert.True(TetMeshQuality.Measure(optIn5.Result()).MinDihedral.Worst >= 10.0, "cap=" + optInCap);
            }
        }

        [Fact]
        public void MeshTetrahedralization_DefaultGuard_RunsAtMostFourBadTets_SkipsAboveFour_AndOptInRunsAboveFour()
        {
            DMesh3 input = TetMeshingStage2Tests.Torus(24, 10, 1.0, 0.18);

            // Side 1 (<= 4 bad tets after standard rescue): default RescueCompoundPasses = 4 and RescueCompoundMaxBadTets = 4
            // run compound rescue and resolve the stalled tet past 22 deg.
            var lowOff = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 5, RescuePasses = 5, RescueCompoundPasses = 0
            };
            Assert.True(lowOff.Compute());
            int lowBad = CountBadTets(lowOff.Result, 22.0);
            Assert.InRange(lowBad, 1, 4);

            var lowDef = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 5, RescuePasses = 5
            };
            Assert.Equal(4, lowDef.RescueCompoundPasses);
            Assert.Equal(4, lowDef.RescueCompoundMaxBadTets);
            Assert.True(lowDef.Compute());
            AssertValidClosedFinite(lowDef.Result);
            Assert.True(lowDef.Counts["improve_rescue_compound_accepted"] > 0);
            Assert.True(TetMeshQuality.Measure(lowDef.Result).MinDihedral.Worst >= 22.0);

            // Side 2 (> 4 bad tets after standard rescue): with ImprovePasses = 0, RescuePasses = 0, many tets stay below
            // 22 deg; default RescueCompoundMaxBadTets = 4 skips compound rescue bit-for-bit (zero compound work), while
            // opt-in RescueCompoundMaxBadTets = 0 / -1 runs compound rescue.
            var highOff = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 0, RescuePasses = 0, RescueCompoundPasses = 0
            };
            Assert.True(highOff.Compute());
            int highBad = CountBadTets(highOff.Result, 22.0);
            Assert.True(highBad > 4, "expected > 4 bad tets, got " + highBad);

            var highDef = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 0, RescuePasses = 0
            };
            Assert.True(highDef.Compute());
            AssertValidClosedFinite(highDef.Result);
            Assert.False(highDef.Counts.ContainsKey("improve_rescue_compound_passes"));
            AssertBitIdentical(highOff.Result, highDef.Result);
            Assert.Equal(highOff.Counts, highDef.Counts);

            var highOptIn0 = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 0, RescuePasses = 0, RescueCompoundPasses = 1, RescueCompoundMaxBadTets = 0
            };
            Assert.True(highOptIn0.Compute());
            AssertValidClosedFinite(highOptIn0.Result);
            Assert.True(highOptIn0.Counts["improve_rescue_compound_passes"] > 0);
            Assert.True(highOptIn0.Counts["improve_rescue_compound_attempts"] > 0);

            var highOptInNeg = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 12, RelativeOffset = 200, SliverDihedralDegrees = 22,
                ImprovePasses = 0, RescuePasses = 0, RescueCompoundPasses = 1, RescueCompoundMaxBadTets = -1
            };
            Assert.True(highOptInNeg.Compute());
            AssertBitIdentical(highOptIn0.Result, highOptInNeg.Result);
            Assert.Equal(highOptIn0.Counts, highOptInNeg.Counts);

            // Reuse on the same instance toggling RescueCompoundMaxBadTets (4 -> 0 -> 4) matches fresh runs bit-for-bit.
            highDef.RescueCompoundPasses = 1;
            highDef.RescueCompoundMaxBadTets = 0;
            Assert.True(highDef.Compute());
            AssertBitIdentical(highOptIn0.Result, highDef.Result);
            Assert.Equal(highOptIn0.Counts, highDef.Counts);

            highDef.RescueCompoundMaxBadTets = 4;
            Assert.True(highDef.Compute());
            AssertBitIdentical(highOff.Result, highDef.Result);
            Assert.Equal(highOff.Counts, highDef.Counts);
        }

        [Fact]
        public void NegativeRescueCompoundPasses_WhenBadTetsRemain_IsBitIdenticalToZero()
        {
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);
            var z = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 0 };
            var neg = new TetMeshImprover(m) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = -2 };
            z.Run();
            neg.Run();
            Assert.True(TetMeshQuality.Measure(z.Result()).MinDihedral.Worst < 10.0);
            AssertBitIdentical(z.Result(), neg.Result());
            Assert.Equal(z.StateForTest(), neg.StateForTest());
            Assert.Equal(z.Counts, neg.Counts);
            Assert.False(neg.Counts.ContainsKey("rescue_compound_passes"));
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
            AssertNoBoundarySelfIntersectionOrInputTouch(rComp, tree);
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
            Assert.Equal(1, on1.Counts["rescue_compound_passes"]);
            Assert.True(on1.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on1.Counts["rescue_compound_accepted"]);
            Assert.Equal(off1.FullRollbackStateForTest(), on1.FullRollbackStateForTest());
            AssertBitIdentical(off1.Result(), on1.Result());
            AssertStandardCountsEqual(off1.Counts, on1.Counts);

            // 2. Direct TetMeshImprover rollback on Regime 2 (boundary split with pre-built grid cell0 != 0, gridAppends, bfaces, boundaryFaces, vfaces, slideMargin):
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
            Assert.Equal(1, on2.Counts["rescue_compound_passes"]);
            Assert.True(on2.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on2.Counts["rescue_compound_accepted"]);
            Assert.Equal(off2.FullRollbackStateForTest(), on2.FullRollbackStateForTest());
            AssertBitIdentical(off2.Result(), on2.Result());
            AssertStandardCountsEqual(off2.Counts, on2.Counts);

            // 2b. Same boundary split rollback when cell0 == 0 before compound rescue (MaxPasses = 0, RescuePasses = 0):
            //     verifies lazy boundary grid is reset back to cell == 0 / empty grid on rollback (kills M29).
            var off2Zero = new TetMeshImprover(m2) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                InputTree = tree2, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true, SmoothIterations = 0
            };
            off2Zero.Run();
            var on2Zero = new TetMeshImprover(m2) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                InputTree = tree2, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = true,
                RescueCompoundPasses = 2, RescueCompoundLocalPasses = 0, SmoothIterations = 0
            };
            on2Zero.Run();
            Assert.Equal(1, on2Zero.Counts["rescue_compound_passes"]);
            Assert.True(on2Zero.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on2Zero.Counts["rescue_compound_accepted"]);
            Assert.Equal(off2Zero.FullRollbackStateForTest(), on2Zero.FullRollbackStateForTest());
            AssertBitIdentical(off2Zero.Result(), on2Zero.Result());
            AssertStandardCountsEqual(off2Zero.Counts, on2Zero.Counts);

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
            Assert.Equal(1, on3.Counts["rescue_compound_passes"]);
            Assert.True(on3.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on3.Counts["rescue_compound_accepted"]);
            Assert.Equal(off3.FullRollbackStateForTest(), on3.FullRollbackStateForTest());
            AssertBitIdentical(off3.Result(), on3.Result());
            AssertStandardCountsEqual(off3.Counts, on3.Counts);

            // 3b. Run m3 to equilibrium with Insertion = false (so splitFailed is empty), then enable Insertion = true
            //     for compound rescue only: local_hill_climb invokes try_split_tet and fails; FullRollbackStateForTest
            //     verifies splitFailed stays empty (kills M17).
            var off3Empty = new TetMeshImprover(m3) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = false, Contraction = true };
            off3Empty.Run();
            off3Empty.Insertion = true;
            off3Empty.MaxPasses = 0; off3Empty.RescuePasses = 0; off3Empty.RescueCompoundPasses = 0;
            off3Empty.Run();

            var on3Empty = new TetMeshImprover(m3) { TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = false, Contraction = true };
            on3Empty.Run();
            on3Empty.Insertion = true;
            on3Empty.MaxPasses = 0; on3Empty.RescuePasses = 0; on3Empty.RescueCompoundPasses = 2;
            on3Empty.Run();
            Assert.Equal(1, on3Empty.Counts["rescue_compound_passes"]);
            Assert.True(on3Empty.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, on3Empty.Counts["rescue_compound_accepted"]);
            Assert.Equal(off3Empty.FullRollbackStateForTest(), on3Empty.FullRollbackStateForTest());
            AssertBitIdentical(off3Empty.Result(), on3Empty.Result());

            // 4. Hidden-state check (ver, slideMargin, splitFailed, qualityCache): a follow-up Run on both off3 and on3
            //    with RescueCompoundPasses = 0 must behave bit-for-bit identically.
            on3.RescueCompoundPasses = 0;
            off3.Run();
            on3.Run();
            Assert.Equal(off3.FullRollbackStateForTest(), on3.FullRollbackStateForTest());
            AssertBitIdentical(off3.Result(), on3.Result());
            Assert.Equal(off3.Counts, on3.Counts);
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
            } else {
                Assert.True(b.Targets.MinDihedralMet, "non-exact similarity failed target: " + b.Targets.WorstMinDihedral);
                Assert.True(TetMeshQuality.Measure(b.Result).MinDihedral.Worst >= 22.0);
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

            // 1. Measure baseline visits of standard rescue.
            var plain = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true
            };
            plain.Run();
            long baseVisits = plain.Visits;
            TetMesh3 rPlain = plain.Result();
            double qPlain = TetMeshQuality.Measure(rPlain).MinDihedral.Worst;

            // 2. Cap MaxVisits right after standard rescue + 1 compound visit.
            var capped = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4, MaxVisits = baseVisits + 1
            };
            capped.Run();
            AssertValidClosedFinite(capped.Result());
            Assert.Equal(1, capped.Counts["work_cap_reached"]);
            Assert.True(capped.Visits <= baseVisits + 1);
            Assert.True(TetMeshQuality.Measure(capped.Result()).MinDihedral.Worst >= qPlain);

            // 3. Deterministic mid-trial cancellation: fire CancelF once inside the first seeded compound trial's local_hill_climb
            //    (Visits > baseVisits + 2), verify exact rollback (bit-identical to plain), then reuse the same instance with CancelF cleared.
            bool cancel = false;
            TetMeshImprover cancelled = null;
            cancelled = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 4,
                CancelF = () => {
                    if (cancelled.Visits >= baseVisits + 3) cancel = true;
                    return cancel;
                }
            };
            cancelled.Run();
            Assert.True(cancel, "expected CancelF to trigger inside compound rescue");
            Assert.True(cancelled.Counts["rescue_compound_attempts"] > 0, "expected a seeded compound trial before cancel");
            Assert.Equal(0, cancelled.Counts["rescue_compound_accepted"]);
            Assert.Equal(plain.FullRollbackStateForTest(), cancelled.FullRollbackStateForTest());
            AssertBitIdentical(rPlain, cancelled.Result());
            AssertStandardCountsEqual(plain.Counts, cancelled.Counts);

            // Post-cancel reuse on the same instance must cleanly resolve to >= 10 deg.
            cancelled.CancelF = () => false;
            cancelled.Run();
            AssertValidClosedFinite(cancelled.Result());
            Assert.True(TetMeshQuality.Measure(cancelled.Result()).MinDihedral.Worst >= 10.0);

            // 4. Post-hill-climb cancellation on a trial that WOULD be accepted (kills dropping !CancelF() before compound_improved, M18):
            //    probe finds the exact Visit count of the first accepting trial with RescueCompoundLocalPasses = 0 (so local_hill_climb
            //    makes 0 CancelF calls, and the very next CancelF call after the seed is the accept check in try_compound_tet).
            var (mB, treeB) = AllBoundaryV4Needle();
            var probeAccept = new TetMeshImprover(mB) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                InputTree = treeB, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = false,
                RescueCompoundPasses = 1, RescueCompoundLocalPasses = 0
            };
            probeAccept.Run();
            Assert.True(probeAccept.Counts["rescue_compound_accepted"] > 0, "expected single-seed accept with local passes = 0");
            // Find the exact first seed visit that accepts by capping MaxVisits = 1..probeAccept.Visits.
            long firstAcceptVisit = 0;
            for (long cap = 1; cap <= probeAccept.Visits; ++cap) {
                var p = new TetMeshImprover(mB) {
                    TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                    InputTree = treeB, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = false,
                    RescueCompoundPasses = 1, RescueCompoundLocalPasses = 0, MaxVisits = cap
                };
                p.Run();
                if (p.Counts["rescue_compound_accepted"] > 0) { firstAcceptVisit = cap; break; }
            }
            Assert.True(firstAcceptVisit > 0, "expected to locate accepting seed visit");

            var baselineB = new TetMeshImprover(mB) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                InputTree = treeB, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = false,
                RescueCompoundPasses = 0
            };
            baselineB.Run();

            TetMeshImprover cancelAtAccept = null;
            cancelAtAccept = new TetMeshImprover(mB) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                InputTree = treeB, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = false,
                RescueCompoundPasses = 1, RescueCompoundLocalPasses = 0,
                CancelF = () => cancelAtAccept.Visits >= firstAcceptVisit
            };
            cancelAtAccept.Run();
            Assert.True(cancelAtAccept.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, cancelAtAccept.Counts["rescue_compound_accepted"]);
            Assert.Equal(baselineB.FullRollbackStateForTest(), cancelAtAccept.FullRollbackStateForTest());
            AssertBitIdentical(baselineB.Result(), cancelAtAccept.Result());
        }

        [Fact]
        public void WorkGrowth_ThreeMeshSizes_IsNonSuperLinear_AndRespectsGlobalCap()
        {
            // Class 14: 3 growing connected thin-bar meshes (24, 48, 96 tets) where B = O(T) unfixable bad tets remain < 10 deg;
            // O(cavity) journal + per-candidate local visit cap keep visits per tet O(1) across sizes instead of O(T^2).
            int[] sizes = { 4, 8, 16 };
            var visitsPerTet = new double[sizes.Length];
            for (int i = 0; i < sizes.Length; ++i) {
                TetMesh3 bar = ThinBarGrid(sizes[i], 0.04);
                AssertValidClosedFinite(bar);
                var imp = new TetMeshImprover(bar) {
                    TargetDegrees = 10, MaxPasses = 1, RescuePasses = 0,
                    Insertion = true, Contraction = true, RescueCompoundPasses = 1
                };
                imp.Run();
                AssertValidClosedFinite(imp.Result());
                Assert.True(imp.Counts["rescue_compound_attempts"] > 0);
                visitsPerTet[i] = (double)imp.Visits / bar.Tets.Count;
            }
            Assert.True(visitsPerTet[2] <= 2.0 * visitsPerTet[0],
                $"non-linear growth: visits/tet = {visitsPerTet[0]:F2}, {visitsPerTet[1]:F2}, {visitsPerTet[2]:F2}");

            // Global cap enforcement on the largest bar.
            TetMesh3 big = ThinBarGrid(16, 0.04);
            long cap = big.Tets.Count * 2;
            var capped = new TetMeshImprover(big) {
                TargetDegrees = 10, MaxPasses = 1, RescuePasses = 0,
                Insertion = true, Contraction = true, RescueCompoundPasses = 1, MaxVisits = cap
            };
            capped.Run();
            AssertValidClosedFinite(capped.Result());
            Assert.Equal(1, capped.Counts["work_cap_reached"]);
            Assert.True(capped.Visits <= cap);
        }

        [Fact]
        public void MaxDihedralGuard_AndStagedMode_PreservedByCompoundRescue()
        {
            // 1. Cap-dominated mesh (min dihedral >= 10 deg, max dihedral > 130 deg):
            TetMesh3 capMesh = HourglassV2Needle(0.40, 1.20, 0.12);
            AssertValidClosedFinite(capMesh);

            var guarded = new TetMeshImprover(capMesh) {
                TargetDegrees = 10, MaxDihedralDegrees = 130, MaxDihedralGuard = true, MaxDihedralStallPasses = 0,
                MaxPasses = 10, RescuePasses = 10, Insertion = true, Contraction = true, RescueCompoundPasses = 2
            };
            guarded.Run();
            TetMesh3 rGuarded = guarded.Result();
            AssertValidClosedFinite(rGuarded);
            double guardedMin = TetMeshQuality.Measure(rGuarded).MinDihedral.Worst;
            Assert.True(guarded.Counts["rescue_compound_attempts"] > 0);
            Assert.True(guardedMin >= 10.0, "guard failed: min dihedral dropped to " + guardedMin);

            var unguarded = new TetMeshImprover(capMesh) {
                TargetDegrees = 10, MaxDihedralDegrees = 130, MaxDihedralGuard = false, MaxDihedralStallPasses = 0,
                MaxPasses = 10, RescuePasses = 10, Insertion = true, Contraction = true, RescueCompoundPasses = 2
            };
            unguarded.Run();
            TetMesh3 rUnguarded = unguarded.Result();
            AssertValidClosedFinite(rUnguarded);
            double unguardedMin = TetMeshQuality.Measure(rUnguarded).MinDihedral.Worst;
            Assert.True(unguarded.Counts["rescue_compound_accepted"] > 0);
            Assert.True(unguardedMin < 10.0, "expected unguarded compound step to trade min below 10 deg, got " + unguardedMin);

            // 1b. Direct compound_improved guard kill-check (M21): on HourglassV2Needle(0.30, 1.40, 0.07) with
            //     MaxDihedralDegrees = 130 and guard on, standard rescue stalls below 10 deg; compound rescue must
            //     NOT allow a dipped seed to trade min dihedral below the pre-trial min for a smaller max dihedral.
            TetMesh3 subFloor = HourglassV2Needle(0.30, 1.40, 0.07);
            var subOff = new TetMeshImprover(subFloor) {
                TargetDegrees = 10, MaxDihedralDegrees = 130, MaxDihedralGuard = true, MaxDihedralStallPasses = 0,
                MaxPasses = 2, RescuePasses = 2, Insertion = true, Contraction = true, RescueCompoundPasses = 0
            };
            subOff.Run();
            double subOffMin = TetMeshQuality.Measure(subOff.Result()).MinDihedral.Worst;
            Assert.True(subOffMin < 10.0, "expected sub-10 deg pre-compound min, got " + subOffMin);

            var subOn = new TetMeshImprover(subFloor) {
                TargetDegrees = 10, MaxDihedralDegrees = 130, MaxDihedralGuard = true, MaxDihedralStallPasses = 0,
                MaxPasses = 2, RescuePasses = 2, Insertion = true, Contraction = true, RescueCompoundPasses = 1,
                RescueCompoundLocalPasses = 2
            };
            subOn.Run();
            AssertValidClosedFinite(subOn.Result());
            double subOnMin = TetMeshQuality.Measure(subOn.Result()).MinDihedral.Worst;
            Assert.True(subOn.Counts["rescue_compound_attempts"] > 0);
            Assert.True(subOnMin >= Math.Min(10.0, subOffMin),
                $"compound_improved guard violated: offMin={subOffMin}, onMin={subOnMin}");

            // 2. MaxDihedralStaged = true with RescueCompoundPasses > 0: phase 1 resolves the needle past 10 deg,
            //    and phase 2 keeps the min-dihedral floor >= 10 deg while accumulating rescue_compound_* counts.
            TetMesh3 needle = HourglassV2Needle(0.30, 1.40, 0.07);
            var staged = new TetMeshImprover(needle) {
                TargetDegrees = 10, MaxDihedralDegrees = 155, MaxDihedralGuard = true, MaxDihedralStaged = true,
                MaxPasses = 10, RescuePasses = 20, Insertion = true, Contraction = true, RescueCompoundPasses = 2
            };
            staged.Run();
            TetMesh3 rStaged = staged.Result();
            AssertValidClosedFinite(rStaged);
            Assert.True(TetMeshQuality.Measure(rStaged).MinDihedral.Worst >= 10.0);
            Assert.True(staged.Counts["rescue_compound_accepted"] > 0);
        }

        [Fact]
        public void Rollback_WithLocalSmoothing_RestoresInteriorAndBoundaryVertexPositions()
        {
            // 1. Interior vertex smoothing rollback (kills M22: SaveVert dropped in try_smooth):
            //    HourglassV2Needle(0.25, 1.6, 0.05) runs local_hill_climb that moves existing interior vertices (< posCount0)
            //    inside a trial; cancelling inside local_hill_climb forces rollback and checks bit-identical restoration.
            TetMesh3 mInt = HourglassV2Needle(0.25, 1.6, 0.05);
            var offInt = new TetMeshImprover(mInt) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 0
            };
            offInt.Run();
            TetMeshImprover onInt = null;
            onInt = new TetMeshImprover(mInt) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true,
                RescueCompoundPasses = 1, RescueCompoundLocalPasses = 4,
                CancelF = () => onInt.Visits >= offInt.Visits + 10
            };
            onInt.Run();
            AssertValidClosedFinite(onInt.Result());
            Assert.True(onInt.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, onInt.Counts["rescue_compound_accepted"]);
            Assert.Equal(offInt.FullRollbackStateForTest(), onInt.FullRollbackStateForTest());
            AssertBitIdentical(offInt.Result(), onInt.Result());

            // 2. Boundary vertex smoothing rollback (kills M23: SaveVert dropped in try_smooth_boundary):
            //    InputTree + BoundarySlideLimit > 0 + RescueCompoundLocalPasses > 0 on a thin box where existing
            //    boundary vertices (< posCount0) slide during local_hill_climb inside a rejected compound trial.
            var (mBnd, treeBnd) = ThinBoxWithInsetTree(3.5, 0.6, 0.08);
            var offBnd = new TetMeshImprover(mBnd) {
                TargetDegrees = 10, MaxPasses = 10, RescuePasses = 10,
                InputTree = treeBnd, BoundarySlideLimit = 0.02, Insertion = true, Contraction = false,
                RescueCompoundPasses = 0
            };
            offBnd.Run();
            // Cancel inside local_hill_climb after boundary smoothing moves an existing boundary vertex (< posCount0)
            // so the trial rolls back and any leaked boundary vertex move fails FullRollbackStateForTest bit-for-bit.
            TetMeshImprover onBnd = null;
            onBnd = new TetMeshImprover(mBnd) {
                TargetDegrees = 10, MaxPasses = 10, RescuePasses = 10,
                InputTree = treeBnd, BoundarySlideLimit = 0.02, Insertion = true, Contraction = false,
                RescueCompoundPasses = 1, RescueCompoundLocalPasses = 4,
                CancelF = () => onBnd.Visits >= offBnd.Visits + 25
            };
            onBnd.Run();
            AssertValidClosedFinite(onBnd.Result());
            Assert.True(onBnd.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(0, onBnd.Counts["rescue_compound_accepted"]);
            Assert.Equal(offBnd.FullRollbackStateForTest(), onBnd.FullRollbackStateForTest());
            AssertBitIdentical(offBnd.Result(), onBnd.Result());
        }

        [Fact]
        public void SeedOrdering_MatchesPinnedLongestSplitAndShortestContract()
        {
            // Direct seed-order check across ALL 24 tets of HourglassV2Needle (includes tets where the shortest
            // interior-incident edge is last in (i, j) order, e.g. tet 5, and tets where the longest edge is last,
            // e.g. tet 4): kills removing either e.Sort() in compound_seeds (M15 split and contraction).
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);
            var imp = new TetMeshImprover(m) { Insertion = true, Contraction = true };
            for (int tid = 0; tid < m.Tets.Count; ++tid) {
                var seeds = imp.CompoundSeedsForTest(tid);
                var splitSeeds = seeds.Where(s => s.isSplit).ToList();
                var contractSeeds = seeds.Where(s => !s.isSplit).ToList();
                Assert.Equal(6, splitSeeds.Count);
                for (int i = 1; i < splitSeeds.Count; ++i) {
                    double dPrev = m.Vertices[splitSeeds[i - 1].a].DistanceSquared(m.Vertices[splitSeeds[i - 1].b]);
                    double dCur = m.Vertices[splitSeeds[i].a].DistanceSquared(m.Vertices[splitSeeds[i].b]);
                    Assert.True(dPrev >= dCur - 1e-12, $"tet {tid} split seeds not longest-first");
                }
                for (int i = 1; i < contractSeeds.Count; ++i) {
                    double dPrev = m.Vertices[contractSeeds[i - 1].a].DistanceSquared(m.Vertices[contractSeeds[i - 1].b]);
                    double dCur = m.Vertices[contractSeeds[i].a].DistanceSquared(m.Vertices[contractSeeds[i].b]);
                    Assert.True(dPrev <= dCur + 1e-12, $"tet {tid} contraction seeds not shortest-first");
                }
            }

            // End-to-end outcome check: seed order decides which trial is accepted on both split and contraction regimes.
            var (mb, treeb) = AllBoundaryV4Needle();
            var splitRun = new TetMeshImprover(mb) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150,
                InputTree = treeb, BoundarySlideLimit = 1e-4, Insertion = true, Contraction = false, RescueCompoundPasses = 4
            };
            splitRun.Run();
            TetMesh3 rSplit = splitRun.Result();
            AssertValidClosedFinite(rSplit);
            Assert.True(TetMeshQuality.Measure(rSplit).MinDihedral.Worst >= 10.0);
            Assert.True(splitRun.Counts["rescue_compound_accepted"] > 0);

            TetMesh3 mc = HourglassV2Needle(0.30, 1.35, 0.075);
            var contractRun = new TetMeshImprover(mc) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = false, Contraction = true, RescueCompoundPasses = 4
            };
            contractRun.Run();
            TetMesh3 rContract = contractRun.Result();
            AssertValidClosedFinite(rContract);
            Assert.True(contractRun.Counts["rescue_compound_accepted"] > 0);
        }

        [Fact]
        public void RescueCompoundMaxLocalVisits_CapsPerCandidateLocalWork()
        {
            // Pin default cap == 128 and assert enforcement on a mesh whose per-candidate local visits exceed the cap (kills M32).
            TetMesh3 probeMesh = HourglassV2Needle(0.30, 1.40, 0.07);
            Assert.Equal(128, new TetMeshImprover(probeMesh).RescueCompoundMaxLocalVisits);

            TetMesh3 bar = ThinBarGrid(8, 0.04);
            var capped = new TetMeshImprover(bar) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                Insertion = true, Contraction = true, RescueCompoundPasses = 1,
                RescueCompoundLocalPasses = 8, RescueCompoundMaxLocalVisits = 4
            };
            capped.Run();
            AssertValidClosedFinite(capped.Result());
            Assert.True(capped.Counts["rescue_compound_attempts"] > 0);

            var uncapped = new TetMeshImprover(bar) {
                TargetDegrees = 10, MaxPasses = 0, RescuePasses = 0,
                Insertion = true, Contraction = true, RescueCompoundPasses = 1,
                RescueCompoundLocalPasses = 8, RescueCompoundMaxLocalVisits = 10000
            };
            uncapped.Run();
            AssertValidClosedFinite(uncapped.Result());
            Assert.True(capped.Visits < uncapped.Visits,
                $"expected RescueCompoundMaxLocalVisits=4 to cut visits: capped={capped.Visits}, uncapped={uncapped.Visits}");

            // Every candidate does 1 seed visit + at most RescueCompoundMaxLocalVisits local visits (plus at most 6 split + 8 contract non-seeding checks per bad tet).
            long maxAllowed = bar.Tets.Count * 14L + capped.Counts["rescue_compound_attempts"] * 4L;
            Assert.True(capped.Visits <= maxAllowed, $"visits {capped.Visits} exceeded cap bound {maxAllowed}");
        }

        [Fact]
        public void QualityCache_InvalidatedAcrossRolledBackTrials_MatchesReferenceHillClimb()
        {
            // Two-trial stale-qualityCache check (kills M5: qualityCache invalidation dropped in rollback_journal):
            // 1. 7-vertex octahedron (+-2,0,0), (0,+-1,0), (0,0,+-1), interior u=6 at origin (initial min dihedral 48.19 deg < 50):
            //    Run 1 splits interior edge (0,6) via SplitPointForTest at 0.5*a + 0.5*b = (1,0,0), so all 4 inner half
            //    tets have min dihedral 54.74 deg >= 50 deg (cached in qualityCache during local_hill_climb), then cancels
            //    and rolls back (restoring ver, tets, free).
            //    Run 2 on the same instance splits the exact same edge (0,6) at 0.05*a + 0.95*b = (0.1,0,0), placing the
            //    exact same (tid, Tet, Vers) in both reused free slots and appended slots, now with true min dihedral
            //    8.05 deg < 50 deg. Without rollback invalidation (M5), scan_quality returns stale 54.74 deg >= 50 deg
            //    and skips visiting those 4 bad tets, diverging in Visits from ReferenceHillClimb = true.
            var vOct = new List<Vector3d> {
                new Vector3d(2, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-2, 0, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, 0, 1), new Vector3d(0, 0, -1), new Vector3d(0, 0, 0)
            };
            var tOct = new List<Index4i>();
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                tOct.Add(new Index4i(i, j, 4, 6));
                tOct.Add(new Index4i(j, i, 5, 6));
            }
            TetMesh3 oct = OrientedMesh(vOct, tOct);

            TetMeshImprover RunTwoTrials(bool referenceMode)
            {
                int splitCalls = 0;
                var imp = new TetMeshImprover(oct) {
                    TargetDegrees = 50, MaxPasses = 0, RescuePasses = 0, MaxRing = 3,
                    Insertion = true, Contraction = false, SmoothIterations = 0,
                    RescueCompoundPasses = 1, RescueCompoundLocalPasses = 1,
                    ReferenceHillClimb = referenceMode,
                    SplitPointForTest = (a, b) => (a.x == 0 && b.x == 0) ? a : (++splitCalls == 1 ? 0.5 * a + 0.5 * b : 0.05 * a + 0.95 * b)
                };
                imp.Run();
                return imp;
            }

            TetMeshImprover cachedOct = RunTwoTrials(false);
            TetMeshImprover refOct = RunTwoTrials(true);
            AssertValidClosedFinite(cachedOct.Result());
            Assert.True(cachedOct.Counts["rescue_compound_attempts"] > 0);
            Assert.Equal(refOct.Visits, cachedOct.Visits);
            AssertBitIdentical(refOct.Result(), cachedOct.Result());
            Assert.Equal(refOct.Counts, cachedOct.Counts);
            Assert.Equal(refOct.FullRollbackStateForTest(), cachedOct.FullRollbackStateForTest());

            // 2. Multi-tet symmetric meshes with both splits and contractions.
            TetMesh3[] meshes = {
                HourglassV2Needle(0.25, 1.6, 0.05),
                ThinBarGrid(4, 0.04)
            };
            for (int i = 0; i < meshes.Length; ++i) {
                var cached = new TetMeshImprover(meshes[i]) {
                    TargetDegrees = 10, MaxPasses = 3, RescuePasses = 3,
                    Insertion = true, Contraction = true, RescueCompoundPasses = 1,
                    RescueCompoundLocalPasses = 3, MaxVisits = 250, ReferenceHillClimb = false
                };
                cached.Run();

                var reference = new TetMeshImprover(meshes[i]) {
                    TargetDegrees = 10, MaxPasses = 3, RescuePasses = 3,
                    Insertion = true, Contraction = true, RescueCompoundPasses = 1,
                    RescueCompoundLocalPasses = 3, MaxVisits = 250, ReferenceHillClimb = true
                };
                reference.Run();

                AssertValidClosedFinite(cached.Result());
                Assert.True(cached.Counts["rescue_compound_attempts"] > 0);
                Assert.Equal(reference.Visits, cached.Visits);
                AssertBitIdentical(reference.Result(), cached.Result());
                Assert.Equal(reference.Counts, cached.Counts);
                Assert.Equal(reference.FullRollbackStateForTest(), cached.FullRollbackStateForTest());
            }
        }

        [Fact]
        public void ExtremePow2Scales_SeedOrderAndRun_AreBitIdentical()
        {
            // Kills M26 (shift scale normalization dropped in compound_seeds):
            // 1. Full Run() bit-identity at extreme 2^+-100 scales (within TetMeshImprover.Quality's 8th-power normal range
            //    from ni.Cross(nj).Length in dih).
            TetMesh3 m = HourglassV2Needle(0.30, 1.40, 0.07);
            var baseRun = new TetMeshImprover(m) {
                TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 4
            };
            baseRun.Run();
            TetMesh3 rBase = baseRun.Result();
            Assert.True(baseRun.Counts["rescue_compound_accepted"] > 0);
            Assert.True(TetMeshQuality.Measure(rBase).MinDihedral.Worst >= 10.0);

            foreach (int exp in new[] { -100, 100 }) {
                double sc = Math.Pow(2, exp);
                var scaledRun = new TetMeshImprover(ScaleMesh(m, sc)) {
                    TargetDegrees = 10, MaxPasses = 50, RescuePasses = 150, Insertion = true, Contraction = true, RescueCompoundPasses = 4
                };
                scaledRun.Run();
                TetMesh3 rScaled = scaledRun.Result();
                Assert.Equal(rBase.Tets, rScaled.Tets);
                Assert.Equal(rBase.BoundaryTriangles, rScaled.BoundaryTriangles);
                Assert.Equal(rBase.Vertices.Count, rScaled.Vertices.Count);
                for (int i = 0; i < rBase.Vertices.Count; ++i)
                    Assert.Equal(sc * rBase.Vertices[i], rScaled.Vertices[i]);
                Assert.Equal(baseRun.Counts, scaledRun.Counts);
            }

            // 2. Seed ordering at extreme 2^+-500, 2^+-550 (where unscaled DistanceSquared overflows to +Infinity or underflows to 0),
            //    and subnormal 2^-1050 (verifies ilogb_pos subnormal branch): must match scale 1 identically on every tet.
            var baseImp = new TetMeshImprover(m) { Insertion = true, Contraction = true };
            var baseSeeds = new List<List<(bool, int, int)>>(m.Tets.Count);
            for (int tid = 0; tid < m.Tets.Count; ++tid) baseSeeds.Add(baseImp.CompoundSeedsForTest(tid));

            foreach (int exp in new[] { -1050, -550, -500, 500, 550 }) {
                double sc = Math.Pow(2, exp);
                var scaledImp = new TetMeshImprover(ScaleMesh(m, sc)) { Insertion = true, Contraction = true };
                for (int tid = 0; tid < m.Tets.Count; ++tid)
                    Assert.Equal(baseSeeds[tid], scaledImp.CompoundSeedsForTest(tid));
            }
        }
    }
}

// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Direct unit tests for PartitionedReduction.RetrySlabs and Round0/Round1 snapshot lifecycle (#2226 B2).
    /// Kept separate from SimplifyWithinLocalizedRetryTests so that file compiles cleanly against base.
    /// </summary>
    public class PartitionedReductionRetryTests
    {
        static DMesh3 BuildBar(double length, int nx, int ny, int nz, double bumpX, double bumpHalfWidth, double bumpHeight)
        {
            var mesh = new DMesh3();
            var verts = new Dictionary<(int i, int j, int k), int>();
            Func<int, int, int, int> getVert = (i, j, k) => {
                var key = (i, j, k);
                if (verts.TryGetValue(key, out int id)) return id;
                double x = length * i / nx;
                double y = -1.0 + 2.0 * j / ny;
                double z = -0.5 + 1.0 * k / nz;
                if (k == nz && bumpHeight != 0) {
                    double u = (x - bumpX) / bumpHalfWidth;
                    double v = y / 0.85;
                    if (u > -1.0 && u < 1.0 && v > -1.0 && v < 1.0) {
                        double bu = 1.0 - u * u, bv = 1.0 - v * v;
                        z += bumpHeight * (bu * bu * bv * bv);
                    }
                }
                id = mesh.AppendVertex(new Vector3d(x, y, z));
                verts[key] = id;
                return id;
            };
            Action<int, int, int, int> addQuad = (a, b, c, d) => {
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            };
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    addQuad(getVert(i, j, 0), getVert(i, j + 1, 0), getVert(i + 1, j + 1, 0), getVert(i + 1, j, 0));
                    addQuad(getVert(i, j, nz), getVert(i + 1, j, nz), getVert(i + 1, j + 1, nz), getVert(i, j + 1, nz));
                }
            for (int i = 0; i < nx; ++i)
                for (int k = 0; k < nz; ++k) {
                    addQuad(getVert(i, 0, k), getVert(i + 1, 0, k), getVert(i + 1, 0, k + 1), getVert(i, 0, k + 1));
                    addQuad(getVert(i, ny, k), getVert(i, ny, k + 1), getVert(i + 1, ny, k + 1), getVert(i + 1, ny, k));
                }
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    addQuad(getVert(0, j, k), getVert(0, j, k + 1), getVert(0, j + 1, k + 1), getVert(0, j + 1, k));
                    addQuad(getVert(nx, j, k), getVert(nx, j + 1, k), getVert(nx, j + 1, k + 1), getVert(nx, j, k + 1));
                }
            return mesh;
        }

        [Fact]
        public void RetrySlabs_NonContiguousBadSlabs_Reuse_Snap1Fallback_AndCancel()
        {
            DMesh3 raw = BuildBar(length: 12.0, nx: 96, ny: 12, nz: 3, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            var rawTree = new DMeshAABBTree3(raw, true);
            Action<Reducer> cleanCfg = (r) => {
                r.PreventSelfIntersections = true;
                r.AreaWeightedQuadrics = false;
                r.MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality;
                r.CollapseQualityAgainstWorst = true;
                r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
            };
            Action<Reducer> retryCfg = (r) => {
                cleanCfg(r);
                r.SampleDeviation = 0.006;
                r.SampleReference = rawTree;
            };

            var pr = new PartitionedReduction { Slabs = 8, Configure = cleanCfg, CaptureRound0 = true };
            DMesh3 pass1 = pr.Reduce(raw, 0.08 * 0.08);
            Assert.NotNull(pr.Round0);
            Assert.NotNull(pr.Round1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pass1, true));

            // Non-contiguous bad slabs (0 and 7): exercises disjoint multi-box localized last pass + Round-1 reuse.
            bool[] nonContig = new bool[8];
            nonContig[0] = true;
            nonContig[7] = true;
            double pad = 4.0 * pr.Round0.Gap;
            AxisAlignedBox3d badBox = AxisAlignedBox3d.Empty;
            DMesh3 rPar = pr.RetrySlabs(pr.Round0, pr.Round1, nonContig, badBox, pad, retryCfg, cleanCfg);
            Assert.NotNull(rPar);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rPar, true));
            Assert.True(rPar.IsClosed());
            Assert.True(rPar.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(rPar));

            // Serial == parallel bit-for-bit on RetrySlabs directly (also tests Reuse of same snapshot).
            var prSer = new PartitionedReduction { Slabs = 8, MaxThreads = 1 };
            DMesh3 rSer = prSer.RetrySlabs(pr.Round0, pr.Round1, nonContig, badBox, pad, retryCfg, cleanCfg);
            Assert.NotNull(rSer);
            AssertMeshesBitIdentical(rPar, rSer);

            // Without Round-1 snapshot (snap1 == null fallback path): still clean and bit-exact serial vs parallel.
            DMesh3 rNoSnap1Par = pr.RetrySlabs(pr.Round0, null, nonContig, badBox, pad, retryCfg, cleanCfg);
            DMesh3 rNoSnap1Ser = prSer.RetrySlabs(pr.Round0, null, nonContig, badBox, pad, retryCfg, cleanCfg);
            Assert.NotNull(rNoSnap1Par);
            Assert.NotNull(rNoSnap1Ser);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rNoSnap1Par, true));
            AssertMeshesBitIdentical(rNoSnap1Par, rNoSnap1Ser);

            // Cancel during Reduce clears Round0 and Round1 so no half-built snapshot is exposed.
            bool cancelNow = true;
            pr.CancelF = () => cancelNow;
            pr.Reduce(raw, 0.08 * 0.08);
            Assert.Null(pr.Round0);
            Assert.Null(pr.Round1);

            // Reuse after Round-0 serial fallback (GapEdgeLengths = 0): clears Round0 and Round1 cleanly.
            pr.CancelF = () => false;
            pr.GapEdgeLengths = 0;
            DMesh3 serialFallback = pr.Reduce(raw, 0.08 * 0.08);
            Assert.Equal(1, pr.SerialFallbacks);
            Assert.Null(pr.Round0);
            Assert.Null(pr.Round1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(serialFallback, true));

            // Round-0 succeeds (setting Round0) while Round-1 shifted cut hits a doubled ULP bin above 2^51 and falls
            // back to serial: must clear Round0 and Round1 so the mutated input is never exposed as a snapshot.
            DMesh3 shiftedBox = BuildBar(length: 12.0, nx: 24, ny: 4, nz: 2, bumpX: 0, bumpHalfWidth: 0.1, bumpHeight: 0);
            double shiftX = Math.Pow(2, 51) - 8.0; // x in [2^51 - 8, 2^51 + 4]: 50% cut < 2^51 (ULP 0.25), 75% cut > 2^51 (ULP 0.5)
            MeshTransforms.Translate(shiftedBox, new Vector3d(shiftX, 0, 0));
            var prBin = new PartitionedReduction { Slabs = 2, GapEdgeLengths = 0.52, Configure = cleanCfg, CaptureRound0 = true };
            DMesh3 r1Fallback = prBin.Reduce(shiftedBox, -1.0);
            Assert.Equal(1, prBin.SerialFallbacks);
            Assert.Null(prBin.Round0);
            Assert.Null(prBin.Round1);
            Assert.True(r1Fallback.TriangleCount > 0);

            // Large single-slab localized retry (>= 2000 tris/slab): exercises run_region_parallel sub-slab
            // routing of retryConfigure onto sub-slabs overlapping badBox and cleanConfigure onto clean sub-slabs.
            DMesh3 large = BuildBar(length: 12.0, nx: 192, ny: 20, nz: 4, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            var largeTree = new DMeshAABBTree3(large, true);
            var prLarge = new PartitionedReduction { Slabs = 8, Configure = cleanCfg, CaptureRound0 = true };
            prLarge.Reduce(large, 0.08 * 0.08);
            Assert.NotNull(prLarge.Round0);
            Assert.NotNull(prLarge.Round1);
            int retrySubCalls = 0, cleanSubCalls = 0;
            Action<Reducer> countRetry = (r) => {
                System.Threading.Interlocked.Increment(ref retrySubCalls);
                cleanCfg(r);
                r.SampleDeviation = 0.006;
                r.SampleReference = largeTree;
            };
            Action<Reducer> countClean = (r) => {
                System.Threading.Interlocked.Increment(ref cleanSubCalls);
                cleanCfg(r);
            };
            bool[] oneBad = new bool[8];
            oneBad[0] = true;
            var smallBadBox = new AxisAlignedBox3d(new Vector3d(0.7, -0.2, 0.4), new Vector3d(1.3, 0.2, 0.8));
            DMesh3 rLarge = prLarge.RetrySlabs(prLarge.Round0, prLarge.Round1, oneBad, smallBadBox, 0.1, countRetry, countClean);
            Assert.NotNull(rLarge);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rLarge, true));
            // run_region_parallel runs 2 sub-rounds (8 + 9 = 17 sub-slabs) + sub-last + dirty Round-1 + last:
            // with smallBadBox, at least one sub-slab must get retryConfigure (> 4 total retry calls beyond sub-last/R1/last)
            // and at least one clean sub-slab must get cleanConfigure.
            Assert.True(cleanSubCalls > 0, $"expected cleanConfigure on clean sub-slabs, got {cleanSubCalls}");
            Assert.True(retrySubCalls >= 6, $"expected retryConfigure on bad sub-slabs (sub-round 0 & 1), got {retrySubCalls}");
        }

        static void AssertMeshesBitIdentical(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int vid in a.VertexIndices())
                Assert.Equal(a.GetVertex(vid), b.GetVertex(vid));
            foreach (int tid in a.TriangleIndices())
                Assert.Equal(a.GetTriangle(tid), b.GetTriangle(tid));
        }
    }
}

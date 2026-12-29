using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2230 Step 1: hub-star decomposition in MeshRoundingRepair.intersecting_pairs_all.
    /// Verifies bit-identical repair results, InitialIntersections, SkippedExactQueries, CheckOnThisThread audit,
    /// SharedPositionsTouch false/true, NoSeparatingAxesOnThisThread, multi-hub / Kind 4 fallback, budget-capped
    /// near()-invariance, OutlierBoxPartition composition, serial == parallel == reverse-serial, and reuse.
    /// </summary>
    public class MeshRoundingRepairTestsHubStar : IDisposable
    {
        // (these tests drive the full pair search of the boolean path's rounding: the local first search, which takes such small
        // meshes now, is off, so that they keep covering the hub, partition and axes paths; RoundingLocalFirstSearchTests covers the local one)
        public MeshRoundingRepairTestsHubStar() { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true; }
        public void Dispose() { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = false; }

        static string Print(DMesh3 m) => RoundingDirtyTreeTests.Print(m);

        static DMesh3 MakeRotatedHubCylinderWithIntersections(int slices)
        {
            var m = new DMesh3();
            double r = 20.0, z0 = 0.0, z1 = 10.0;
            int bc = m.AppendVertex(new Vector3d(0, 0, z0));
            int tc = m.AppendVertex(new Vector3d(0, 0, z1));
            var lo = new int[slices];
            var hi = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                lo[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z0));
                hi[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z1));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bc, lo[j], lo[i]);
                m.AppendTriangle(tc, hi[i], hi[j]);
                m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(lo[i], hi[j], hi[i]);
            }
            // Within-star intersection (bc)
            int p1 = m.AppendVertex(new Vector3d(r * 0.9, r * 0.2, z0 + 0.1));
            int p2 = m.AppendVertex(new Vector3d(r * 0.9, -r * 0.2, z0 - 0.1));
            m.AppendTriangle(bc, p1, p2);
            // Cross-hub intersection (tc into bottom cap)
            int q1 = m.AppendVertex(new Vector3d(-r * 0.5, r * 0.3, z0 - 0.5));
            int q2 = m.AppendVertex(new Vector3d(-r * 0.5, -r * 0.3, z0 - 0.5));
            m.AppendTriangle(tc, q1, q2);
            // Hubless triangle cutting wall + bottom cap (tests Kind 1 / Kind 7 / Kind 8)
            int w0 = m.AppendVertex(new Vector3d(r * 0.5, -r * 0.4, z0 - 0.2));
            int w1 = m.AppendVertex(new Vector3d(r * 1.2, r * 0.1, z0 + 5.0));
            int w2 = m.AppendVertex(new Vector3d(r * 0.5, r * 0.4, z1 + 0.2));
            m.AppendTriangle(w0, w1, w2);
            // Two intersecting coplanar triangles sharing BOTH hubs (bc and tc) and slicing through top cap (members[1]):
            // exercises BOTH Kind 2 shared_hub_raw >= 0 skip AND Kind 3 shared_hub_raw != it.A dedup.
            int m0 = m.AppendVertex(new Vector3d(r * 0.6, r * 0.15, z1 + 1.0));
            int m1 = m.AppendVertex(new Vector3d(r * 0.8, r * 0.20, z1 + 1.0));
            Assert.True(m.AppendTriangle(bc, tc, m0) >= 0);
            Assert.True(m.AppendTriangle(tc, bc, m1) >= 0);

            Matrix3d R = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, R * m.GetVertex(v));
            return m;
        }

        [Fact]
        public void IntersectingPairsAll_Hubs_NoSkipAndWithSkip_BitIdenticalAndCheckModePasses()
        {
            DMesh3 m = MakeRotatedHubCylinderWithIntersections(96);

            // 1) skip == false (standalone MeshRoundingRepair)
            MeshRoundingRepair refR, gotR, chkR;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0 };
                refR.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }

            gotR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0 };
            gotR.Apply();
            Assert.True(gotR.LastFullSearchHubs >= 2, $"expected hubs, got {gotR.LastFullSearchHubs}");
            Assert.Equal(0, gotR.LastFullSearchStarsAllPairs);
            Assert.True(refR.InitialIntersections >= 10, $"expected intersections, got {refR.InitialIntersections}");
            Assert.Equal(refR.InitialIntersections, gotR.InitialIntersections);
            Assert.Equal(refR.RemainingIntersections, gotR.RemainingIntersections);
            Assert.Equal(refR.Collapses, gotR.Collapses);
            Assert.Equal(refR.Flips, gotR.Flips);
            Assert.Equal(refR.Moves, gotR.Moves);
            Assert.Equal(Print(refR.Mesh), Print(gotR.Mesh));

            // CheckOnThisThread audits every pair against intersecting_pairs_all(skipExact: false)
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false };
                chkR.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refR.InitialIntersections, chkR.InitialIntersections);

            // 2) skip == true (ExactVertexF marks original cylinder vertices exact; added cutting vertices are non-exact)
            int exactCutoff = m.MaxVertexID - 9;
            Func<int, bool> exactF = (v) => v < exactCutoff;
            MeshRoundingRepair refSkip, gotSkip, chkSkip;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refSkip = new MeshRoundingRepair(new DMesh3(m)) {
                    MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0,
                    SharedPositionsTouch = true, ExactVertexF = exactF
                };
                refSkip.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }

            gotSkip = new MeshRoundingRepair(new DMesh3(m)) {
                MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0,
                SharedPositionsTouch = true, ExactVertexF = exactF
            };
            gotSkip.Apply();
            Assert.True(gotSkip.LastFullSearchHubs >= 2);
            Assert.Equal(refSkip.InitialIntersections, gotSkip.InitialIntersections);
            Assert.Equal(refSkip.RemainingIntersections, gotSkip.RemainingIntersections);
            Assert.Equal(refSkip.SkippedExactQueries, gotSkip.SkippedExactQueries);
            Assert.Equal(Print(refSkip.Mesh), Print(gotSkip.Mesh));

            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkSkip = new MeshRoundingRepair(new DMesh3(m)) {
                    MaxPasses = 0, RemoveTinyComponents = false,
                    SharedPositionsTouch = true, ExactVertexF = exactF
                };
                chkSkip.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refSkip.InitialIntersections, chkSkip.InitialIntersections);
        }

        [Fact]
        public void IntersectingPairsAll_Hubs_SharedPositionsTouch_FalseAndTrue_AndNoAxes()
        {
            // Add a coincident unwelded vertex at hub 0's exact position so SharedPositionsTouch=false sees a vertex
            // contact as an intersection whereas SharedPositionsTouch=true treats it as touching.
            DMesh3 m = MakeRotatedHubCylinderWithIntersections(80);
            Vector3d hubPos = m.GetVertex(0);
            int dup = m.AppendVertex(hubPos);
            int e1 = m.AppendVertex(hubPos + new Vector3d(0, 0, -3.0));
            int e2 = m.AppendVertex(hubPos + new Vector3d(3.0, 0, -3.0));
            m.AppendTriangle(dup, e1, e2);

            foreach (bool sharedTouch in new[] { false, true }) {
                foreach (bool noAxes in new[] { false, true }) {
                    MeshRoundingRepair.NoSeparatingAxesOnThisThread = noAxes;
                    try {
                        MeshRoundingRepair refR, gotR;
                        MeshRoundingRepair.DisableHubJoinOnThisThread = true;
                        try {
                            refR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = sharedTouch };
                            refR.Apply();
                        } finally {
                            MeshRoundingRepair.DisableHubJoinOnThisThread = false;
                        }

                        gotR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = sharedTouch };
                        gotR.Apply();
                        // (without the axes the plain search of all box pairs runs, the reference)
                        Assert.True(noAxes ? gotR.LastFullSearchHubs == 0 : gotR.LastFullSearchHubs >= 2);
                        Assert.Equal(refR.InitialIntersections, gotR.InitialIntersections);
                        Assert.Equal(0, gotR.AxisApartPairs);       // (counted only where ExactVertexF is given)
                    } finally {
                        MeshRoundingRepair.NoSeparatingAxesOnThisThread = false;
                    }
                }
            }
        }

        [Fact]
        public void IntersectingPairsAll_Hubs_MultiHub_AndFallbackAllPairs_AndBudgetCapped()
        {
            // 1) Kind 4 fallback star: 140 stacked wedges all overlapping in azimuth -> 140*139/2 > budget (64*140) -> Candidates returns null
            var wideMesh = new DMesh3();
            int hub = wideMesh.AppendVertex(new Vector3d(0, 0, 0));
            for (int i = 0; i < 140; ++i) {
                double z = 0.01 * i;
                int p = wideMesh.AppendVertex(new Vector3d(1.0, 0.0005 * i, z));
                int q = wideMesh.AppendVertex(new Vector3d(0.0005 * i, 1.0, z));
                Assert.True(wideMesh.AppendTriangle(hub, p, q) >= 0);
            }
            int cut1 = wideMesh.AppendVertex(new Vector3d(0.8, 0.2, -0.5));
            int cut2 = wideMesh.AppendVertex(new Vector3d(0.2, 0.8, 2.0));
            Assert.True(wideMesh.AppendTriangle(hub, cut1, cut2) >= 0);
            MeshRoundingRepair refW, gotW;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refW = new MeshRoundingRepair(new DMesh3(wideMesh)) { MaxPasses = 0, RemoveTinyComponents = false };
                refW.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }
            gotW = new MeshRoundingRepair(new DMesh3(wideMesh)) { MaxPasses = 0, RemoveTinyComponents = false };
            gotW.Apply();
            Assert.True(gotW.LastFullSearchStarsAllPairs >= 1, $"expected fallback star, got {gotW.LastFullSearchStarsAllPairs}");
            Assert.Equal(refW.InitialIntersections, gotW.InitialIntersections);

            // N3 (R7): MRR Kind 4 fallback star with skip == true and mixed exact/non-exact triangles where the
            // exact stacked wedges (lower indices i = 0..139, exI == true) intersect the non-exact cutting wedge
            // (higher index j = 140, isExact[kj] == false). Weakening `if (exI && isExact[kj])` to `if (exI)` drops all pairs.
            Func<int, bool> wideExactF = (v) => v < cut1;
            MeshRoundingRepair refWSkip, gotWSkip, chkWSkip;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refWSkip = new MeshRoundingRepair(new DMesh3(wideMesh)) {
                    MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = wideExactF
                };
                refWSkip.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }
            gotWSkip = new MeshRoundingRepair(new DMesh3(wideMesh)) {
                MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = wideExactF
            };
            gotWSkip.Apply();
            Assert.True(gotWSkip.LastFullSearchStarsAllPairs >= 1, "N3: fallback star must run with skip == true");
            Assert.True(refWSkip.InitialIntersections >= 50, $"N3: expected mixed exact/non-exact intersections, got {refWSkip.InitialIntersections}");
            Assert.Equal(refWSkip.InitialIntersections, gotWSkip.InitialIntersections);
            Assert.Equal(refWSkip.SkippedExactQueries, gotWSkip.SkippedExactQueries);

            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkWSkip = new MeshRoundingRepair(new DMesh3(wideMesh)) {
                    MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = wideExactF
                };
                chkWSkip.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refWSkip.InitialIntersections, chkWSkip.InitialIntersections);

            // 2) Budget-capped run: near() is untouched, so output is bit-identical even when MaxPairTests stops mid-pass
            DMesh3 m = MakeRotatedHubCylinderWithIntersections(80);
            MeshRoundingRepair refCap, gotCap;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refCap = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 300, PairTestsDefectScale = 0 };
                refCap.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }
            gotCap = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 300, PairTestsDefectScale = 0 };
            gotCap.Apply();
            Assert.True(refCap.EvaluationLimitReached);
            Assert.True(gotCap.EvaluationLimitReached);
            Assert.Equal(refCap.InitialIntersections, gotCap.InitialIntersections);
            Assert.Equal(refCap.RemainingIntersections, gotCap.RemainingIntersections);
            Assert.Equal(Print(refCap.Mesh), Print(gotCap.Mesh));
        }

        [Fact]
        public void IntersectingPairsAll_Hubs_SerialEqualsParallel_AndReuse()
        {
            // MakeRotatedThinCylinder(320) exercises hub-star + OutlierBoxPartition ESC (>512 outliers) together!
            DMesh3 cyl = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            int exactCutoff = cyl.MaxVertexID - 24;
            Func<int, bool> exactF = (v) => v < exactCutoff;

            MeshRoundingRepair parR, serR, revR;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try {
                parR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF };
                parR.Apply();
            } finally {
                gParallel.SmallLoopBudgetTicksOnThisThread = 0;
            }

            gParallel.SerialOnThisThread = true;
            try {
                serR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF };
                serR.Apply();
            } finally {
                gParallel.SerialOnThisThread = false;
            }

            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try {
                revR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF };
                revR.Apply();
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }

            Assert.True(parR.LastFullSearchHubs >= 2);
            Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom);
            Assert.Equal(serR.InitialIntersections, parR.InitialIntersections);
            Assert.Equal(serR.InitialIntersections, revR.InitialIntersections);
            Assert.Equal(serR.SkippedExactQueries, parR.SkippedExactQueries);
            Assert.Equal(serR.AxisApartPairs, parR.AxisApartPairs);
            Assert.Equal(serR.AxisApartPairs, revR.AxisApartPairs);

            // Reuse: second Apply() on same instance resets LastFullSearchHubs and produces identical counts
            var reuse = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
            reuse.Apply();
            int firstInit = reuse.InitialIntersections;
            int firstHubs = reuse.LastFullSearchHubs;
            long firstApart = reuse.AxisApartPairs;
            reuse.Apply();
            Assert.Equal(firstInit, reuse.InitialIntersections);
            Assert.Equal(firstHubs, reuse.LastFullSearchHubs);
            Assert.Equal(firstApart, reuse.AxisApartPairs);

            // Early-return reset on empty mesh clears LastFullSearchHubs
            reuse.Mesh = new DMesh3();
            reuse.Apply();
            Assert.Equal(0, reuse.LastFullSearchHubs);
            Assert.Equal(0, reuse.LastFullSearchStarsAllPairs);

            // CheckOnThisThread audit on MakeRotatedThinCylinder(320) (partN != null + ESC active, skip=false & skip=true)
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var chkNoSkip = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                chkNoSkip.Apply();
                Assert.Equal(firstInit, chkNoSkip.InitialIntersections);

                var chkSkip = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF };
                chkSkip.Apply();
                Assert.Equal(serR.InitialIntersections, chkSkip.InitialIntersections);
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }

            // DefaultHubDegree == 64 pin and exact boundary degree 63 (inactive) vs 64 (active)
            Assert.Equal(64, MeshRoundingRepair.DefaultHubDegree);
            DMesh3 MakeFan(int slices) {
                var m = new DMesh3();
                int h = m.AppendVertex(Vector3d.Zero);
                var rim = new int[slices];
                for (int i = 0; i < slices; ++i) {
                    double a = 2.0 * Math.PI * i / slices;
                    rim[i] = m.AppendVertex(new Vector3d(10 * Math.Cos(a), 10 * Math.Sin(a), 0));
                }
                for (int i = 0; i < slices; ++i)
                    m.AppendTriangle(h, rim[i], rim[(i + 1) % slices]);
                return m;
            }
            var r63 = new MeshRoundingRepair(MakeFan(63)) { MaxPasses = 0, RemoveTinyComponents = false };
            r63.Apply();
            var r64 = new MeshRoundingRepair(MakeFan(64)) { MaxPasses = 0, RemoveTinyComponents = false };
            r64.Apply();
            Assert.Equal(0, r63.LastFullSearchHubs);
            Assert.Equal(1, r64.LastFullSearchHubs);
        }

        [Fact]
        public void IntersectingPairsAll_Hubs_PartNKind1_Kind7MixedSkip_AndFirstMemberBoxG()
        {
            // N1 (E5) + N2 (R5): MakeRotatedThinCylinder(320) with partN != null (640 side-strip outliers + top grid)
            // augmented with:
            //   - hub ct triangle intersecting NormTree top grid (Kind 1 -> partN.NormTree)
            //   - hub cb triangle intersecting OutTree side strips (Kind 1 -> partN.OutTree)
            //   - non-exact hubless triangle (higher tid ta) intersecting exact NormTree grid (lower tid tb < ta) -> kills R5 in NormTree
            //   - existing non-exact cross strips (higher tid ta) intersecting exact OutTree side strips (lower tid tb < ta) -> kills R5 in OutTree
            DMesh3 cyl = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            int baseExactCutoff = cyl.MaxVertexID - 24;
            int cb = 640, ct = 641;
            Vector3d vCb = cyl.GetVertex(cb), vCt = cyl.GetVertex(ct);
            Vector3d axis = (vCt - vCb).Normalized;
            Vector3d uDir = cyl.GetVertex(0) - vCb;
            uDir = (uDir - uDir.Dot(axis) * axis).Normalized;
            // Kind 1: hub ct -> NormTree grid
            int hNorm1 = cyl.AppendVertex(vCt + 0.8 * axis + 0.3 * uDir);
            int hNorm2 = cyl.AppendVertex(vCt + 0.8 * axis - 0.3 * uDir);
            Assert.True(cyl.AppendTriangle(ct, hNorm1, hNorm2) >= 0);
            // Kind 1: hub cb -> OutTree side strips
            int hOut1 = cyl.AppendVertex(vCb + 10.0 * axis + 1.4 * uDir);
            int hOut2 = cyl.AppendVertex(vCb + 10.0 * axis - 1.4 * uDir);
            Assert.True(cyl.AppendTriangle(cb, hOut1, hOut2) >= 0);
            // Kind 7 (N2/R5): non-exact hubless triangle (high tid ta) slicing exact NormTree grid (low tid tb < ta)
            int gCut0 = cyl.AppendVertex(vCt + 0.2 * axis - 0.3 * uDir);
            int gCut1 = cyl.AppendVertex(vCt + 0.2 * axis + 0.3 * uDir);
            int gCut2 = cyl.AppendVertex(vCt + 0.9 * axis);
            Assert.True(cyl.AppendTriangle(gCut0, gCut1, gCut2) >= 0);

            Func<int, bool> exactF = (v) => v < baseExactCutoff;

            // 1) skip == false: compares against DisableHubJoinOnThisThread and CheckOnThisThread
            MeshRoundingRepair refNoSkip, gotNoSkip, chkNoSkip;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refNoSkip = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                refNoSkip.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }
            long act0 = OutlierBoxPartition.LastActivations;
            gotNoSkip = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
            gotNoSkip.Apply();
            Assert.True(gotNoSkip.LastFullSearchHubs >= 2);
            Assert.True(OutlierBoxPartition.LastActivations > act0, "N1: partN must activate in MRR (skip=false)");
            Assert.Equal(refNoSkip.InitialIntersections, gotNoSkip.InitialIntersections);

            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkNoSkip = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                chkNoSkip.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refNoSkip.InitialIntersections, chkNoSkip.InitialIntersections);

            // 2) skip == true (N1 + N2/R5): exact grid & side strips vs non-exact hub & hubless cutters
            MeshRoundingRepair refSkip, gotSkip, chkSkip;
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            try {
                refSkip = new MeshRoundingRepair(new DMesh3(cyl)) {
                    MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF
                };
                refSkip.Apply();
            } finally {
                MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            }
            long act1 = OutlierBoxPartition.LastActivations;
            gotSkip = new MeshRoundingRepair(new DMesh3(cyl)) {
                MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF
            };
            gotSkip.Apply();
            Assert.True(gotSkip.LastFullSearchHubs >= 2);
            Assert.True(OutlierBoxPartition.LastActivations > act1, "N2: partN must activate in MRR (skip=true)");
            Assert.True(refSkip.InitialIntersections >= 30, $"expected rich Kind 1 + Kind 7 intersections, got {refSkip.InitialIntersections}");
            Assert.Equal(refSkip.InitialIntersections, gotSkip.InitialIntersections);
            Assert.Equal(refSkip.SkippedExactQueries, gotSkip.SkippedExactQueries);

            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkSkip = new MeshRoundingRepair(new DMesh3(cyl)) {
                    MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF
                };
                chkSkip.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refSkip.InitialIntersections, chkSkip.InitialIntersections);

            // N4 (E6) for MRR boxG: two hub groups touching ONLY via members[g][0] (both skip=false and skip=true)
            foreach (bool firstGroupReaches in new[] { true, false }) {
                DMesh3 touchFirst = ExactBooleanHubStarPairSearchTests.MakeTwoFansTouchingOnlyViaFirstMember(70, firstGroupReaches);
                foreach (bool withSkip in new[] { false, true }) {
                    // Mark all vertices of the non-reaching fan exact, and the reaching triangle's outer vertices non-exact
                    Func<int, bool> tfExact = withSkip ? (Func<int, bool>)((v) => v == 0 || v == 1 || (firstGroupReaches ? v >= 4 : v < 72)) : null;
                    MeshRoundingRepair refT, gotT, chkT;
                    MeshRoundingRepair.DisableHubJoinOnThisThread = true;
                    try {
                        refT = new MeshRoundingRepair(new DMesh3(touchFirst)) {
                            MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = withSkip, ExactVertexF = tfExact
                        };
                        refT.Apply();
                    } finally {
                        MeshRoundingRepair.DisableHubJoinOnThisThread = false;
                    }
                    gotT = new MeshRoundingRepair(new DMesh3(touchFirst)) {
                        MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = withSkip, ExactVertexF = tfExact
                    };
                    gotT.Apply();
                    Assert.Equal(2, gotT.LastFullSearchHubs);
                    Assert.True(refT.InitialIntersections >= 2, $"N4 MRR (firstGroupReaches={firstGroupReaches}, skip={withSkip}): expected >= 2, got {refT.InitialIntersections}");
                    Assert.Equal(refT.InitialIntersections, gotT.InitialIntersections);
                    Assert.Equal(refT.SkippedExactQueries, gotT.SkippedExactQueries);

                    MeshRoundingRepair.CheckOnThisThread = true;
                    try {
                        chkT = new MeshRoundingRepair(new DMesh3(touchFirst)) {
                            MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = withSkip, ExactVertexF = tfExact
                        };
                        chkT.Apply();
                    } finally {
                        MeshRoundingRepair.CheckOnThisThread = false;
                    }
                    Assert.Equal(refT.InitialIntersections, chkT.InitialIntersections);
                }
            }
        }
    }
}

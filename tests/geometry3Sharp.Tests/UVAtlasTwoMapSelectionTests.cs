// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class UVAtlasTwoMapSelectionTests
    {
        static DMesh3 ScaledBox(double sx, double sy, double sz, int sub = 2)
        {
            return new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx, sy, sz)),
                EdgeVertices = sub + 1
            }.Generate().MakeDMesh();
        }

        // Large flat outer plate (20x20) with a small rounded-corner recessed pocket (4x4, fillet 0.8, depth 0.8),
        // mimicking 72213: the flat plate dilutes chart-averaged MeanConformal/MeanAreaDistortion while merging
        // across the rounded corner bends the inner wall strip past MaxConformal > 1.5.
        static DMesh3 FlatPlateWithInnerCornerWall()
        {
            var m = new DMesh3();
            double halfOuter = 10.0, halfPocket = 2.0, r = 0.8, depth = 0.8;
            int seg = 8;
            double cOff = halfPocket - r;
            var corners = new (double cx, double cy, double a0)[] {
                ( cOff,  cOff, 0.0),
                (-cOff,  cOff, 0.5 * Math.PI),
                (-cOff, -cOff, Math.PI),
                ( cOff, -cOff, 1.5 * Math.PI),
            };
            var innerTop = new List<int>();
            var outer = new List<int>();
            var innerBot = new List<int>();
            var dirList = new List<Vector2d>();
            for (int ci = 0; ci < 4; ++ci) {
                var (cx, cy, a0) = corners[ci];
                for (int s = 0; s <= seg; ++s) {
                    if (s == seg) continue;
                    double ang = a0 + (0.5 * Math.PI) * s / seg;
                    double dx = Math.Cos(ang), dy = Math.Sin(ang);
                    double px = cx + r * dx, py = cy + r * dy;
                    innerTop.Add(m.AppendVertex(new Vector3d(px, py, 0.0)));
                    innerBot.Add(m.AppendVertex(new Vector3d(px, py, -depth)));
                    // Project ray from center (0,0) along (px,py) to the 20x20 outer square.
                    double t = halfOuter / Math.Max(Math.Abs(px), Math.Abs(py));
                    outer.Add(m.AppendVertex(new Vector3d(px * t, py * t, 0.0)));
                    dirList.Add(new Vector2d(px, py));
                }
            }
            int n = innerTop.Count;
            // Flat top rim ring (normal = +Z)
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(innerTop[i], outer[i], outer[j]);
                m.AppendTriangle(innerTop[i], outer[j], innerTop[j]);
            }
            // Inner recessed pocket walls (orthogonal to top rim, facing inward)
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(innerTop[j], innerBot[j], innerBot[i]);
                m.AppendTriangle(innerTop[j], innerBot[i], innerTop[i]);
            }
            // Flat pocket floor at z = -depth (normal = +Z)
            int center = m.AppendVertex(new Vector3d(0.0, 0.0, -depth));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(center, innerBot[i], innerBot[j]);
            }
            return m;
        }

        // Large flat plate with two square holes, plus an open bevelled collar, so normal-based
        // chart segmentation cuts the flat plate while flatMerge keeps each flat face intact.
        static DMesh3 PerforatedPlateWithTwoHoles()
        {
            var m = new DMesh3();
            double[] xs = { 0, 2, 4, 6, 8, 10 };
            double[] ys = { 0, 2, 4, 6 };
            int nx = xs.Length - 1, ny = ys.Length - 1;
            var g = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    g[i, j] = m.AppendVertex(new Vector3d(xs[i], ys[j], 0.0));
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    if ((i == 1 && j == 1) || (i == 3 && j == 1)) continue;
                    m.AppendTriangle(g[i, j], g[i + 1, j], g[i + 1, j + 1]);
                    m.AppendTriangle(g[i, j], g[i + 1, j + 1], g[i, j + 1]);
                }
            }
            // Add an outer side wall of depth 1.0 so the flat plate shares sharp 90-degree edges.
            var bot = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    bot[i, j] = m.AppendVertex(new Vector3d(xs[i], ys[j], -1.0));
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    if ((i == 1 && j == 1) || (i == 3 && j == 1)) continue;
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            }
            // Stitch outer boundary and the two hole boundaries.
            void StitchLoop(int[] topLoop, int[] botLoop)
            {
                for (int k = 0; k < topLoop.Length; ++k) {
                    int kn = (k + 1) % topLoop.Length;
                    m.AppendTriangle(topLoop[k], botLoop[k], botLoop[kn]);
                    m.AppendTriangle(topLoop[k], botLoop[kn], topLoop[kn]);
                }
            }
            var outerT = new List<int>(); var outerB = new List<int>();
            for (int i = 0; i < nx; ++i) { outerT.Add(g[i, 0]); outerB.Add(bot[i, 0]); }
            for (int j = 0; j < ny; ++j) { outerT.Add(g[nx, j]); outerB.Add(bot[nx, j]); }
            for (int i = nx; i > 0; --i) { outerT.Add(g[i, ny]); outerB.Add(bot[i, ny]); }
            for (int j = ny; j > 0; --j) { outerT.Add(g[0, j]); outerB.Add(bot[0, j]); }
            StitchLoop(outerT.ToArray(), outerB.ToArray());

            foreach (int hx in new[] { 1, 3 }) {
                int[] ht = { g[hx, 1], g[hx, 2], g[hx + 1, 2], g[hx + 1, 1] };
                int[] hb = { bot[hx, 1], bot[hx, 2], bot[hx + 1, 2], bot[hx + 1, 1] };
                StitchLoop(ht, hb);
            }
            return m;
        }

        [Fact]
        public void RimSkewGuard_RejectsMergeWithHighPerTriangleDistortion()
        {
            DMesh3 plate = FlatPlateWithInnerCornerWall();
            var unguarded = new UVAtlasGenerator(plate) {
                Method = UVAtlasGenerator.Methods.Charts,
                UseTwoMapSelection = false,
                UseMergeTriDistortionGuard = false,
                MaxNormalAngle = 45
            };
            var guarded = new UVAtlasGenerator(plate) {
                Method = UVAtlasGenerator.Methods.Charts,
                UseTwoMapSelection = false,
                UseMergeTriDistortionGuard = true,
                MaxNormalAngle = 45
            };
            Assert.True(unguarded.Compute(), unguarded.Error);
            Assert.True(guarded.Compute(), guarded.Error);

            double maxUnguardedConf = 0;
            foreach (var ci in unguarded.Charts)
                if (ci.Distortion != null && ci.Distortion.MaxConformal > maxUnguardedConf)
                    maxUnguardedConf = ci.Distortion.MaxConformal;

            double maxGuardedConf = 0, maxGuardedArea = 0;
            foreach (var ci in guarded.Charts) {
                if (ci.Distortion != null && ci.Distortion.Triangles > 0) {
                    if (ci.Distortion.MaxConformal > maxGuardedConf) maxGuardedConf = ci.Distortion.MaxConformal;
                    if (ci.Distortion.MaxAreaDistortion > maxGuardedArea) maxGuardedArea = ci.Distortion.MaxAreaDistortion;
                }
            }

            Assert.True(maxUnguardedConf > guarded.MergeMaxTriConformal,
                $"expected unguarded merge to exceed per-triangle conformal cap ({guarded.MergeMaxTriConformal}), got {maxUnguardedConf:F3}");
            Assert.True(maxGuardedConf <= guarded.MergeMaxTriConformal + 1e-9,
                $"expected guarded charts to satisfy MaxConformal <= {guarded.MergeMaxTriConformal}, got {maxGuardedConf:F3}");
            Assert.True(maxGuardedArea <= guarded.MergeMaxTriArea + 1e-9,
                $"expected guarded charts to satisfy MaxAreaDistortion <= {guarded.MergeMaxTriArea}, got {maxGuardedArea:F3}");
            Assert.True(guarded.MergedChartCount < unguarded.MergedChartCount || maxUnguardedConf > maxGuardedConf);
        }

        [Fact]
        public void Selector_R2b_PrefersSmallerCutFlatAreaWithinTexBand()
        {
            var flat = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0108, CutFlatAreaShare = 0.0, EstSeamVis = 4.0
            };
            var after = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0100, CutFlatAreaShare = 0.25, EstSeamVis = 2.0
            };
            // flat is +8% (within 10% band) and cuts 0 flat area vs 0.25 -> must pick flatMerge (0),
            // even though after has lower EstTexRms and shorter EstSeamVis.
            Assert.Equal(0, UVAtlasGenerator.SelectCandidateIndex(in flat, in after));
            // Symmetric check: if after has less cut flat area, must pick after (1).
            var flatCut = flat; flatCut.CutFlatAreaShare = 0.30;
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in flatCut, in after));
        }

        [Fact]
        public void Selector_TexBand10Pct_RejectsCandidateBeyond10Percent()
        {
            var flat = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0112, CutFlatAreaShare = 0.0, EstSeamVis = 1.0
            };
            var after = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0100, CutFlatAreaShare = 0.40, EstSeamVis = 5.0
            };
            // flat is +12% (> 10% band) -> must be dropped in favor of after (1) despite 0 cut flat area.
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in flat, in after));
        }

        [Fact]
        public void Selector_FrdFilter_PrefersZeroRoundingDefects()
        {
            var flatWithFrd = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 2,
                EstTexRms = 0.0080, CutFlatAreaShare = 0.0, EstSeamVis = 1.0
            };
            var afterClean = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0150, CutFlatAreaShare = 0.50, EstSeamVis = 8.0
            };
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in flatWithFrd, in afterClean));
            // Opposite direction: flat clean beats after with FRD.
            var flatClean = afterClean;
            var afterFrd = flatWithFrd;
            Assert.Equal(0, UVAtlasGenerator.SelectCandidateIndex(in flatClean, in afterFrd));
        }

        [Fact]
        public void Selector_PaddingLowered_PrefersUnloweredPadding()
        {
            var flatLowered = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, PaddingLowered = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0080, CutFlatAreaShare = 0.0, EstSeamVis = 1.0
            };
            var afterKept = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, PaddingLowered = false, FloatRoundingDefects = 0,
                EstTexRms = 0.0150, CutFlatAreaShare = 0.50, EstSeamVis = 8.0
            };
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in flatLowered, in afterKept));
        }

        [Fact]
        public void Selector_SeamTieBreak_PrefersShorterVisibleSeams()
        {
            var flat = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0105, CutFlatAreaShare = 0.0, EstSeamVis = 3.5
            };
            var after = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = true, FloatRoundingDefects = 0,
                EstTexRms = 0.0100, CutFlatAreaShare = 0.0, EstSeamVis = 2.0
            };
            // Both FRD == 0, within 10% band, equal CutFlatAreaShare -> shorter visible seams (after = 1) wins.
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in flat, in after));
            var flatShorter = flat; flatShorter.EstSeamVis = 1.5;
            Assert.Equal(0, UVAtlasGenerator.SelectCandidateIndex(in flatShorter, in after));
        }

        [Fact]
        public void TwoMap_SingleCandidateFailure_FallsBackToOtherCandidate()
        {
            DMesh3 plate = PerforatedPlateWithTwoHoles();

            var onlyFlat = new UVAtlasGenerator(plate) {
                Method = UVAtlasGenerator.Methods.Charts,
                ForceCandidateFailureForTest = name => name == "after"
            };
            Assert.True(onlyFlat.Compute(), onlyFlat.Error);
            Assert.Equal("flatMerge", onlyFlat.SelectedCandidate);
            Assert.Equal(0, onlyFlat.Overlap.OverlappingPairs);
            Assert.Equal(0, onlyFlat.Overlap.InvertedTriangles);
            Assert.Equal(0, onlyFlat.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(onlyFlat.AtlasMesh, out string why1), why1);

            var onlyAfter = new UVAtlasGenerator(plate) {
                Method = UVAtlasGenerator.Methods.Charts,
                ForceCandidateFailureForTest = name => name == "flatMerge"
            };
            Assert.True(onlyAfter.Compute(), onlyAfter.Error);
            Assert.Equal("after", onlyAfter.SelectedCandidate);
            Assert.Equal(0, onlyAfter.Overlap.OverlappingPairs);
            Assert.Equal(0, onlyAfter.Overlap.InvertedTriangles);
            Assert.Equal(0, onlyAfter.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(onlyAfter.AtlasMesh, out string why2), why2);

            var usableFlat = new UVAtlasGenerator.CandidateMetrics {
                Usable = true, IsSuccess = false, PaddingLowered = true, FloatRoundingDefects = 5
            };
            var unusableAfter = new UVAtlasGenerator.CandidateMetrics {
                Usable = false, IsSuccess = false, PaddingLowered = false, FloatRoundingDefects = 0
            };
            Assert.Equal(0, UVAtlasGenerator.SelectCandidateIndex(in usableFlat, in unusableAfter));
            Assert.Equal(1, UVAtlasGenerator.SelectCandidateIndex(in unusableAfter, in usableFlat));
        }

        [Fact]
        public void TwoMap_BothCandidatesFail_FallsBackToUnfolder()
        {
            DMesh3 box = ScaledBox(1.5, 1.0, 2.0, 2);
            var gen = new UVAtlasGenerator(box) {
                Method = UVAtlasGenerator.Methods.Charts,
                ForceCandidateFailureForTest = _ => true
            };
            Assert.True(gen.Compute(), gen.Status + ": " + gen.Error);
            Assert.Equal("fallback", gen.SelectedCandidate);
            Assert.NotNull(gen.AtlasMesh);
            Assert.True(gen.UnfoldedChartCount > 0, $"expected UnfoldedChartCount > 0, got {gen.UnfoldedChartCount}");
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.Equal(0, gen.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, gen.StoredOverlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(gen.AtlasMesh, out string why), why);
        }

        [Fact]
        public void TwoMap_EndToEnd_PerforatedPlate_SelectsValidAtlasAndPreservesFlatFaces()
        {
            DMesh3 plate = PerforatedPlateWithTwoHoles();
            var gen = new UVAtlasGenerator(plate) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(gen.Compute(), gen.Error);
            Assert.True(gen.SelectedCandidate == "flatMerge" || gen.SelectedCandidate == "after");
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.Equal(0, gen.FloatRoundingDefects);
            Assert.True(MeshDiscCut.IsDiscs(gen.AtlasMesh, out string why), why);
        }

        [Fact]
        public void TwoMap_BitIdenticalAcrossRepeatsAndReuse()
        {
            DMesh3 plate = PerforatedPlateWithTwoHoles();
            var a = new UVAtlasGenerator(plate) { Method = UVAtlasGenerator.Methods.Charts };
            var b = new UVAtlasGenerator(plate) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);

            Assert.Equal(a.SelectedCandidate, b.SelectedCandidate);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.MergedChartCount, b.MergedChartCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.SeamLength), BitConverter.DoubleToInt64Bits(b.SeamLength));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Coverage), BitConverter.DoubleToInt64Bits(b.Coverage));
            Assert.Equal(a.TriangleChart, b.TriangleChart);
            Assert.Equal(a.UV.Length, b.UV.Length);
            for (int i = 0; i < a.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UV[i].x), BitConverter.DoubleToInt64Bits(b.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UV[i].y), BitConverter.DoubleToInt64Bits(b.UV[i].y));
            }

            // Reuse the same instance.
            Assert.True(a.Compute(), a.Error);
            Assert.Equal(b.SelectedCandidate, a.SelectedCandidate);
            Assert.Equal(b.ChartCount, a.ChartCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(b.Coverage), BitConverter.DoubleToInt64Bits(a.Coverage));
            Assert.Equal(b.UV.Length, a.UV.Length);
            for (int i = 0; i < b.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(b.UV[i].x), BitConverter.DoubleToInt64Bits(a.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(b.UV[i].y), BitConverter.DoubleToInt64Bits(a.UV[i].y));
            }
        }

        [Fact]
        public void TwoMap_SerialMatchesParallel()
        {
            DMesh3 plate = PerforatedPlateWithTwoHoles();
            var par = new UVAtlasGenerator(plate) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(par.Compute(), par.Error);

            var ser = new UVAtlasGenerator(plate) { Method = UVAtlasGenerator.Methods.Charts };
            gParallel.SerialOnThisThread = true;
            try { Assert.True(ser.Compute(), ser.Error); }
            finally { gParallel.SerialOnThisThread = false; }

            Assert.Equal(par.SelectedCandidate, ser.SelectedCandidate);
            Assert.Equal(par.ChartCount, ser.ChartCount);
            Assert.Equal(par.MergedChartCount, ser.MergedChartCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(par.SeamLength), BitConverter.DoubleToInt64Bits(ser.SeamLength));
            Assert.Equal(BitConverter.DoubleToInt64Bits(par.Coverage), BitConverter.DoubleToInt64Bits(ser.Coverage));
            Assert.Equal(par.UV.Length, ser.UV.Length);
            for (int i = 0; i < par.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(par.UV[i].x), BitConverter.DoubleToInt64Bits(ser.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(par.UV[i].y), BitConverter.DoubleToInt64Bits(ser.UV[i].y));
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TwoMap_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseMesh = ScaledBox(1.5, 1.0, 2.0, 2);
            DMesh3 mesh = Invariance.Transformed(baseMesh, s);

            var baseline = new UVAtlasGenerator(baseMesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };
            var gen = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };
            Assert.True(baseline.Compute(), baseline.Error);
            Assert.True(gen.Compute(), gen.Error);

            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(gen.AtlasMesh, out string why), why);
            Assert.Equal(baseline.ChartCount, gen.ChartCount);
            Assert.True(Math.Abs(baseline.Coverage - gen.Coverage) <= 1e-6, $"coverage diff: {gen.Coverage} vs {baseline.Coverage}");
            if (s.IsExact) {
                Assert.Equal(baseline.SelectedCandidate, gen.SelectedCandidate);
                Assert.Equal(baseline.Coverage, gen.Coverage);
                Assert.Equal(baseline.UV, gen.UV);
            }
        }
    }
}

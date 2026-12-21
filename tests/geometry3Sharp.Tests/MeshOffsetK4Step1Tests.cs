using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3134 K4 Step 1:
    ///   - Item A: extra certificate split levels (ExtraCertifyDepth = 3) on a bounded set of failing triangles in band_deviation
    ///     (zero mesh change, same proven ExactInterval bound, acute-tip AUROC = 0.789 on Wave C1).
    ///   - Item B: opt-in early certified refusal from centered volumetric thickness 2*|V|/A (default 0 = disabled,
    ///     returns Status.NotResolved, never Empty, AUROC = 0.931 on Wave C1 Inward 0.015 NotResolved).
    /// </summary>
    public class MeshOffsetK4Step1Tests
    {
        static DMesh3 UnitBox() => DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);

        static DMesh3 ThinSlab(double t = 0.05) => DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(1.0, 1.0, t));

        static double SlabVolThick(double t = 0.05) => (2.0 * t) / (2.0 * (1.0 + 2.0 * t));

        static DMesh3 AboveAt(double z, int copies = 1)
        {
            var m = new DMesh3();
            for (int i = 0; i < copies; ++i) {
                double dx = (i % 10) * 0.001;
                double dy = (i / 10) * 0.001;
                m.AppendTriangle(
                    m.AppendVertex(new Vector3d(0.2 + dx, 0.2 + dy, z)),
                    m.AppendVertex(new Vector3d(0.8 + dx, 0.2 + dy, z)),
                    m.AppendVertex(new Vector3d(0.5 + dx, 0.8 + dy, z)));
            }
            return m;
        }

        static DMeshAABBTree3 Tree(DMesh3 m)
        {
            var tree = new DMeshAABBTree3(m);
            tree.Build();
            return tree;
        }

        static DMesh3 TranslatedCopy(DMesh3 m, Vector3d shift)
        {
            var c = new DMesh3(m, false, MeshComponents.None);
            foreach (int v in c.VertexIndices())
                c.SetVertex(v, c.GetVertex(v) + shift);
            return c;
        }

        static DMesh3 OverlappingBoxes()
        {
            DMesh3 a = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(1.0, 1.0, 0.05));
            DMesh3 b = DegenerateFamilies.Box(new Vector3d(0.5, 0.0, 0.0), new Vector3d(1.5, 1.0, 0.05));
            var c = new DMesh3(a, false, MeshComponents.None);
            var map = new Dictionary<int, int>();
            foreach (int v in b.VertexIndices())
                map[v] = c.AppendVertex(b.GetVertex(v));
            foreach (int t in b.TriangleIndices()) {
                Index3i tr = b.GetTriangle(t);
                c.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]);
            }
            return c;
        }

        // ------------------------------------------------------------------ Item A: ExtraCertifyDepth

        [Fact]
        public void BandDeviation_ExtraCertDepth_CertifiesLooseBound_SerialMatchesParallel()
        {
            // sd = 0.1 everywhere on the triangle, d = 0.1 => true error is 0.
            // Triangle radius is ~0.4: at depth 6, r_6 ~ 0.00625 > tol = 0.005 (fails);
            // at depth 9 (6 + 3), r_9 ~ 0.00078 <= 0.005 (certifies).
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            DMesh3 surf = AboveAt(1.1);
            const double d = 0.1, tol = 0.005;

            double devBase = MeshOffset.band_deviation(input, tree, surf, d, tol, 6, false, out int uncBase, null, extraCertDepth: 0);
            Assert.Equal(1, uncBase);
            Assert.True(devBase > tol, $"Expected depth 6 to fail certification: dev={devBase:R}");

            double devSer = MeshOffset.band_deviation(input, tree, surf, d, tol, 6, false, out int uncSer, null, extraCertDepth: 3);
            double devPar = MeshOffset.band_deviation(input, tree, surf, d, tol, 6, true, out int uncPar, null, extraCertDepth: 3);
            Assert.Equal(0, uncSer);
            Assert.Equal(0, uncPar);
            Assert.True(devSer <= tol, $"Expected depth 6+3 to certify: dev={devSer:R}");
            Assert.Equal(BitConverter.DoubleToInt64Bits(devSer), BitConverter.DoubleToInt64Bits(devPar));
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_StillRejectsViolatingSurface()
        {
            // sd = 0.106 everywhere, d = 0.1 => true error is 0.006 > tol = 0.005.
            // Extra certification depth must never weaken the bound or falsely certify it.
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            DMesh3 surf = AboveAt(1.106);
            const double d = 0.1, tol = 0.005;

            double dev = MeshOffset.band_deviation(input, tree, surf, d, tol, 6, false, out int unc, null, extraCertDepth: 3);
            Assert.Equal(1, unc);
            Assert.True(dev > tol, $"Violating surface must stay above tol: dev={dev:R}");
            Assert.True(dev >= 0.006 - 1e-12, $"Bound dropped below true error: dev={dev:R}");
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_RespectsCertCap()
        {
            // certCap = 64 + tris.Length / 50.
            // With triangle radius ~0.4 and tol = 0.15: depth 1 (r_1 ~ 0.2 > 0.15) fails; depth 2 (r_2 ~ 0.1 <= 0.15) certifies.
            // For 65 tris: cap = 64 + 1 = 65 => 65 <= 65, extraCertDepth runs and certifies all 65.
            // For 66 tris: cap = 64 + 1 = 65 => 66 > 65, extraCertDepth is skipped and all 66 stay uncertified.
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            const double d = 0.1, tol = 0.15;

            double devAtCap = MeshOffset.band_deviation(input, tree, AboveAt(1.1, 65), d, tol, 1, false, out int uncAtCap, null, extraCertDepth: 3);
            Assert.Equal(0, uncAtCap);
            Assert.True(devAtCap <= tol, $"At certCap=65 expected certification: dev={devAtCap:R}");

            double devOverCap = MeshOffset.band_deviation(input, tree, AboveAt(1.1, 66), d, tol, 1, false, out int uncOverCap, null, extraCertDepth: 3);
            Assert.Equal(66, uncOverCap);
            Assert.True(devOverCap > tol, $"Over certCap=65 expected skip: dev={devOverCap:R}");

            // Distinguish /50 from /51: 100 tris gives cap = 64 + 100/50 = 66 (vs 65 with /51).
            var m100Pass = AboveAt(1.1, 66);
            for (int i = 0; i < 34; ++i) {
                double dx = (i % 10) * 0.01;
                double dy = (i / 10) * 0.01;
                m100Pass.AppendTriangle(
                    m100Pass.AppendVertex(new Vector3d(0.2 + dx, 0.2 + dy, 1.1)),
                    m100Pass.AppendVertex(new Vector3d(0.21 + dx, 0.2 + dy, 1.1)),
                    m100Pass.AppendVertex(new Vector3d(0.2 + dx, 0.21 + dy, 1.1)));
            }
            double dev100 = MeshOffset.band_deviation(input, tree, m100Pass, d, tol, 1, false, out int unc100, null, extraCertDepth: 3);
            Assert.Equal(0, unc100);
            Assert.True(dev100 <= tol, $"At 66/100 expected certification: dev={dev100:R}");
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_RequiresThirdExtraLevel()
        {
            // AboveAt(1.1) has radius ~0.4: with maxDepth = 1 and tol = 0.035,
            // depth 3 (r ~ 0.05) fails while depth 4 (1 + 3, r ~ 0.025) certifies. Kills ExtraCertifyDepth = 1 or 2.
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            DMesh3 surf = AboveAt(1.1);
            const double d = 0.1, tol = 0.035;

            double dev2 = MeshOffset.band_deviation(input, tree, surf, d, tol, 1, false, out int unc2, null, extraCertDepth: 2);
            Assert.Equal(1, unc2);
            Assert.True(dev2 > tol, $"Expected extraCertDepth=2 to fail: dev={dev2:R}");
            Assert.True(dev2 < 0.1, $"Expected extraCertDepth=2 to keep tightened bound (kills reverting Math.Min at lazy tighten): dev={dev2:R}");

            double dev3 = MeshOffset.band_deviation(input, tree, surf, d, tol, 1, false, out int unc3, null, extraCertDepth: 3);
            Assert.Equal(0, unc3);
            Assert.True(dev3 <= tol, $"Expected extraCertDepth=3 to certify: dev={dev3:R}");
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_BudgetCapsWorstCase_AndRespectsCancel()
        {
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);

            // Size series right below sd - d == tol (1.1049 -> centre ~ 0.0049 <= 0.005, accounting for PointTriangleUpper slack):
            // every triangle collects 4096 qualifying depth-0 leaves and exhausts MaxTotalExtraEvals = 524288 exactly,
            // independent of triangle count (10 vs 65). Kills deleting HasEvalBudget or setting MaxTotalExtraEvals = long.MaxValue.
            foreach (int nTris in new[] { 10, 65 }) {
                DMesh3 nearTol = AboveAt(1.1049, nTris);
                MeshOffset.BandEvaluationsForTests = 0;
                double dev0 = MeshOffset.band_deviation(input, tree, nearTol, 0.1, 0.005, 6, false, out int unc0, null, extraCertDepth: 0);
                long evalsBase = MeshOffset.BandEvaluationsForTests;
                Assert.Equal(nTris, unc0);

                MeshOffset.BandEvaluationsForTests = 0;
                double devCap = MeshOffset.band_deviation(input, tree, nearTol, 0.1, 0.005, 6, false, out int uncCap, null, extraCertDepth: 3);
                long evalsExtra = MeshOffset.BandEvaluationsForTests;
                Assert.Equal(nTris, uncCap);
                Assert.True(devCap > 0.005 && devCap <= dev0 + 1e-12);
                Assert.Equal(524288L, evalsExtra - evalsBase);
            }

            // MaxExtraLeavesPerTri = 8192 abort path: 1 triangle at maxDepth = 7 yields 4^7 = 16384 > 8192 depth-0 leaves.
            // Pass 2 aborts leaf collection inside the single triangle (no continuation, well under MaxTotalExtraEvals).
            DMesh3 oneNearTol = AboveAt(1.1049, 1);
            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.band_deviation(input, tree, oneNearTol, 0.1, 0.005, 7, false, out int unc7Base, null, extraCertDepth: 0);
            long evals7Base = MeshOffset.BandEvaluationsForTests;
            MeshOffset.BandEvaluationsForTests = 0;
            double dev7 = MeshOffset.band_deviation(input, tree, oneNearTol, 0.1, 0.005, 7, false, out int unc7, null, extraCertDepth: 3);
            long evals7Extra = MeshOffset.BandEvaluationsForTests - evals7Base;
            Assert.Equal(1, unc7Base);
            Assert.Equal(1, unc7);
            Assert.True(dev7 > 0.005);
            Assert.True(evals7Extra < 524288L, $"Expected MaxExtraLeavesPerTri abort before exhausting budget: extra={evals7Extra}");

            // CancelF immediately skips extra certification (never falsely certifies).
            double devCan = MeshOffset.band_deviation(input, tree, AboveAt(1.1), 0.1, 0.035, 1, false, out int uncCan, null, extraCertDepth: 3, cancelF: () => true);
            Assert.Equal(1, uncCan);
            Assert.True(devCan > 0.035);
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_NoOverflowOrShallowerRerunAtMaxDepth12()
        {
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            DMesh3 surf = AboveAt(1.106);

            // maxDepth = int.MaxValue - 1 must not overflow maxDepth + extraCertDepth to negative.
            double devMax = MeshOffset.band_deviation(input, tree, surf, 0.1, 0.005, int.MaxValue - 1, false, out int uncMax, null, extraCertDepth: 3);
            Assert.Equal(1, uncMax);
            Assert.True(devMax >= 0.006 - 1e-12);

            // maxDepth = 12 must not re-run at a shallower depth or spend extra evaluations.
            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.band_deviation(input, tree, surf, 0.1, 0.005, 12, false, out int uncBase, null, extraCertDepth: 0);
            long baseEvals = MeshOffset.BandEvaluationsForTests;
            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.band_deviation(input, tree, surf, 0.1, 0.005, 12, false, out int unc12, null, extraCertDepth: 3);
            Assert.Equal(1, uncBase);
            Assert.Equal(1, unc12);
            Assert.Equal(baseEvals, MeshOffset.BandEvaluationsForTests);
        }

        [Fact]
        public void BandDeviation_ExtraCertDepth_RebuildsBadTrianglesWithOnlyRemainingFailures()
        {
            DMesh3 input = UnitBox();
            DMeshAABBTree3 tree = Tree(input);
            var surf = new DMesh3();
            // tri 0: true error 0 (certifies with extraCertDepth = 3)
            surf.AppendTriangle(surf.AppendVertex(new Vector3d(0.2, 0.2, 1.1)), surf.AppendVertex(new Vector3d(0.8, 0.2, 1.1)), surf.AppendVertex(new Vector3d(0.5, 0.8, 1.1)));
            // tri 1: true error 0.1 (stays uncertified)
            surf.AppendTriangle(surf.AppendVertex(new Vector3d(0.2, 0.2, 1.2)), surf.AppendVertex(new Vector3d(0.8, 0.2, 1.2)), surf.AppendVertex(new Vector3d(0.5, 0.8, 1.2)));

            var bad = new List<int>();
            double dev = MeshOffset.band_deviation(input, tree, surf, 0.1, 0.005, 6, false, out int unc, bad, extraCertDepth: 3);
            Assert.Equal(1, unc);
            Assert.Equal(new[] { 1 }, bad);
            Assert.True(dev >= 0.1 - 1e-12, $"dev={dev:R}");
        }

        [Fact]
        public void MeshOffset_ExtraCertDepth_CertifiesEndToEnd_PreservesMesh_AndIsInvariant()
        {
            // Unit box inset by d = -0.4 with cell = 0.2 (12 triangles): at depth 6 the bound is 0.002329 > tol = 0.002,
            // while MaxBandSplitDepth = 6 (+ ExtraCertifyDepth = 3) certifies at depth 7 (0.001165 <= 0.002) with zero mesh change.
            DMesh3 box = UnitBox();
            const double d = -0.4, cell = 0.2, tol = 0.002;

            var o5 = new MeshOffset(box, d) { CellSize = cell, BandTolerance = tol, MaxBandSplitDepth = 5, RefineUncertified = false, FallbackToFinerCell = false, UseParallel = false };
            Assert.True(o5.Compute());
            Assert.Equal(MeshOffset.Status.Success, o5.ResultStatus);
            Assert.False(o5.BandCertified);
            Assert.True(o5.UncertifiedTriangles > 0);

            var o6 = new MeshOffset(box, d) { CellSize = cell, BandTolerance = tol, MaxBandSplitDepth = 6, RefineUncertified = false, FallbackToFinerCell = false, UseParallel = false };
            Assert.True(o6.Compute());
            Assert.Equal(MeshOffset.Status.Success, o6.ResultStatus);
            Assert.True(o6.Result.IsClosed());
            Assert.True(o6.SelfIntersectionFree);
            Assert.True(o6.BandCertified, $"Expected certified, got dev={o6.BandDeviation:R}, unc={o6.UncertifiedTriangles}");
            Assert.Equal(0, o6.UncertifiedTriangles);
            Assert.True(o6.BandDeviation <= tol, $"dev={o6.BandDeviation:R} > tol={tol:R}");

            // Zero mesh change vs MaxBandSplitDepth = 5 (which does not enable ExtraCertifyDepth)
            Assert.Equal("", Invariance.Difference(o5.Result, o6.Result));

            // Plain CertifyBand at maxDepth = 6 (extraCertDepth = 0) fails on the exact same mesh.
            Assert.False(MeshOffset.CertifyBand(box, o6.Result, d, tol, out double devPlain, out int uncPlain, maxDepth: 6, parallel: false));
            Assert.True(uncPlain > 0);
            Assert.True(devPlain > tol);

            // Serial == parallel bit-for-bit
            var o6Par = new MeshOffset(box, d) { CellSize = cell, BandTolerance = tol, MaxBandSplitDepth = 6, RefineUncertified = false, FallbackToFinerCell = false, UseParallel = true };
            Assert.True(o6Par.Compute());
            Assert.True(o6Par.BandCertified);
            Assert.Equal("", Invariance.Difference(o6.Result, o6Par.Result));
            Assert.Equal(BitConverter.DoubleToInt64Bits(o6.BandDeviation), BitConverter.DoubleToInt64Bits(o6Par.BandDeviation));

            // Reuse
            DMesh3 first = o6.Result;
            double firstDev = o6.BandDeviation;
            Assert.True(o6.Compute());
            Assert.True(o6.BandCertified);
            Assert.Equal("", Invariance.Difference(first, o6.Result));
            Assert.Equal(BitConverter.DoubleToInt64Bits(firstDev), BitConverter.DoubleToInt64Bits(o6.BandDeviation));

            // Exact 2^k scale frames (2^-10, 2^10, plus any exact non-identity unit frame) keep bit-identical mesh and scaled bound.
            int checkedFrames = 0;
            bool sawDown = false, sawUp = false, sawUnit = false;
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                bool want = (sim.Scale < 1 && !sawDown) || (sim.Scale > 1 && !sawUp) || (sim.Scale == 1 && sim.Name != "identity" && !sawUnit);
                if (!want) continue;
                if (sim.Scale < 1) sawDown = true;
                else if (sim.Scale > 1) sawUp = true;
                else sawUnit = true;
                checkedFrames++;
                DMesh3 mSim = Invariance.Transformed(box, sim);
                var os = new MeshOffset(mSim, sim.ApplyLength(d)) {
                    CellSize = sim.ApplyLength(cell),
                    BandTolerance = sim.ApplyLength(tol),
                    MaxBandSplitDepth = 6,
                    RefineUncertified = false,
                    FallbackToFinerCell = false,
                    UseParallel = true
                };
                Assert.True(os.Compute(), sim.Name);
                Assert.Equal(MeshOffset.Status.Success, os.ResultStatus);
                Assert.True(os.BandCertified, sim.Name);
                Assert.Equal("", Invariance.Difference(o6.Result, Invariance.MappedBack(os.Result, sim)));
                Assert.Equal(BitConverter.DoubleToInt64Bits(o6.BandDeviation), BitConverter.DoubleToInt64Bits(os.BandDeviation / sim.Scale));
            }
            Assert.True(checkedFrames >= 2);
        }

        // ------------------------------------------------------------------ Item B: EarlyRefusalVolThicknessFactor

        [Fact]
        public void EarlyRefusal_DefaultOff_MatchesPlainEmpty()
        {
            DMesh3 slab = ThinSlab(0.05);
            var o = new MeshOffset(slab, -0.04) { UseParallel = false };
            Assert.Equal(0.0, o.EarlyRefusalVolThicknessFactor);
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.Empty, o.ResultStatus);
            Assert.False(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.VolumetricThickness);
        }

        [Fact]
        public void EarlyRefusal_ThinSlab_RefusesEarly_NeverClaimsEmpty()
        {
            DMesh3 slab = ThinSlab(0.05);
            double expected = SlabVolThick(0.05);
            var o = new MeshOffset(slab, -0.04) { EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.Null(o.Result);
            Assert.True(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.SuggestedCellSize);
            Assert.False(o.BandCertified);
            Assert.False(o.SelfIntersectionFree);
            Assert.True(o.UsedCellSize > 0);
            Assert.Equal(expected, o.VolumetricThickness, 12);
        }

        [Fact]
        public void EarlyRefusal_ThresholdBoundary_MatchesVolumetricThickness()
        {
            // Unit box has exact volumetric thickness 2*V/A = 2*1/6 = 1/3.
            // With d = -0.2, |d| / volThick = 0.6.
            DMesh3 box = UnitBox();
            var below = new MeshOffset(box, -0.2) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.61, UseParallel = false };
            Assert.True(below.Compute());
            Assert.Equal(MeshOffset.Status.Success, below.ResultStatus);
            Assert.False(below.EarlyRefusedVolThickness);
            Assert.Equal(1.0 / 3.0, below.VolumetricThickness, 12);

            var above = new MeshOffset(box, -0.2) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.59, UseParallel = false };
            Assert.False(above.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, above.ResultStatus);
            Assert.True(above.EarlyRefusedVolThickness);
            Assert.Equal(1.0 / 3.0, above.VolumetricThickness, 12);

            // Exact binary boundary: 1x1x0.5 box has V = 0.5, A = 4.0, so 2*V/A = 0.25 exactly in IEEE-754.
            // With d = -0.125 and factor = 0.5: |d| == 0.5 * 0.25 exactly => must refuse (>=).
            DMesh3 halfBox = ThinSlab(0.5);
            var exact = new MeshOffset(halfBox, -0.125) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.5, UseParallel = false };
            Assert.False(exact.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, exact.ResultStatus);
            Assert.True(exact.EarlyRefusedVolThickness);
            Assert.Equal(0.25, exact.VolumetricThickness);
        }

        [Fact]
        public void EarlyRefusal_ThickSolidAndOutward_RunUnchanged()
        {
            DMesh3 box = UnitBox();
            var plainIn = new MeshOffset(box, -0.1) { RelativeCellSize = 0.5, UseParallel = false };
            var optIn = new MeshOffset(box, -0.1) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
            Assert.True(plainIn.Compute());
            Assert.True(optIn.Compute());
            Assert.False(optIn.EarlyRefusedVolThickness);
            Assert.True(optIn.Result.IsClosed());
            Assert.True(optIn.BandCertified);
            Assert.Equal("", Invariance.Difference(plainIn.Result, optIn.Result));

            DMesh3 slab = ThinSlab(0.05);
            var plainOut = new MeshOffset(slab, +0.04) { RelativeCellSize = 0.5, UseParallel = false };
            var optOut = new MeshOffset(slab, +0.04) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.5, UseParallel = false };
            Assert.True(plainOut.Compute());
            Assert.True(optOut.Compute());
            Assert.False(optOut.EarlyRefusedVolThickness);
            Assert.Equal(0.0, optOut.VolumetricThickness);
            Assert.True(optOut.Result.IsClosed());
            Assert.Equal("", Invariance.Difference(plainOut.Result, optOut.Result));
        }

        [Theory]
        [InlineData(-1.0)]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        public void EarlyRefusal_InvalidFactor_ReturnsInvalidParameters(double badFactor)
        {
            var o = new MeshOffset(ThinSlab(0.05), -0.04) { EarlyRefusalVolThicknessFactor = badFactor };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.InvalidParameters, o.ResultStatus);
            Assert.False(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.VolumetricThickness);
        }

        [Fact]
        public void EarlyRefusal_RunsAfterInsideOutAndOverlapChecks()
        {
            DMesh3 flipped = ThinSlab(0.05);
            flipped.ReverseOrientation();
            var oFlip = new MeshOffset(flipped, -0.04) { EarlyRefusalVolThicknessFactor = 0.5, UseParallel = false };
            Assert.False(oFlip.Compute());
            Assert.Equal(MeshOffset.Status.InsideOut, oFlip.ResultStatus);
            Assert.False(oFlip.EarlyRefusedVolThickness);

            DMesh3 overlap = OverlappingBoxes();
            var oOverlap = new MeshOffset(overlap, -0.04) { EarlyRefusalVolThicknessFactor = 0.5, UseParallel = false };
            Assert.False(oOverlap.Compute());
            Assert.Equal(MeshOffset.Status.InvalidInput, oOverlap.ResultStatus);
            Assert.False(oOverlap.EarlyRefusedVolThickness);
        }

        [Fact]
        public void EarlyRefusal_Reuse_ResetsState()
        {
            DMesh3 slab = ThinSlab(0.05);
            var o = new MeshOffset(slab, -0.04) { RelativeCellSize = 0.5, EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.True(o.EarlyRefusedVolThickness);
            Assert.True(o.VolumetricThickness > 0);

            o.EarlyRefusalVolThicknessFactor = 0.0;
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.Empty, o.ResultStatus);
            Assert.False(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.VolumetricThickness);

            o.EarlyRefusalVolThicknessFactor = 0.8;
            o.Distance = +0.04;
            Assert.True(o.Compute());
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.False(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.VolumetricThickness);
        }

        [Fact]
        public void EarlyRefusal_FrameScaleAndRecentreInvariance()
        {
            DMesh3 slab = ThinSlab(0.05);
            double expected = SlabVolThick(0.05);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(slab, sim);
                var o = new MeshOffset(m, sim.ApplyLength(-0.04)) { EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
                Assert.False(o.Compute(), sim.Name);
                Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
                Assert.True(o.EarlyRefusedVolThickness, sim.Name);
                double want = expected * sim.Scale;
                double rel = Math.Abs(o.VolumetricThickness - want) / want;
                double tolRel = sim.IsExact ? 1e-12 : 1e-6;
                Assert.True(rel <= tolRel, $"{sim.Name}: got={o.VolumetricThickness:R}, want={want:R}, rel={rel:R}");
            }

            // Force recentering OFF so vc = 0.5*(Min+Max) is genuinely exercised at 1e6 coordinates (kills vc = Vector3d.Zero).
            DMesh3 shifted = TranslatedCopy(slab, new Vector3d(1e6, -1e6, 1e6));
            double prev = MeshOffset.RecentreExtentsForTests;
            MeshOffset.RecentreExtentsForTests = double.PositiveInfinity;
            try {
                var oShift = new MeshOffset(shifted, -0.04) { EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
                Assert.False(oShift.Compute());
                Assert.Equal(MeshOffset.Status.NotResolved, oShift.ResultStatus);
                Assert.True(oShift.EarlyRefusedVolThickness);
                Assert.True(Math.Abs(oShift.VolumetricThickness - expected) / expected <= 1e-9,
                    $"got={oShift.VolumetricThickness:R}, want={expected:R}");
            } finally {
                MeshOffset.RecentreExtentsForTests = prev;
            }
        }

        [Fact]
        public void EarlyRefusal_TinyMeshLargeDistance_DoesNotUnderflow()
        {
            // Box [0, 1e-110]^3 with Distance = -1.0: without power-of-two scaling in EarlyRefusal, vol6 underflows to 0.0.
            const double side = 1e-110;
            DMesh3 tiny = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(side, side, side));
            double expected = side / 3.0;
            var o = new MeshOffset(tiny, -1.0) { EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, o.ResultStatus);
            Assert.True(o.EarlyRefusedVolThickness);
            Assert.Equal(0.0, o.SuggestedCellSize);
            double rel = Math.Abs(o.VolumetricThickness - expected) / expected;
            Assert.True(rel <= 1e-12, $"got={o.VolumetricThickness:R}, want={expected:R}, rel={rel:R}");

            // Subnormal side (< 2^-1022): vk clamps to 1022 so Pow2 stays within |k| <= 1022 and early refusal still fires.
            const double sub = 1e-315;
            DMesh3 subBox = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(sub, sub, sub));
            var oSub = new MeshOffset(subBox, -1.0) { EarlyRefusalVolThicknessFactor = 0.8, UseParallel = false };
            Assert.False(oSub.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, oSub.ResultStatus);
            Assert.True(oSub.EarlyRefusedVolThickness);
            Assert.True(oSub.VolumetricThickness > 0, $"Subnormal box produced zero VolumetricThickness: {oSub.VolumetricThickness:R}");
        }
    }
}

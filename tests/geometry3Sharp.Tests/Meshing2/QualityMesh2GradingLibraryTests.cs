using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The grading levers of <see cref="QualityMesh2"/> (MESHING2D_GRADING.md) through their switches: the worst-first queue and the
    /// choice of the split point among candidates (in the petal of the shortest edge, or step 1's on its bisector), with its floor (no chosen point nearer to the mesh than the default
    /// point); on the snap grid; invariance, reuse and determinism.
    /// </summary>
    public class QualityMesh2GradingLibraryTests
    {
        static Mesh2Output Run(Mesh2Input input, bool? worstFirst = null, bool? best = null, Action<double, double, bool, Vector2d> picked = null)
        {
            QualityMesh2.Refiner.WorstFirstForBenchmarks = worstFirst;
            QualityMesh2.Refiner.BestCandidateForBenchmarks = best;
            QualityMesh2.Refiner.PickedForTests = picked;
            // (the reused angle tests of a choice checked against fresh ones, throws)
            QualityMesh2.Refiner.CheckScoresForTests = true;
            try { return new QualityMesh2Candidate().Run(input); }
            finally {
                QualityMesh2.Refiner.WorstFirstForBenchmarks = null; QualityMesh2.Refiner.BestCandidateForBenchmarks = null; QualityMesh2.Refiner.PickedForTests = null;
                QualityMesh2.Refiner.CheckScoresForTests = false;
            }
        }

        static OracleReport Judge(Mesh2Input input, Mesh2Output output) => Oracle.Check(input, output, new OracleExpect { Milestone = Milestone.M3 });

        static bool Same(Mesh2Output a, Mesh2Output b) => a.VX.SequenceEqual(b.VX) && a.VY.SequenceEqual(b.VY) && a.Triangles.SelectMany(t => t).SequenceEqual(b.Triangles.SelectMany(t => t));

        static Mesh2Input Fuzz(int seed, double angle, bool constrainedQuality, double snap = 0)
        {
            var input = QualityMesh2LensDeletionTests.Fuzz(seed, angle, snap);
            input.ConstrainedQuality = constrainedQuality;
            return input;
        }

        /// <summary>
        /// each lever alone and both: every mesh passes the oracle, and each saves triangles summed over the seeds against neither (the
        /// defaults are both)
        /// </summary>
        [Theory]
        [InlineData(20.0, false)]
        [InlineData(25.0, true)]
        [InlineData(30.0, false)]
        public void Fuzz_EachLeverSavesTriangles_AndEveryMeshPasses(double angle, bool constrainedQuality)
        {
            var totals = new long[4];
            for (int seed = 0; seed < 24; ++seed) {
                var input = Fuzz(6000 + seed, angle, constrainedQuality);
                var variants = new[] { Run(input, false, false), Run(input, true, false), Run(input, false, true), Run(input) };
                for (int i = 0; i < 4; ++i) {
                    Assert.Equal(Mesh2Status.Success, variants[i].Status);
                    Assert.False(variants[i].SteinerLimitReached, "seed " + seed);
                    var report = Judge(input, variants[i]);
                    Assert.True(report.Ok, "seed " + seed + " variant " + i + ": " + report);
                    totals[i] += variants[i].Triangles.Length;
                }
                Assert.True(Same(variants[3], Run(input, true, true)), "the defaults are not both levers");
            }
            Assert.True(totals[1] < totals[0], "worst first: " + totals[1] + " against " + totals[0]);
            Assert.True(totals[2] < totals[0], "best candidate: " + totals[2] + " against " + totals[0]);
            Assert.True(totals[3] < totals[0], "both: " + totals[3] + " against " + totals[0]);
        }

        /// <summary>
        /// the petal's candidates (grading step 2, the default) against step 1's on the bisector: every mesh passes the oracle, in
        /// both modes and on the snap grid, and the petal saves triangles summed over the seeds
        /// </summary>
        [Theory]
        [InlineData(20.0, false, 0.0)]
        [InlineData(30.0, true, 0.0)]
        [InlineData(25.0, false, 0.25)]
        public void Petal_SavesTriangles_AndEveryMeshPasses(double angle, bool constrainedQuality, double snap)
        {
            long bisector = 0, petal = 0;
            for (int seed = 0; seed < 24; ++seed) {
                var input = Fuzz(6300 + seed, angle, constrainedQuality, snap);
                Mesh2Output withPetal = Run(input), onBisector;
                QualityMesh2.Refiner.PetalForBenchmarks = false;
                try { onBisector = Run(input); } finally { QualityMesh2.Refiner.PetalForBenchmarks = null; }
                foreach (var o in new[] { withPetal, onBisector }) {
                    Assert.Equal(Mesh2Status.Success, o.Status);
                    Assert.False(o.SteinerLimitReached, "seed " + seed);
                    var report = Judge(input, o);
                    Assert.True(report.Ok, "seed " + seed + ": " + report);
                }
                bisector += onBisector.Triangles.Length; petal += withPetal.Triangles.Length;
            }
            Assert.True(petal < bisector, "the petal: " + petal + " against " + bisector + " on the bisector");
        }

        /// <summary>
        /// the bound in Score (a candidate that removes fewer bad triangles than the best score so far is refused without its fan) is
        /// exact: with it switched off every mesh and every pick are the same, over the fuzz in both modes and on the grid (a bound
        /// that also refused an equal score would lose the tie to the larger radius: such ties occur in these seeds)
        /// </summary>
        [Theory]
        [InlineData(20.0, false, 0.0)]
        [InlineData(30.0, true, 0.0)]
        [InlineData(25.0, false, 0.25)]
        [InlineData(30.0, false, 0.0)]
        public void ScoreBound_LeavesEveryChoiceUnchanged(double angle, bool constrainedQuality, double snap)
        {
            for (int seed = 0; seed < 24; ++seed) {
                var input = Fuzz(6400 + seed, angle, constrainedQuality, snap);
                var withBound = new List<(double, double, bool, Vector2d)>();
                var o = Run(input, picked: (f, r, other, p) => withBound.Add((f, r, other, p)));
                var withoutBound = new List<(double, double, bool, Vector2d)>();
                QualityMesh2.Refiner.ScoreBoundOffForTests = true;
                Mesh2Output u;
                try { u = Run(input, picked: (f, r, other, p) => withoutBound.Add((f, r, other, p))); }
                finally { QualityMesh2.Refiner.ScoreBoundOffForTests = false; }
                Assert.True(Same(o, u), "seed " + seed + ": the meshes differ");
                Assert.Equal(withoutBound, withBound);
            }
        }

        /// <summary>
        /// the floor: a chosen point is never nearer to the mesh than the default point (its insertion radius at least the default's),
        /// a choice is made only where the default point would be inserted (its radius is positive), points other than the default
        /// are chosen, and the chosen points are the points inserted (on the grid already rounded); on the grid as well
        /// </summary>
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.25)]
        public void Picks_KeepTheFloor(double snap)
        {
            int picks = 0, others = 0, inOutput = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var input = Fuzz(6100 + seed, new[] { 20.0, 25, 30 }[seed % 3], seed % 2 == 0, snap);
                var chosen = new List<Vector2d>();
                var o = Run(input, picked: (floor, radius, other, p) => {
                    Assert.True(floor > 0, "the default point does not count: " + floor);
                    Assert.True(radius >= floor, radius + " below the floor " + floor);
                    ++picks; if (other) ++others;
                    chosen.Add(p);
                });
                Assert.Equal(Mesh2Status.Success, o.Status);
                // the point chosen is the point inserted (on the grid: scored where it is inserted, at its pixel centre, and refused
                // where a constraint crosses its pixel). Without lenses nothing is deleted, so every chosen point is in the output; in
                // the constrained quality mode lens deletion may remove some again
                var vertices = new HashSet<Vector2d>(Enumerable.Range(0, o.VX.Length).Select(i => new Vector2d(o.VX[i], o.VY[i])));
                int found = chosen.Count(vertices.Contains);
                if (!input.ConstrainedQuality) Assert.True(found == chosen.Count, "seed " + seed + ": " + (chosen.Count - found) + " chosen points not inserted");
                inOutput += found;
            }
            Assert.True(picks > 0 && others > 0, picks + " choices, " + others + " not the default point");
            Assert.True(2 * inOutput > picks, inOutput + " of " + picks + " chosen points in the output");
        }

        /// <summary>
        /// on the grid a candidate whose pixel a constraint crosses does not count (the insertion would refuse it and fall back to the
        /// circumcentre): every chosen point is inserted. Found by a search over 27 000 fuzz runs for a choice that is refused; this is
        /// the one input where it happens when the pixel check is left out
        /// </summary>
        [Theory]
        [InlineData(97, 0.25, 30.0)]
        public void Grid_NoChoiceInAConstrainedPixel(int seed, double snap, double angle)
        {
            var input = QualityMesh2LensDeletionTests.Fuzz(seed, angle, snap);
            input.ConstrainedQuality = false;
            var chosen = new List<Vector2d>();
            var o = Run(input, picked: (f, r, other, p) => chosen.Add(p));
            Assert.Equal(Mesh2Status.Success, o.Status);
            var vertices = new HashSet<Vector2d>(Enumerable.Range(0, o.VX.Length).Select(i => new Vector2d(o.VX[i], o.VY[i])));
            Assert.True(chosen.Count > 0);
            Assert.All(chosen, p => Assert.Contains(p, vertices));
            Assert.True(Judge(input, o).Ok);
        }

        /// <summary>
        /// on the snap grid: every mesh passes the oracle (every vertex of refinement on a pixel centre, no chains coinciding or pinched:
        /// the oracle's OffGrid, RefinementCoincidence and RefinementPinch), and the levers change meshes there
        /// </summary>
        [Fact]
        public void GridFuzz_PassesTheOracle()
        {
            int differ = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var input = Fuzz(6200 + seed, new[] { 20.0, 25, 30 }[seed % 3], seed % 2 == 0, new[] { 0.25, 0.5, 0.3, 1.0 / 3, 0.125 }[seed % 5]);
                var o = Run(input);
                Assert.Equal(Mesh2Status.Success, o.Status);
                var report = Judge(input, o);
                Assert.True(report.Ok, "seed " + seed + ": " + report);
                if (!Same(o, Run(input, false, false))) ++differ;
            }
            Assert.True(differ > 0, "the levers changed no mesh on the grid");
        }

        /// <summary> the star polygon fuzz on the grid in both modes at 20 and 25 degrees: no seed rejected that is accepted without the levers </summary>
        [Fact]
        public void StarFuzz_NoNewRejections()
        {
            var worse = new List<int>();
            for (int seed = 0; seed < 300; ++seed) {
                var input = StarPolygonFuzz.Make(seed);
                input.ConstrainedQuality = seed % 3 == 0;
                input.MinAngleDeg = seed % 2 == 0 ? 20 : 25;
                var o = Run(input); var without = Run(input, false, false);
                bool ok = (o.Status == Mesh2Status.Success || o.Status == Mesh2Status.Empty) && Judge(input, o).Ok;
                bool okWithout = (without.Status == Mesh2Status.Success || without.Status == Mesh2Status.Empty) && Judge(input, without).Ok;
                if (okWithout && !ok) worse.Add(seed);
            }
            Assert.Empty(worse);
        }

        /// <summary> without an angle bound (size refinement only) neither lever is used: the meshes are those of the queue in order and the
        /// circumcentres (no triangle is below a bound of 0, so none is ordered or bad by its angle) </summary>
        [Fact]
        public void SizeOnly_Unchanged()
        {
            for (int seed = 0; seed < 12; ++seed) {
                var input = Fuzz(6300 + seed, 0, seed % 2 == 0);
                input.MinAngleDeg = 0; input.MaxArea = 0.5;
                var o = Run(input);
                Assert.Equal(Mesh2Status.Success, o.Status);
                Assert.True(o.Triangles.Length > 200, "seed " + seed + ": no size refinement");
                Assert.True(Same(o, Run(input, false, false)), "seed " + seed);
                Assert.True(Same(o, Run(input, true, true)), "seed " + seed);
            }
        }

        /// <summary> a candidate is rounded to the grid only when its pixel index fits (|coordinate| / W below 2^52, the bound of the exact
        /// circumcentre's pixel): the grid's rounding throws far beyond it (review of #375: a sliver's far bisector point) </summary>
        [Fact]
        public void RoundableOnGrid_GuardsTheRounding()
        {
            var grid = new SnapGrid(0.25);
            Assert.True(QualityMesh2.Refiner.RoundableOnGrid(grid, new Vector2d(1e6, -3)));
            Assert.True(QualityMesh2.Refiner.RoundableOnGrid(null, new Vector2d(1e30, 0)));
            Assert.False(QualityMesh2.Refiner.RoundableOnGrid(grid, new Vector2d(1e30, 0)));
            Assert.False(QualityMesh2.Refiner.RoundableOnGrid(grid, new Vector2d(0, -Math.Pow(2, 51))));   // 2^53 pixels of 1/4
            Assert.True(QualityMesh2.Refiner.RoundableOnGrid(grid, new Vector2d(0, Math.Pow(2, 49))));     // 2^51 pixels
            Assert.False(QualityMesh2.Refiner.RoundableOnGrid(grid, new Vector2d(double.NaN, 0)));
            Assert.False(QualityMesh2.Refiner.RoundableOnGrid(null, new Vector2d(2e70, 0)));
            Assert.ThrowsAny<Exception>(() => grid.Round(new Vector2d(1e30, 0)));   // what the guard keeps away
        }

        /// <summary> the benchmark counts chosen points apart from off-centres and circumcentres: as many as the choices of a point other
        /// than the default </summary>
        [Fact]
        public void Counts_ChosenPointsApart()
        {
            var input = Fuzz(6003, 25, false);
            var counts = new long[8];
            int others = 0;
            QualityMesh2.Refiner.CountsForBenchmarks = counts;
            try { Run(input, picked: (f, r, other, p) => { if (other) ++others; }); }
            finally { QualityMesh2.Refiner.CountsForBenchmarks = null; }
            Assert.True(others > 0);
            Assert.Equal(others, counts[7]);
        }

        // ------------------------------------------------------------ invariance, reuse, determinism

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        static Mesh2Input Scaled(Mesh2Input input, Func<double, double, Vector2d> map, double tolerance)
        {
            var moved = new Mesh2Input {
                X = (double[])input.X.Clone(), Y = (double[])input.Y.Clone(), MinAngleDeg = input.MinAngleDeg, SteinerLimit = input.SteinerLimit,
                ConstrainedQuality = input.ConstrainedQuality, SnapTolerance = tolerance,
            };
            moved.Rings.AddRange(input.Rings); moved.Segments.AddRange(input.Segments);
            for (int i = 0; i < input.Count; ++i) { var q = map(input.X[i], input.Y[i]); moved.X[i] = q.x; moved.Y[i] = q.y; }
            return moved;
        }

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Similarity_WithTheLevers(string name)
        {
            var s = Similarity.ByName(name);
            foreach (bool cq in new[] { false, true }) {
                var plain = Fuzz(6003, 25, cq);
                var moved = Scaled(plain, (x, y) => { var q = s.Apply(new Vector3d(x, y, 0)); return new Vector2d(q.x, q.y); }, 0);
                var b = Run(moved);
                var report = Judge(moved, b);
                Assert.True(report.Ok, name + ": " + report);
                if (s.IsExact) {
                    int others = 0;
                    var a = Run(plain, picked: (f, r, other, p) => { if (other) ++others; });
                    Assert.True(others > 0, "no point other than the default chosen");
                    Assert.Equal(a.VX.Select(v => v * s.Scale), b.VX);
                    Assert.Equal(a.VY.Select(v => v * s.Scale), b.VY);
                    Assert.Equal(a.Triangles.SelectMany(t => t), b.Triangles.SelectMany(t => t));
                }
            }
        }

        /// <summary> scaled by 2^-500 and 2^500, with and without the grid: the same mesh bit for bit (the scores are computed in the
        /// triangle's frame scaled to unit size, so they neither underflow nor overflow) </summary>
        [Theory]
        [InlineData(-500, 0.0, false)]
        [InlineData(200, 0.0, false)]
        [InlineData(-500, 0.25, false)]
        [InlineData(200, 0.25, false)]
        [InlineData(-500, 0.0, true)]
        [InlineData(200, 0.25, true)]
        public void PowerOfTwoScale_IsBitIdentical(int exponent, double snap, bool constrainedQuality)
        {
            double f = Math.Pow(2, exponent);
            var plain = Fuzz(6004, 25, constrainedQuality, snap);
            var moved = Scaled(plain, (x, y) => new Vector2d(x * f, y * f), snap * f);
            var a = Run(plain); var b = Run(moved);
            Assert.Equal(Mesh2Status.Success, a.Status);
            Assert.Equal(a.VX.Select(v => v * f), b.VX);
            Assert.Equal(a.VY.Select(v => v * f), b.VY);
            Assert.Equal(a.Triangles.SelectMany(t => t), b.Triangles.SelectMany(t => t));
        }

        [Fact]
        public void Reuse_And_Parallel_RunsAreIdentical()
        {
            var mesher = new QualityMesh2 { MinAngle = 25, Conforming = false };
            var input = ConstrainedDelaunayMesh2Candidate.Convert(Fuzz(6003, 25, true));
            var first = mesher.Compute(input).Mesh;
            var results = new ConstrainedMesh2[8];
            Parallel.For(0, results.Length, i => results[i] = mesher.Compute(input).Mesh);
            foreach (var m in results.Concat(new[] { mesher.Compute(input).Mesh })) {
                Assert.Equal(first.Vertices, m.Vertices);
                Assert.Equal(first.Triangles, m.Triangles);
                Assert.Equal(first.BadTriangles, m.BadTriangles);
            }
        }

        /// <summary>
        /// The 45-degree half-cotangent cap is cot(22.5°) = 1 + sqrt(2) (insertion radius 1 / (2 sin 22.5°) ~= 1.3066 l,
        /// strictly above the 2 / sqrt(3) l ~= 1.1547 l diametral-lens margin and below the sqrt(2) l diametral-circle margin).
        /// It applies only under constrained diametral lenses off the snap grid (!Conforming, MinAngle <= 25.65°, lenses active,
        /// bestCandidate active, grid == null) and is bypassed everywhere else.
        /// </summary>
        [Fact]
        public void OffCentreCap_IsCot22_5_AndExpandsEdgeLength()
        {
            double cap = QualityMesh2.Refiner.DefaultOffCentreHalfCotCap;
            Assert.Equal(1.0 + Math.Sqrt(2.0), cap);
            double s45 = Math.Sin(45.0 * Math.PI / 180.0);
            Assert.Equal(1.0, cap / QualityMesh2.Refiner.HalfCot(s45 * s45), 14);
            Assert.True(QualityMesh2.Refiner.OffCentre(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.5, 10), cap, out var p));
            double r = p.Distance(new Vector2d(0, 0));
            Assert.True(r > 1.306 && r < 1.307, "expected insertion radius ~= 1.3066, got " + r);
            Assert.True(r * Math.Sqrt(3.0) / 2.0 > 1.13, "diametral-lens expansion margin must hold");
            Assert.True(r < Math.Sqrt(2.0), "below diametral-circle margin (so diametral circles must stay uncapped)");

            Mesh2Output RunWith(Mesh2Input inp, bool? best = null, bool? lenses = null, double? capOverride = null)
            {
                QualityMesh2.Refiner.LensesForBenchmarks = lenses;
                QualityMesh2.Refiner.OffCentreCapForBenchmarks = capOverride;
                try { return Run(inp, best: best); }
                finally {
                    QualityMesh2.Refiner.LensesForBenchmarks = null;
                    QualityMesh2.Refiner.OffCentreCapForBenchmarks = null;
                }
            }
            Mesh2Output RunUncapped(Mesh2Input inp, bool? best = null, bool? lenses = null)
                => RunWith(inp, best: best, lenses: lenses, capOverride: double.PositiveInfinity);

            // Conforming mode (Conforming == true) stays uncapped, even if LensesForBenchmarks is forced true.
            var confCluster = QualityMesh2GradingTests.Cluster(false);
            Assert.True(Same(Run(confCluster), RunUncapped(confCluster)));
            Assert.True(Same(RunWith(confCluster, lenses: true), RunUncapped(confCluster, lenses: true)));

            // Constrained above 25.65° (sin^2 > 3/16, diametral circles) stays uncapped, including just above the threshold
            // (25.66°) and even if LensesForBenchmarks is forced true.
            var justAbove = Fuzz(7250, 25.66, true);
            Assert.True(Same(Run(justAbove), RunUncapped(justAbove)));
            Assert.True(Same(RunWith(justAbove, lenses: true), RunUncapped(justAbove, lenses: true)));
            var above30 = Fuzz(7250, 30.0, true);
            Assert.True(Same(Run(above30), RunUncapped(above30)));

            // Diametral circles forced via LensesForBenchmarks = false stay uncapped on constrained 20° (kills dropping lenses guard).
            var cqCluster = QualityMesh2GradingTests.Cluster(true);
            Assert.True(Same(RunWith(cqCluster, lenses: false), RunUncapped(cqCluster, lenses: false)));

            // Cap above rawHalfCot (cot(10°) ~= 5.67 < 10.0) keeps rawHalfCot unchanged (kills Math.Min -> Math.Max mutant).
            Assert.True(Same(RunWith(cqCluster, capOverride: 10.0), RunUncapped(cqCluster)));

            // Size-only refinement (MinAngle == 0) is unaffected by the cap.
            var sizeOnly = Fuzz(7251, 0, true);
            sizeOnly.MaxArea = 1.0;
            Assert.True(Same(Run(sizeOnly), RunUncapped(sizeOnly)));

            // BestCandidate == false bypasses the cap (directly kills dropping the bestCandidate guard).
            Assert.True(Same(Run(cqCluster, best: false), RunUncapped(cqCluster, best: false)));

            // Snap-grid runs (grid != null) bypass the cap (directly kills dropping the grid == null guard).
            var snapped = Fuzz(7252, 25, true);
            snapped.SnapTolerance = 1.0 / 64;
            var snapDefault = Run(snapped);
            Assert.True(Judge(snapped, snapDefault).Ok);
            Assert.True(Same(snapDefault, RunUncapped(snapped)));
        }

        /// <summary>
        /// Under constrained diametral lenses off the snap grid (!Conforming, MinAngle <= arcsin(sqrt(3)/4) ~= 25.659°), capping halfCot at
        /// cot(45° / 2) = 1 + sqrt(2) inside BestCandidate saves substantial triangles over uncapped Ungor off-centres on graded
        /// inputs (fails on master before the cap: master gives 220 triangles on f-11/a @20 constrained, capped gives 159),
        /// unlocks non-default petal candidates, stays active just below the 25.659° lens boundary (25.65°), and passes the oracle.
        /// </summary>
        [Fact]
        public void OffCentreCap_SavesTrianglesOverUncapped_AndUnlocksPetal()
        {
            var input = QualityMesh2GradingTests.Cluster(true);
            int chosenOutside45 = 0;
            var capped = Run(input, picked: (floor, radius, other, p) => {
                Assert.True(radius >= floor);
                if (other && radius > floor * 1.05) ++chosenOutside45;
            });
            Mesh2Output uncapped;
            QualityMesh2.Refiner.OffCentreCapForBenchmarks = double.PositiveInfinity;
            try { uncapped = new QualityMesh2Candidate().Run(input); }
            finally { QualityMesh2.Refiner.OffCentreCapForBenchmarks = null; }

            Assert.Equal(Mesh2Status.Success, capped.Status);
            Assert.True(Judge(input, capped).Ok);
            Assert.True(capped.Triangles.Length < uncapped.Triangles.Length,
                $"constrained @20: capped {capped.Triangles.Length} should beat uncapped {uncapped.Triangles.Length}");
            Assert.True(capped.Triangles.Length <= 165,
                $"constrained @20: expected <= 165 triangles on f-11/a (master was 220), got {capped.Triangles.Length}");
            Assert.True(chosenOutside45 > 0, "expected petal picks beyond the 45° off-centre floor");

            // Just below the lens boundary (25.65° < arcsin(sqrt(3)/4) ~= 25.659°, sin^2 <= 3/16) is capped and beats uncapped in
            // total triangles; 20° and 25° constrained fuzz batches also beat uncapped and pass the oracle.
            foreach (double angle in new[] { 20.0, 25.0, 25.65 }) {
                long capTotal = 0, uncapTotal = 0;
                for (int seed = 0; seed < 12; ++seed) {
                    var fuzz = Fuzz(7200 + seed, angle, true);
                    var c = Run(fuzz);
                    Mesh2Output u;
                    QualityMesh2.Refiner.OffCentreCapForBenchmarks = double.PositiveInfinity;
                    try { u = new QualityMesh2Candidate().Run(fuzz); }
                    finally { QualityMesh2.Refiner.OffCentreCapForBenchmarks = null; }
                    Assert.True(Judge(fuzz, c).Ok, $"angle={angle} seed={seed}");
                    capTotal += c.Triangles.Length;
                    uncapTotal += u.Triangles.Length;
                }
                Assert.True(capTotal < uncapTotal, $"angle={angle} constrained: capped {capTotal} vs uncapped {uncapTotal}");
            }
        }

        /// <summary>
        /// Invariance over Similarity.All2D(), bit-identical 2^-500 / 2^200 scaling, single-instance reuse across distinct inputs,
        /// and shared-instance parallel determinism on the constrained graded cluster with the 45-degree halfCot cap active.
        /// </summary>
        [Fact]
        public void OffCentreCap_Invariance_Reuse_Determinism()
        {
            var baseInput = QualityMesh2GradingTests.Cluster(true);
            var baseline = Run(baseInput);
            Assert.True(Judge(baseInput, baseline).Ok);

            foreach (var s in Similarity.All2D()) {
                var moved = Scaled(baseInput, (x, y) => s.Apply2d(new Vector2d(x, y)), 0);
                var res = Run(moved);
                Assert.Equal(Mesh2Status.Success, res.Status);
                Assert.True(Judge(moved, res).Ok, s.Name);
                if (s.IsExact) {
                    Assert.Equal(baseline.VX.Select(v => v * s.Scale), res.VX);
                    Assert.Equal(baseline.VY.Select(v => v * s.Scale), res.VY);
                    Assert.Equal(baseline.Triangles.SelectMany(t => t), res.Triangles.SelectMany(t => t));
                }
            }
            foreach (int exp in new[] { -500, 200 }) {
                double f = Math.Pow(2, exp);
                var moved = Scaled(baseInput, (x, y) => new Vector2d(x * f, y * f), 0);
                var res = Run(moved);
                Assert.Equal(baseline.VX.Select(v => v * f), res.VX);
                Assert.Equal(baseline.VY.Select(v => v * f), res.VY);
                Assert.Equal(baseline.Triangles.SelectMany(t => t), res.Triangles.SelectMany(t => t));
            }

            // Reuse a single QualityMesh2 instance across distinct inputs A -> B and compare B against a fresh instance.
            var mesher = new QualityMesh2 { MinAngle = 20, Conforming = false };
            var g3InA = ConstrainedDelaunayMesh2Candidate.Convert(baseInput);
            var g3InB = ConstrainedDelaunayMesh2Candidate.Convert(Fuzz(7201, 20, true));
            var firstA = mesher.Compute(g3InA).Mesh;
            var reusedB = mesher.Compute(g3InB).Mesh;
            var freshB = new QualityMesh2 { MinAngle = 20, Conforming = false }.Compute(g3InB).Mesh;
            Assert.Equal(freshB.Vertices, reusedB.Vertices);
            Assert.Equal(freshB.Triangles, reusedB.Triangles);
            Assert.Equal(freshB.BadTriangles, reusedB.BadTriangles);

            var par = new ConstrainedMesh2[8];
            Parallel.For(0, par.Length, i => par[i] = mesher.Compute(g3InA).Mesh);
            foreach (var m in par) {
                Assert.Equal(firstA.Vertices, m.Vertices);
                Assert.Equal(firstA.Triangles, m.Triangles);
                Assert.Equal(firstA.BadTriangles, m.BadTriangles);
            }
        }

        /// <summary>
        /// Helper running <see cref="QualityMesh2Candidate"/> with <see cref="QualityMesh2.GradedMinAreaFirst"/> set on this thread.
        /// </summary>
        static Mesh2Output RunGraded(Mesh2Input inp, bool gradedMinAreaFirst = true, bool? best = null, bool? smallArea = null, bool? expanded = null, Action<double, double, bool, Vector2d> picked = null)
        {
            QualityMesh2Candidate.GradedMinAreaFirstForBenchmarks = gradedMinAreaFirst;
            QualityMesh2.Refiner.SmallAreaFirstForBenchmarks = smallArea;
            QualityMesh2.Refiner.ExpandedPetalForBenchmarks = expanded;
            try { return Run(inp, best: best, picked: picked); }
            finally {
                QualityMesh2Candidate.GradedMinAreaFirstForBenchmarks = false;
                QualityMesh2.Refiner.SmallAreaFirstForBenchmarks = null;
                QualityMesh2.Refiner.ExpandedPetalForBenchmarks = null;
            }
        }

        /// <summary>
        /// <see cref="QualityMesh2.GradedMinAreaFirst"/> defaults to <c>false</c> and leaves default output bit-identical to
        /// <c>master</c> (worst-angle-first, 3 petal arc points per side) on representative golden rows in both conforming and
        /// constrained modes (verified by exact vertex/triangle hashes computed on <c>origin/master</c> <c>2674ba93</c> so even a
        /// count-neutral change of the default path fails), while setting <c>GradedMinAreaFirst = true</c> cuts triangle counts
        /// and stays oracle-valid.
        /// </summary>
        [Fact]
        public void GradedMinAreaAndExpandedPetal_DefaultOff_BitIdenticalToMaster()
        {
            Assert.False(new QualityMesh2().GradedMinAreaFirst);

            static ulong MeshHash(ConstrainedMesh2 m)
            {
                ulong h = 14695981039346656037UL;
                void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
                Mix((ulong)m.Vertices.Count);
                foreach (var v in m.Vertices) { Mix((ulong)BitConverter.DoubleToInt64Bits(v.x)); Mix((ulong)BitConverter.DoubleToInt64Bits(v.y)); }
                Mix((ulong)m.Triangles.Count);
                foreach (var t in m.Triangles) { Mix((ulong)t.a); Mix((ulong)t.b); Mix((ulong)t.c); }
                return h;
            }

            // Hashes computed on origin/master 2674ba93 (vertices bit-for-bit + triangle vertex indices).
            var cases = new (string name, Mesh2Input input, int masterTriangles, ulong masterHash, int gradedTriangles)[] {
                ("f-11/a@20 cf", QualityMesh2GradingTests.Cluster(false), 215, 0x4a20adc7e86130f5UL, 165),
                ("f-11/a@20 cq", QualityMesh2GradingTests.Cluster(true), 159, 0x9077b20cc4a35e2fUL, 123),
                ("f-11/a@30 cf", new B().Square(1).Point(0.5, 0.5).Point(0.5 + Math.Pow(2, -20), 0.5).Point(0.5, 0.5 + Math.Pow(2, -20)).Min(30).Build(), 697, 0xf9beceec3601d9f9UL, 638),
                ("f-11/b@20 cf", new B().Square(1).Point(0.5, 0.5).Point(0.5 + Math.Pow(2, -33), 0.5).Point(0.5, 0.5 + Math.Pow(2, -33)).Min(20).Build(), 363, 0xcca73edd8356b2edUL, 293),
                ("f-11/b@20 cq", new B().Square(1).Point(0.5, 0.5).Point(0.5 + Math.Pow(2, -33), 0.5).Point(0.5, 0.5 + Math.Pow(2, -33)).Min(20).Build(), 249, 0x32c679ac648f3f54UL, 203),
            };
            cases[2].input.Conforming = true;
            cases[3].input.Conforming = true;
            cases[4].input.ConstrainedQuality = true;

            foreach (var (name, inp, masterT, masterHash, gradedT) in cases) {
                var g3In = ConstrainedDelaunayMesh2Candidate.Convert(inp);
                bool conforming = !inp.ConstrainedQuality;
                double deg = inp.MinAngleDeg ?? 20.0;

                // Default (GradedMinAreaFirst = false) must match master's exact count and bit-for-bit vertex/triangle hash
                // and be bit-identical to explicitly disabling both levers.
                var defRes = new QualityMesh2 { MinAngle = deg, Conforming = conforming }.Compute(g3In);
                Assert.Equal(Triangulation2Status.Success, defRes.Status);
                Assert.Equal(masterT, defRes.Mesh.Triangles.Count);
                Assert.Equal(masterHash, MeshHash(defRes.Mesh));

                QualityMesh2.Refiner.SmallAreaFirstForBenchmarks = false;
                QualityMesh2.Refiner.ExpandedPetalForBenchmarks = false;
                ConstrainedTriangulation2Result offRes;
                try { offRes = new QualityMesh2 { MinAngle = deg, Conforming = conforming }.Compute(g3In); }
                finally { QualityMesh2.Refiner.SmallAreaFirstForBenchmarks = null; QualityMesh2.Refiner.ExpandedPetalForBenchmarks = null; }

                Assert.Equal(offRes.Mesh.Vertices, defRes.Mesh.Vertices);
                Assert.Equal(offRes.Mesh.Triangles, defRes.Mesh.Triangles);
                Assert.Equal(offRes.Mesh.BadTriangles, defRes.Mesh.BadTriangles);

                // Opt-in GradedMinAreaFirst = true cuts triangle counts and passes the oracle.
                var onOut = RunGraded(inp, gradedMinAreaFirst: true);
                Assert.Equal(Mesh2Status.Success, onOut.Status);
                Assert.True(Judge(inp, onOut).Ok, name);
                Assert.Equal(gradedT, onOut.Triangles.Length);
                Assert.True(onOut.Triangles.Length < defRes.Mesh.Triangles.Count, name);
            }
        }

        /// <summary>
        /// Opt-in <see cref="QualityMesh2.GradedMinAreaFirst"/> (smallest-area-first heap ordering + expanded petal boundary candidates:
        /// 5 arc points per side + Voronoi-edge/petal-circle intersections) activates only when
        /// <c>GradedMinAreaFirst &amp;&amp; bestCandidate &amp;&amp; !hasSizeBound &amp;&amp; !hasMax &amp;&amp; grid == null</c>.
        /// Verifies all 5 bypass guards, confirms both levers reduce triangle counts while strictly preserving the BestCandidate
        /// insertion-radius floor (<c>radius >= floor</c>), pins counts killing scale-exponent (<c>2*ex+ea</c>) and constrained-edge
        /// (<c>k.Seg[e] >= 0</c>) mutants, and verifies oracle validity in both modes.
        /// </summary>
        [Fact]
        public void GradedMinAreaAndExpandedPetal_Guards_Savings_AndFloor()
        {
            // 1. Guard checks: disabling both levers must be bit-identical when any of the 5 guard clauses is false.
            var clusterConf = QualityMesh2GradingTests.Cluster(false);
            Assert.True(Same(RunGraded(clusterConf, gradedMinAreaFirst: false), RunGraded(clusterConf, gradedMinAreaFirst: false, smallArea: false, expanded: false)));
            Assert.True(Same(RunGraded(clusterConf, gradedMinAreaFirst: true, best: false), RunGraded(clusterConf, gradedMinAreaFirst: true, best: false, smallArea: false, expanded: false)));

            var withArea = Fuzz(7301, 25, false);
            withArea.MaxArea = 0.5;
            Assert.True(Same(RunGraded(withArea, gradedMinAreaFirst: true), RunGraded(withArea, gradedMinAreaFirst: true, smallArea: false, expanded: false)));

            var withMax = QualityMesh2GradingTests.Cluster(false);
            withMax.MaxAngleDeg = 100;
            Assert.True(Same(RunGraded(withMax, gradedMinAreaFirst: true), RunGraded(withMax, gradedMinAreaFirst: true, smallArea: false, expanded: false)));

            var snapped = Fuzz(7302, 25, false);
            snapped.SnapTolerance = 1.0 / 64;
            var snapRes = RunGraded(snapped, gradedMinAreaFirst: true);
            Assert.True(Judge(snapped, snapRes).Ok);
            Assert.True(Same(snapRes, RunGraded(snapped, gradedMinAreaFirst: true, smallArea: false, expanded: false)));

            // 2. Both levers active on pure angle-bound grading: beats disabling either lever alone and disabling both, keeps floor.
            foreach (var (deg, cq, strictOverArea, expectedT) in new[] { (20.0, false, true, 165), (30.0, false, true, 638), (30.0, true, true, 638), (20.0, true, false, 123) }) {
                var input = QualityMesh2GradingTests.Cluster(cq);
                input.MinAngleDeg = deg;
                int floorChecks = 0, nonDefault = 0;
                var both = RunGraded(input, gradedMinAreaFirst: true, picked: (floor, radius, other, p) => {
                    Assert.True(floor > 0);
                    Assert.True(radius >= floor, $"radius {radius} below floor {floor}");
                    ++floorChecks;
                    if (other) ++nonDefault;
                });
                var neither = RunGraded(input, gradedMinAreaFirst: false);
                var areaOnly = RunGraded(input, gradedMinAreaFirst: true, smallArea: true, expanded: false);
                var petalOnly = RunGraded(input, gradedMinAreaFirst: true, smallArea: false, expanded: true);

                Assert.Equal(Mesh2Status.Success, both.Status);
                Assert.True(Judge(input, both).Ok, $"deg={deg} cq={cq}");
                Assert.True(floorChecks > 0 && nonDefault > 0);
                Assert.Equal(expectedT, both.Triangles.Length);
                Assert.True(both.Triangles.Length < neither.Triangles.Length,
                    $"deg={deg} cq={cq}: both {both.Triangles.Length} vs neither {neither.Triangles.Length}");
                Assert.True(both.Triangles.Length < petalOnly.Triangles.Length,
                    $"deg={deg} cq={cq}: both {both.Triangles.Length} vs petalOnly {petalOnly.Triangles.Length}");
                if (strictOverArea) {
                    Assert.True(both.Triangles.Length < areaOnly.Triangles.Length,
                        $"deg={deg} cq={cq}: both {both.Triangles.Length} vs areaOnly {areaOnly.Triangles.Length}");
                } else {
                    Assert.False(Same(both, areaOnly), $"deg={deg} cq={cq}: expected expanded petal active");
                }
            }

            // 3. Conforming 30-deg fuzz batch (with internal constraint segments): both levers save triangles over baseline,
            // pass the oracle on every seed, and exercise the k.Seg[e] >= 0 constraint barrier in the Voronoi-edge loop.
            long totalNew = 0, totalOld = 0;
            for (int seed = 0; seed < 12; ++seed) {
                var fuzz = Fuzz(7310 + seed, 30.0, false);
                var cur = RunGraded(fuzz, gradedMinAreaFirst: true);
                var old = RunGraded(fuzz, gradedMinAreaFirst: false);
                Assert.True(Judge(fuzz, cur).Ok, "seed " + seed);
                totalNew += cur.Triangles.Length;
                totalOld += old.Triangles.Length;
            }
            Assert.True(totalNew < totalOld, $"30-deg conforming fuzz: {totalNew} vs {totalOld}");

            // Pin f-10/a (square + horizontal segment + point 2^-20 above it, constrained 20°) with GradedMinAreaFirst = true
            // (re-pinned for #2557 canonical cocircular tie diagonals on the square: 200 triangles, was 193).
            var segInput = new B().Square(10).Seg(1, 5, 9, 5).Point(5, 5 + Math.Pow(2, -20)).Min(20).Build();
            segInput.ConstrainedQuality = true;
            var segRes = RunGraded(segInput, gradedMinAreaFirst: true);
            Assert.Equal(Mesh2Status.Success, segRes.Status);
            Assert.True(Judge(segInput, segRes).Ok);
            Assert.Equal(200, segRes.Triangles.Length);
        }

        /// <summary>
        /// With <see cref="QualityMesh2.GradedMinAreaFirst"/> enabled: invariance over <see cref="Similarity.All2D"/>, bit-identical
        /// <c>2^-500</c> / <c>2^200</c> scaling (verifying the normalized <c>(2*ex+ea, ScaleB(a,-ea))</c> heap key and normalized
        /// Voronoi-edge/petal-circle ray intersection without overflow or underflow), single-instance reuse across distinct inputs,
        /// and 8-thread parallel determinism in both conforming (30°) and constrained (20°) modes.
        /// </summary>
        [Theory]
        [InlineData(30.0, false)]
        [InlineData(20.0, true)]
        public void GradedMinAreaAndExpandedPetal_Invariance_Reuse_Determinism(double degrees, bool constrained)
        {
            var baseInput = QualityMesh2GradingTests.Cluster(constrained);
            baseInput.MinAngleDeg = degrees;
            var baseline = RunGraded(baseInput, gradedMinAreaFirst: true);
            Assert.Equal(Mesh2Status.Success, baseline.Status);
            Assert.True(Judge(baseInput, baseline).Ok);

            foreach (var s in Similarity.All2D()) {
                var moved = Scaled(baseInput, (x, y) => s.Apply2d(new Vector2d(x, y)), 0);
                var res = RunGraded(moved, gradedMinAreaFirst: true);
                Assert.Equal(Mesh2Status.Success, res.Status);
                Assert.True(Judge(moved, res).Ok, s.Name);
                if (s.IsExact) {
                    Assert.Equal(baseline.VX.Select(v => v * s.Scale), res.VX);
                    Assert.Equal(baseline.VY.Select(v => v * s.Scale), res.VY);
                    Assert.Equal(baseline.Triangles.SelectMany(t => t), res.Triangles.SelectMany(t => t));
                }
            }
            foreach (int exp in new[] { -500, 200 }) {
                double f = Math.Pow(2, exp);
                var moved = Scaled(baseInput, (x, y) => new Vector2d(x * f, y * f), 0);
                var res = RunGraded(moved, gradedMinAreaFirst: true);
                Assert.Equal(baseline.VX.Select(v => v * f), res.VX);
                Assert.Equal(baseline.VY.Select(v => v * f), res.VY);
                Assert.Equal(baseline.Triangles.SelectMany(t => t), res.Triangles.SelectMany(t => t));
            }

            var mesher = new QualityMesh2 { MinAngle = degrees, Conforming = !constrained, GradedMinAreaFirst = true };
            var g3InA = ConstrainedDelaunayMesh2Candidate.Convert(baseInput);
            var g3InB = ConstrainedDelaunayMesh2Candidate.Convert(Fuzz(7320, degrees, constrained));
            var firstA = mesher.Compute(g3InA).Mesh;
            var reusedB = mesher.Compute(g3InB).Mesh;
            var freshB = new QualityMesh2 { MinAngle = degrees, Conforming = !constrained, GradedMinAreaFirst = true }.Compute(g3InB).Mesh;
            Assert.Equal(freshB.Vertices, reusedB.Vertices);
            Assert.Equal(freshB.Triangles, reusedB.Triangles);
            Assert.Equal(freshB.BadTriangles, reusedB.BadTriangles);

            var par = new ConstrainedMesh2[8];
            Parallel.For(0, par.Length, i => par[i] = mesher.Compute(g3InA).Mesh);
            foreach (var m in par) {
                Assert.Equal(firstA.Vertices, m.Vertices);
                Assert.Equal(firstA.Triangles, m.Triangles);
                Assert.Equal(firstA.BadTriangles, m.BadTriangles);
            }
        }

        /// <summary>
        /// Direct test of the <c>TriangleQueue</c> sequence tie-break (<c>a.seq &lt; b.seq</c>) in both heap modes: smallest-area-first
        /// (<c>GradedMinAreaFirst = true</c>) and default worst-angle-first (<c>GradedMinAreaFirst = false</c>). Two congruent point
        /// triples placed symmetrically near <c>y = 0</c> and <c>y = 10</c> inside a dyadic <c>[0, 10] × [0, 10]</c> square create
        /// symmetric initial bad triangles with bit-identical area and <c>MinSin2</c> keys across <c>y = 5</c>. With #2557 lex-(x, y)
        /// canonical diagonals on the outer square, the earlier-enqueued symmetric bad triangle lies in <c>y &lt; 5</c> (previously
        /// <c>y &gt; 5</c> before #2557). Asserts that the first split point comes from whichever half appears earlier in CDT slot order
        /// and that the resulting mesh passes the oracle with zero bad triangles.
        /// </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void TriangleQueue_SeqTieBreak_PopsEarlierEnqueuedFirst(bool gradedMinAreaFirst)
        {
            var meshInput = new B()
                .Square(10)
                .Point(4, 0.25).Point(6, 0.25).Point(5, 0.5)
                .Point(4, 9.75).Point(6, 9.75).Point(5, 9.5)
                .Min(25).Build();
            meshInput.Conforming = true;
            var g3Input = ConstrainedDelaunayMesh2Candidate.Convert(meshInput);

            // Verify that the initial CDT actually contains tied symmetric bad triangles (bit-identical area and minSin2) on both sides of y = 5.
            var cdt = new ConstrainedDelaunayMesh2().Compute(g3Input).Mesh;
            var sidesByKey = new Dictionary<(double area2, double minSin2), (bool lo, bool hi)>();
            double sin2Min = Math.Pow(Math.Sin(25.0 * Math.PI / 180.0), 2);
            foreach (var t in cdt.Triangles) {
                var a = cdt.Vertices[t.a]; var b = cdt.Vertices[t.b]; var c = cdt.Vertices[t.c];
                double area2 = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                double ab2 = (b - a).LengthSquared, bc2 = (c - b).LengthSquared, ca2 = (a - c).LengthSquared;
                double minS2 = (area2 * area2) / Math.Max(ab2 * bc2, Math.Max(bc2 * ca2, ca2 * ab2));
                if (minS2 < sin2Min) {
                    double cy = (a.y + b.y + c.y) / 3.0;
                    var key = (area2, minS2);
                    sidesByKey.TryGetValue(key, out var s);
                    if (cy < 5.0) s.lo = true; else if (cy > 5.0) s.hi = true;
                    sidesByKey[key] = s;
                }
            }
            Assert.Contains(sidesByKey.Values, s => s.lo && s.hi);

            var picks = new List<Vector2d>();
            var output = RunGraded(meshInput, gradedMinAreaFirst: gradedMinAreaFirst, picked: (f, r, o, pt) => picks.Add(pt));
            Assert.Equal(Mesh2Status.Success, output.Status);
            Assert.True(Judge(meshInput, output).Ok);
            Assert.Empty(output.BadTriangles);
            Assert.True(picks.Count >= 2, "expected at least two bad-triangle picks");
            // Earlier-enqueued tied triangle lies in the y < 5 half under #2557 canonical diagonals (was y > 5 before #2557).
            Assert.True(picks[0].y < 5.0, $"expected first pick in y < 5 half (earlier seq), got {picks[0]}");
        }

        /// <summary>
        /// Pins the <see cref="ExactPredicates.Orient2d"/> pre-loop in <c>EvalSiftFan</c> with
        /// <see cref="QualityMesh2.GradedMinAreaFirst"/> enabled on a 40-octave cluster (20° conforming, 100 coarsening rounds):
        /// 196 triangles, oracle valid, zero bad triangles and zero sift mismatches; removing the orientation pre-loop changes the
        /// result to 192 triangles.
        /// </summary>
        [Fact]
        public void GradedMinAreaFirst_SiftFan_OrientationPreLoop_Pinned()
        {
            double e = Math.Pow(2, -40);
            var meshInput = new B().Square(1).Point(0.5, 0.5).Point(0.5 + e, 0.5).Point(0.5, 0.5 + e).Min(20).Build();
            meshInput.Conforming = true;
            var g3Input = ConstrainedDelaunayMesh2Candidate.Convert(meshInput);
            QualityMesh2.Refiner.SiftMismatchForTests = 0;
            var res = new QualityMesh2 { MinAngle = 20, Conforming = true, GradedMinAreaFirst = true, CoarseningRounds = 100 }.Compute(g3Input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(0, QualityMesh2.Refiner.SiftMismatchForTests);
            Assert.Empty(res.Mesh.BadTriangles);
            var output = ConstrainedDelaunayMesh2Candidate.Output(res);
            output.BadTriangles = res.Mesh.BadTriangles.ToArray();
            output.SteinerLimitReached = res.Mesh.SteinerLimitReached;
            Assert.True(Judge(meshInput, output).Ok);
            Assert.Equal(196, res.Mesh.Triangles.Count);
        }
    }
}

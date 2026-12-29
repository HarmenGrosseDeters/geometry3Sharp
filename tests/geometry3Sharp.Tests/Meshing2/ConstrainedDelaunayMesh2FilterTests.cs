using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The exact filters of <see cref="ConstrainedDelaunayMesh2"/> (#2220 PR 2): the near-point prefilter of <c>MergeNearPoints</c>
    /// (lexicographic order of the radix sorts, box of the tolerance) and the dense cell array of the cover grid
    /// (<c>CoverSubsegment</c>, <c>NearOtherSource</c>). The output is that of master c6abb1b4 bit for bit (pinned hashes of
    /// <see cref="FilterCases"/>), with the filters off or on.
    /// </summary>
    public class ConstrainedDelaunayMesh2FilterTests
    {
        // computed on master c6abb1b4 with FilterCases.cs (a separate worktree), before the filters
        static readonly Dictionary<string, ulong> Pins = new Dictionary<string, ulong> {
            { "merge-none", 0x35E200980FD29F6CUL },
            { "merge-x", 0xFE3D8B61321B6AE8UL },
            { "merge-y", 0xC54D4E3BBA3B636BUL },
            { "merge-diag", 0x90ADD08401A336C0UL },
            { "merge-offAxis", 0x48A2498D1524A47DUL },
            { "merge-dups", 0x2CA13A065C754533UL },
            { "merge-column", 0x3AC38F7E1B31A838UL },
            { "merge-columnPair", 0x27725F4B176601E8UL },
            { "merge-all", 0x3BEAE5AD248459EBUL },
            { "merge-sx0", 0x147078B6E8FFFA61UL },
            { "merge-sy0", 0x84EACDEE0DB4370FUL },
            { "merge-sx1", 0x147078B6E8FFFA61UL },
            { "merge-sy1", 0x84EACDEE0DB4370FUL },
            { "merge-sx2", 0x147078B6E8FFFA61UL },
            { "merge-sy2", 0x84EACDEE0DB4370FUL },
            { "merge-sx3", 0x147078B6E8FFFA61UL },
            { "merge-sy3", 0x84EACDEE0DB4370FUL },
            { "merge-sx4", 0x147078B6E8FFFA61UL },
            { "merge-sy4", 0x84EACDEE0DB4370FUL },
            { "merge-sx5", 0x147078B6E8FFFA61UL },
            { "merge-sy5", 0x84EACDEE0DB4370FUL },
            { "merge-sx6", 0x147078B6E8FFFA61UL },
            { "merge-sy6", 0x84EACDEE0DB4370FUL },
            { "merge-sx7", 0x147078B6E8FFFA61UL },
            { "merge-sy7", 0x84EACDEE0DB4370FUL },
            { "merge-hairm2", 0x7B4B8F528B13C283UL },
            { "merge-hairm1", 0xA46C4604C3B8769AUL },
            { "merge-hairp0", 0x0855B952F861C035UL },
            { "merge-hairp1", 0x6B2E906D6E247360UL },
            { "merge-hairp2", 0x7F6C490919654A4FUL },
            { "merge-hairp3", 0x0D04BD96D016B9BEUL },
            { "merge-hairp4", 0xC986A47100CC4975UL },
            { "merge-hairp6", 0x0DD0DE894665495BUL },
            { "merge-p2x0", 0x506F8BC22059A8E9UL },
            { "merge-p2y0", 0x9E4F99600927A8E9UL },
            { "merge-p2x1", 0xABE1352541F6820DUL },
            { "merge-p2y1", 0xEC37FA35B92C820DUL },
            { "merge-p2x2", 0x1BAB3BB5CA9F3D6BUL },
            { "merge-p2y2", 0x0F4725CD9D87871EUL },
            { "merge-p2x3", 0x3EA02CF6406028E9UL },
            { "merge-p2y3", 0xC6111FAE8C0628E9UL },
            { "merge-p2x4", 0xF407CC7761F6E7DFUL },
            { "merge-p2y4", 0x3EE869FCB5CAEFBAUL },
            { "merge-jitterColumn", 0x3EE0C7B4D7756E4FUL },
            { "merge-twoColumns", 0x303483EF652B30A8UL },
            { "merge-columnNear", 0x8A92B6D5F0BB17DBUL },
            { "cover", 0x10E336DB1060F812UL },
            { "cover-filler", 0x05D3DB569952C346UL },
            { "parcels12", 0x2929D0F6A40681A2UL },
            { "parcels30", 0x60B3A0308ABED752UL },
            { "cover-lockOnly", 0xCD829C690BFC5437UL },
            { "cover-pow2-m1", 0xA7DCD934DC51D4A2UL },
            { "cover-pow2-0", 0x6CE40B9A3CE10D82UL },
            { "cover-pow2-p1", 0xC1BE3AC7EEDE1594UL },
            { "cover-nested40", 0xC04916E536FE17F3UL },
            { "crossings300", 0xC26659BE029293B7UL },
            { "crossings600lock", 0x821BC31C6F8CF3D6UL }
        };

        static readonly Dictionary<string, ulong> QualityPins = new Dictionary<string, ulong> {
            { "quality-cover", 0x6833E1D02F94336FUL },
            { "quality-cover-angle", 0x6474CC82851CC053UL },
            { "quality-parcels", 0xAF6B84C78425257FUL },
            { "quality-merge-all", 0xF7A1F6CD36C1E649UL }
        };

        public static IEnumerable<object[]> QualityNames() => FilterCases.Quality().Select(c => new object[] { c.Key });

        [Theory]
        [MemberData(nameof(QualityNames))]
        public void QualityMesher_OutputIsBitIdenticalToMaster(string name)
        {
            // the refinement asks the cover grid alone (NearOtherSource), without the star of the cover test as a second chance
            var res = FilterCases.Quality().First(c => c.Key == name).Value();
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(QualityPins[name], FilterCases.Hash(res));
        }

        public static IEnumerable<object[]> CaseNames() => FilterCases.All().Select(c => new object[] { c.Key });

        static ConstrainedMesh2Input Case(string name) => FilterCases.All().First(c => c.Key == name).Value;

        static ConstrainedDelaunayMesh2.Builder Builder(ConstrainedMesh2Input input) => new ConstrainedDelaunayMesh2.Builder(input, true, default);

        [Fact]
        public void Pins_CoverEveryCase() => Assert.Equal(FilterCases.All().Select(c => c.Key).OrderBy(s => s), Pins.Keys.OrderBy(s => s));

        [Theory]
        [MemberData(nameof(CaseNames))]
        public void Output_IsBitIdenticalToMaster(string name)
        {
            var res = new ConstrainedDelaunayMesh2().Compute(Case(name));
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(Pins[name], FilterCases.Hash(res));
        }

        [Theory]
        [MemberData(nameof(CaseNames))]
        public void FiltersOff_And_HashGrid_GiveTheSameResult(string name)
        {
            // the unfiltered code paths stay reachable (flags for tests) and agree with the filtered ones
            ulong on = FilterCases.Hash(Builder(Case(name)).Run());
            var off = Builder(Case(name));
            off.NoMergePrefilter = true; off.ForceSparseGrid = true; off.NoCoverCertificate = true;
            Assert.Equal(on, FilterCases.Hash(off.Run()));
            Assert.Equal(Pins[name], on);
        }

        [Fact]
        public void MergeWork_NoPointWithinTolerance_SkipsTheHashCells_AndAPairBringsThemBack()
        {
            // (offAxis: near in one coordinate, beyond the tolerance in the other: outside the box, so no pair)
            foreach (var skipped in new[] { "none", "column", "offAxis" }) {
                var b = Builder(Case("merge-" + skipped));
                Assert.Equal(Triangulation2Status.Success, b.Run().Status);
                Assert.Equal(0L, b.WorkMergeInserts);
            }
            foreach (var paired in new[] { "x", "y", "diag", "dups", "columnPair", "all" }) {
                var b = Builder(Case("merge-" + paired));
                b.Run();
                Assert.True(b.WorkMergeInserts > 0, paired);
            }
            // a run of 300 equal x costs a few steps per point, not the square of the run
            var col = Builder(Case("merge-column"));
            col.Run();
            Assert.InRange(col.WorkPrefilterSteps, 1L, 5L * 304);
            var off = Builder(Case("merge-none"));
            off.NoMergePrefilter = true;
            off.Run();
            Assert.True(off.WorkMergeInserts >= 200, "master inserted every point into the hash: " + off.WorkMergeInserts);
        }

        [Fact]
        public void CoverGrid_IsADenseArray_AndTheHashIsTheFallback()
        {
            var b = Builder(Case("parcels12"));
            b.NoCoverCertificate = true;   // (the scans run on every call)
            b.Run();
            Assert.Equal(1L, b.WorkGridBuilds);
            Assert.Equal(0L, b.WorkGridHashes);
            Assert.True(b.WorkCoverCalls > 100 && b.WorkCoverCandidates > 0);
            var h = Builder(Case("parcels12"));
            h.NoCoverCertificate = true;
            h.ForceSparseGrid = true;
            h.Run();
            Assert.Equal(1L, h.WorkGridHashes);
            Assert.Equal(b.WorkCoverCalls, h.WorkCoverCalls);
            Assert.Equal(b.WorkCoverCandidates, h.WorkCoverCandidates);   // the same cells hold the same sources
        }

        [Theory]
        [InlineData("cover", false)]
        [InlineData("cover", true)]
        [InlineData("cover-filler", false)]
        [InlineData("parcels12", false)]
        [InlineData("parcels12", true)]
        [InlineData("merge-all", true)]
        public void CoverGrid_NearOtherSource_AgreesWithAScanOfEverySource(string name, bool hashed)
        {
            // the dense cell array holds the cells and sources of the hash it replaces: every query answers as the scan does
            var b = Builder(Case(name));
            b.ForceSparseGrid = hashed;
            Assert.Equal(Triangulation2Status.Success, b.Run().Status);
            double tol = b.tolerance;
            Assert.True(tol > 0);
            var own = default(DelaunayKernel2.ConstraintSourceSlice);
            int yes = 0, no = 0, queries = 0;
            for (int s = 0; s < b.sources.Count; ++s) {
                var q = b.sources[s];
                if (q.Hull) continue;
                double dx = q.BX - q.AX, dy = q.BY - q.AY, len = Math.Sqrt(dx * dx + dy * dy);
                if (!(len > 0)) continue;
                double nx = -dy / len, ny = dx / len;
                // beyond the ends too (and beyond the box of all sources: the query range is clamped to the cells)
                foreach (double k in new[] { 0.5, 1.5, 3.0, 40.0 })
                    foreach (double side in new[] { -1.0, 1.0 }) {
                        double ex = (side > 0 ? q.BX : q.AX) + side * k * tol * dx / len, ey = (side > 0 ? q.BY : q.AY) + side * k * tol * dy / len;
                        Assert.True(b.NearOtherSource(ex, ey, own) == b.NearOtherSourceLinear(ex, ey, own), $"{name} hashed={hashed} source {s} end {side} {k}");
                        ex += 0.5 * tol * nx; ey += 0.5 * tol * ny;
                        Assert.True(b.NearOtherSource(ex, ey, own) == b.NearOtherSourceLinear(ex, ey, own), $"{name} hashed={hashed} source {s} end {side} {k} off");
                    }
                foreach (double along in new[] { 0.0, 0.25, 0.5, 1.0, 1.0001, -0.0001 })
                    foreach (double off in new[] { 0.0, 0.5, 0.99, 1.0, 1.01, 1.9, 2.5, 4.0, -0.5, -1.5, 100.0 }) {
                        double px = q.AX + along * dx + off * tol * nx, py = q.AY + along * dy + off * tol * ny;
                        bool fast = b.NearOtherSource(px, py, own), scan = b.NearOtherSourceLinear(px, py, own);
                        Assert.True(fast == scan, $"{name} hashed={hashed} source {s} along {along} off {off}: grid {fast}, scan {scan}");
                        if (scan) ++yes; else ++no;
                        ++queries;
                    }
            }
            // far outside the box of the sources, on every side: no cell, no source
            double lox = double.MaxValue, loy = double.MaxValue, hix = double.MinValue, hiy = double.MinValue;
            foreach (var q in b.sources) {
                if (q.Hull) continue;
                lox = Math.Min(lox, Math.Min(q.AX, q.BX)); hix = Math.Max(hix, Math.Max(q.AX, q.BX));
                loy = Math.Min(loy, Math.Min(q.AY, q.BY)); hiy = Math.Max(hiy, Math.Max(q.AY, q.BY));
            }
            foreach (double d in new[] { 1e-6, 1e-3, 1.0, 1e3 })
                foreach (var (px, py) in new[] { (hix + d, hiy), (lox - d, loy), (hix, hiy + d), (lox, loy - d), (hix + d, loy - d), (lox - d, hiy + d) }) {
                    Assert.True(b.NearOtherSource(px, py, own) == b.NearOtherSourceLinear(px, py, own), $"{name} hashed={hashed} outside {d}");
                    ++queries; ++no;
                }
            Assert.True(queries > 50 && yes > 10 && no > 10, $"{queries} queries, {yes} near, {no} far");
        }

        [Fact]
        public void Prefilter_NarrowJitteredColumn_IsBoundedByTheStepBudget_AndGivesTheHashPathsResult()
        {
            // x within the tolerance of each other (not equal), y 0.9 apart: the x window is the whole input and the box never holds two
            // points, so an unbounded sweep takes n^2 / 2 steps (2 s at 20k points, 32 s at 80k). The budget is 16 n + 4096 steps, then the merge runs as before.
            const int n = 20000;
            var input = FilterCases.JitterColumn(n);
            var b = Builder(input);
            var res = b.Run();
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.InRange(b.WorkPrefilterSteps, 1L, 16L * (n + 4) + 4096 + 1);
            Assert.True(b.WorkMergeInserts >= n, "gave up: the hash path ran");
            var off = Builder(input);
            off.NoMergePrefilter = true;
            Assert.Equal(FilterCases.Hash(off.Run()), FilterCases.Hash(res));
        }

        [Fact]
        public void Prefilter_TwoNearEqualColumns_FindsThePairAtTheStartOfTheNextRun()
        {
            var b = Builder(Case("merge-twoColumns"));
            b.Run();
            Assert.True(b.WorkMergeInserts > 0);   // (the pair is found, the merge runs)
        }

        [Fact]
        public void Reuse_OneInstance_LargeThenSmallInput_DoesNotCarryTheRanksOver()
        {
            var mesher = new ConstrainedDelaunayMesh2();
            var small = new ConstrainedMesh2Input();
            foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4), new Vector2d(2, 1) }) small.Points.Add(p);
            small.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            ulong fresh = FilterCases.Hash(new ConstrainedDelaunayMesh2().Compute(small));
            mesher.Compute(Case("merge-none"));   // n >= 128: the prefilter keeps its ranks
            Assert.Equal(fresh, FilterCases.Hash(mesher.Compute(small)));
            Assert.Equal(Pins["merge-none"], FilterCases.Hash(mesher.Compute(Case("merge-none"))));
        }

        [Fact]
        public void CoverGrid_FarApartClusters_StayDense()
        {
            // the cells are the (sqrt(m) + 1)^2 of the box, never more than 4 per entry + 1024: a dense array whatever the clustering
            // (the hash is reached only by saturated cell keys)
            var input = FilterCases.Parcels(6);
            var far = FilterCases.Parcels(6);
            int shift = input.Points.Count;
            foreach (var p in far.Points) input.Points.Add(new Vector2d(p.x + 1e6, p.y + 1e6));
            foreach (var r in far.Rings) input.Rings.Add(new Mesh2Ring(r.Vertices.Select(v => v + shift).ToArray(), r.Hole, r.Marker));
            var b = Builder(input);
            Assert.Equal(Triangulation2Status.Success, b.Run().Status);
            Assert.Equal(1L, b.WorkGridBuilds);
            Assert.Equal(0L, b.WorkGridHashes);
        }

        [Theory]
        [InlineData("crossings300")]
        [InlineData("crossings600lock")]
        [InlineData("parcels30")]
        public void CoverCertificate_SkipsTheScansOfMostSubsegments_WhereNothingIsNear(string name)
        {
            var b = Builder(Case(name));
            Assert.Equal(Pins[name], FilterCases.Hash(b.Run()));
            Assert.True(b.WorkCoverCalls > 100, "calls " + b.WorkCoverCalls);
            Assert.Equal(b.WorkCoverCalls, b.WorkCoverSkipped + b.WorkCoverFallbacks);
            Assert.True(b.WorkCoverSkipped * 10 >= b.WorkCoverCalls * 9, $"skipped {b.WorkCoverSkipped} of {b.WorkCoverCalls}");
            Assert.True(b.WorkCoverCandidates * 10 <= b.WorkCoverCalls, "the scans ran only for the fallbacks: " + b.WorkCoverCandidates);
            Assert.True(b.WorkNearBuilt <= b.WorkCoverCalls * 2);   // (a list per vertex, not per call and end)
        }

        [Theory]
        [InlineData("cover")]
        [InlineData("cover-lockOnly")]
        [InlineData("crossings600lock")]
        [InlineData("parcels30")]
        public void CoverCertificate_Failing_RunsTheScansAndGivesTheSameResult(string name)
        {
            var forced = Builder(Case(name));
            forced.ForceCoverFallback = true;
            Assert.Equal(Pins[name], FilterCases.Hash(forced.Run()));
            Assert.Equal(0L, forced.WorkCoverSkipped);
            Assert.Equal(forced.WorkCoverCalls, forced.WorkCoverFallbacks);
            Assert.True(forced.WorkCoverCandidates > 0, "the old scans ran");
        }

        [Theory]
        [InlineData("cover")]
        [InlineData("cover-filler")]
        [InlineData("cover-lockOnly")]
        public void CoverCertificate_WhereASourceIsNearBothEnds_TheScansRun(string name)
        {
            var b = Builder(Case(name));
            Assert.Equal(Pins[name], FilterCases.Hash(b.Run()));
            Assert.True(b.WorkCoverFallbacks > 0, "a source near both ends of a subsegment: the certificate does not hold there");
        }

        [Theory]
        [InlineData("crossings", 1000, 0x1E84F6C900AF0EF9UL)]
        [InlineData("parcels", 10000, 0x8EB3C420F7D6A2FEUL)]
        public void BenchmarkInputs_OutputIsBitIdenticalToMaster(string kind, int n, ulong pin)
        {
            // (parcels 400,513 and crossings 2,000 were compared with master by hand: 0x2D6B834100D007E1, 0x327EDD5E33D8891A)
            var b = Builder(FilterCases.Perf(kind, n));
            var res = b.Run();
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(pin, FilterCases.Hash(res));
            Assert.True(b.WorkCoverSkipped > 0);
        }

        static void AssertNearListsEqualAScan(ConstrainedDelaunayMesh2.Builder b, string what)
        {
            int checkedVertices = 0, nonEmpty = 0;
            for (int v = 0; v < b.KernelVertexCountForTests; ++v) {
                if (v == b.KernelInfiniteForTests) continue;
                var list = b.NearListForTests(v).OrderBy(x => x).ToArray();
                var scan = b.NearListByScanForTests(v);
                Assert.True(list.SequenceEqual(scan), $"{what}: vertex {v}: list [{string.Join(",", list)}], scan [{string.Join(",", scan)}]");
                ++checkedVertices; if (list.Length > 0) ++nonEmpty;
            }
            Assert.True(checkedVertices > 4 && nonEmpty > 0, what);
        }

        [Theory]
        [InlineData("cover")]
        [InlineData("cover-filler")]
        [InlineData("cover-lockOnly")]
        [InlineData("cover-pow2-0")]
        [InlineData("cover-nested40")]
        [InlineData("crossings300")]
        [InlineData("parcels12")]
        public void NearLists_AreEveryVertexsSourcesWithinTheTube_AsAScanOfAllSourcesFinds(string name)
        {
            // the grid reaches every source within the tube of a vertex (so the star walk of the lists is a second chance only)
            var b = Builder(Case(name));
            Assert.Equal(Triangulation2Status.Success, b.Run().Status);
            AssertNearListsEqualAScan(b, name);
        }

        [Fact]
        public void NearLists_AVertexAcrossARowBorderFromASource_ReachesItThroughTheNeighbourRow()
        {
            // first run: where the border of the grid rows lies; second: B just below it, the ends of C just above (1.4 tolerances from B)
            var probe = Builder(FilterCases.CoverStraddle(double.NaN));
            probe.Run();
            long row = probe.GridRowOfForTests(1.0) + 1;   // (the row above the one of y = 1, whose border is just above y = 1)
            double border = probe.GridBorderYForTests(row);
            Assert.InRange(border, 0.2, 1.65);
            var input = FilterCases.CoverStraddle(border);
            var b = Builder(input);
            Assert.Equal(Triangulation2Status.Success, b.Run().Status);
            Assert.Equal(border, b.GridBorderYForTests(row));   // (the grid did not move with the sources)
            Assert.NotEqual(b.GridRowOfForTests(border - 0.4 * FilterCases.Tol), b.GridRowOfForTests(border + 1.0 * FilterCases.Tol));
            AssertNearListsEqualAScan(b, "straddle");
            // output with canonical cocircular tie diagonals (#2557; previously 0x3C643E63C5FF1B27UL on master c6abb1b4 + #2280, border 1.3880441875771343) and as the scans'
            var res = Builder(input).Run();
            if (border == 1.3880441875771343) Assert.Equal(0xD5420EF13BEFD06BUL, FilterCases.Hash(res));
            var off = Builder(input);
            off.NoCoverCertificate = true;
            Assert.Equal(FilterCases.Hash(res), FilterCases.Hash(off.Run()));
            // C takes the marker of B (a cover hit through the neighbour row)
            Assert.Contains(res.Mesh.Subsegments, s => s.Markers.Contains(1) && s.Markers.Contains(2));
        }

        [Fact]
        public void NearLists_DuplicateChecksAreConstantPerCandidate_ManySourcesThroughOneVertex()
        {
            // n nested collinear sources through vertex 0: its list is n long. A scan of the list built so far for every candidate made the
            // build quadratic (n^2 / 2 steps, 360 ms against 110 ms at n = 1,000); a work counter, not a time (no wall-time budget in a test).
            const int n = 1000;
            var b = Builder(FilterCases.NestedCollinear(n));
            Assert.Equal(Triangulation2Status.Success, b.Run().Status);
            Assert.True(b.WorkNearEntries >= n, "the list of the vertex 0 holds the nested sources: " + b.WorkNearEntries);
            Assert.True(b.WorkNearDedupChecks > 0);
            Assert.True(b.WorkNearDedupChecks <= 8 * b.WorkNearEntries, $"{b.WorkNearDedupChecks} duplicate checks for {b.WorkNearEntries} list entries");
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Cases_SimilarityAll2D_ExactScalesGiveTheSameResultBitForBit(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var e = s.Rotation * Vector3d.AxisX;
            double norm = Math.Sqrt(e.x * e.x + e.y * e.y), cos = e.x / norm, sin = e.y / norm;
            foreach (var key in new[] { "merge-x", "merge-all", "merge-dups", "merge-columnPair", "cover-filler", "cover-lockOnly", "crossings300" }) {
                var input = Case(key);
                var moved = Case(key);
                for (int i = 0; i < input.Points.Count; ++i) {
                    var p = input.Points[i];
                    moved.Points[i] = new Vector2d(s.Scale * (cos * p.x - sin * p.y) + s.Translation.x, s.Scale * (sin * p.x + cos * p.y) + s.Translation.y);
                }
                var a = new ConstrainedDelaunayMesh2().Compute(input);
                var b = new ConstrainedDelaunayMesh2().Compute(moved);
                Assert.Equal(Triangulation2Status.Success, a.Status);
                Assert.True(b.Status == Triangulation2Status.Success, key + " " + name + ": " + b.FailureDetail);
                if (!s.IsExact) continue;
                Assert.Equal(a.Mesh.Triangles.Count, b.Mesh.Triangles.Count);
                Assert.Equal(a.Diagnostics?.Count ?? 0, b.Diagnostics?.Count ?? 0);
                Assert.Equal(a.Mesh.InputToVertex, b.Mesh.InputToVertex);
                Assert.Equal(a.Mesh.TriangleLabels, b.Mesh.TriangleLabels);
                for (int i = 0; i < a.Mesh.Triangles.Count; ++i) Assert.Equal(a.Mesh.Triangles[i], b.Mesh.Triangles[i]);
                for (int i = 0; i < a.Mesh.Vertices.Count; ++i) {
                    Assert.Equal(a.Mesh.Vertices[i].x * s.Scale, b.Mesh.Vertices[i].x);
                    Assert.Equal(a.Mesh.Vertices[i].y * s.Scale, b.Mesh.Vertices[i].y);
                }
                Assert.Equal(a.Mesh.Subsegments.Select(q => (q.A, q.B, q.Locked, string.Join(",", q.Markers))), b.Mesh.Subsegments.Select(q => (q.A, q.B, q.Locked, string.Join(",", q.Markers))));
            }
        }

        [Fact]
        public void Reuse_AndParallelRuns_GiveTheSameResult()
        {
            var mesher = new ConstrainedDelaunayMesh2();
            foreach (var key in new[] { "merge-none", "merge-all", "cover-filler" }) {
                ulong first = FilterCases.Hash(mesher.Compute(Case(key)));
                // another input in between, then the same again on one instance
                mesher.Compute(Case("merge-column"));
                Assert.Equal(first, FilterCases.Hash(mesher.Compute(Case(key))));
                var hashes = new ulong[8];
                Parallel.For(0, 8, i => hashes[i] = FilterCases.Hash(new ConstrainedDelaunayMesh2().Compute(Case(key))));
                Assert.All(hashes, h => Assert.Equal(first, h));
            }
        }

        [Fact]
        public void RankedPoints_LexicographicOrder_AndTheInsertionOrderOfTheSortedInput()
        {
            ulong s = 12345;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            foreach (int n in new[] { 128, 129, 1000, 5000 }) {
                var x = new double[n]; var y = new double[n];
                for (int i = 0; i < n; ++i) {
                    // columns of equal x, duplicates, both zeros, ties in y
                    x[i] = (i % 5 == 0) ? 0.0 : Math.Floor(Next() * 20) / 8;
                    y[i] = (i % 7 == 0) ? -0.0 : Math.Floor(Next() * 1000) / 64;
                    if (i % 11 == 0 && i > 0) { x[i] = x[i - 1]; y[i] = y[i - 1]; }
                }
                var r = new DelaunayKernel2.RankedPoints(x, y);
                var lex = r.Lex;
                Assert.Equal(n, lex.Distinct().Count());
                for (int i = 1; i < n; ++i) {
                    int a = lex[i - 1], b = lex[i];
                    Assert.True(x[a] < x[b] || (x[a] == x[b] && y[a] <= y[b]), "lexicographic at " + i);
                }
                Assert.Equal(DelaunayKernel2.InsertionOrder(x, y), r.InsertionOrder());
            }
        }

        [Fact]
        public void Builder_RunTwice_MatchesFreshInstanceAndPreservesFirstResult()
        {
            // Regression for #2308: a second Builder.Run() on one instance previously threw IndexOutOfRangeException
            // because sources, cover grid, cover certificate, ring counters, diagnostics, and work counters survived.
            var ringsAndRegion = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                    new Vector2d(2, 2), new Vector2d(4, 2), new Vector2d(4, 4), new Vector2d(2, 4),
                    new Vector2d(6, 2), new Vector2d(8, 2), new Vector2d(8, 4), new Vector2d(6, 4)
                }
            };
            ringsAndRegion.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            ringsAndRegion.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, true, 2));
            ringsAndRegion.Regions.Add(Mesh2Region.ByRing(new[] { 8, 9, 10, 11 }, 7));

            var inputs = new (string name, ConstrainedMesh2Input input, bool forceSparse, bool noCert, bool expectDiag)[] {
                ("parcels3", FilterCases.Parcels(3), false, false, false),
                ("parcels3-sparse-nocert", FilterCases.Parcels(3), true, true, false),
                ("rings-hole-region", ringsAndRegion, false, false, false),
                ("merge-all", Case("merge-all"), false, false, true),
                ("cover-filler", Case("cover-filler"), false, false, false),
                ("crossings300", Case("crossings300"), false, false, false),
            };
            foreach (var (name, input, forceSparse, noCert, expectDiag) in inputs) {
                var b = new ConstrainedDelaunayMesh2.Builder(input, true, default) {
                    ForceSparseGrid = forceSparse,
                    NoCoverCertificate = noCert
                };
                var r1 = b.Run();
                Assert.Equal(Triangulation2Status.Success, r1.Status);
                Assert.True(r1.Mesh.TriangleCount > 0, name);
                ulong h1Before = FilterCases.Hash(r1);
                var diag1Before = r1.Diagnostics.ToArray();
                if (expectDiag) Assert.NotEmpty(diag1Before);

                var r2 = b.Run();
                Assert.Equal(Triangulation2Status.Success, r2.Status);
                Assert.True(r2.Mesh.TriangleCount > 0, name);

                var freshBuilder = new ConstrainedDelaunayMesh2.Builder(input, true, default) {
                    ForceSparseGrid = forceSparse,
                    NoCoverCertificate = noCert
                };
                var fresh = freshBuilder.Run();
                Assert.Equal(Triangulation2Status.Success, fresh.Status);
                ulong hFresh = FilterCases.Hash(fresh);

                Assert.Equal(hFresh, FilterCases.Hash(r2));
                Assert.Equal(h1Before, FilterCases.Hash(r1));
                Assert.Equal(diag1Before, r1.Diagnostics.ToArray());
                Assert.Equal(diag1Before, r2.Diagnostics.ToArray());
                Assert.False(ReferenceEquals(r1.Diagnostics, r2.Diagnostics), name + ": diagnostics list aliased across runs");
                Assert.Equal(freshBuilder.sources.Count, b.sources.Count);
                Assert.Equal(freshBuilder.outerRings, b.outerRings);
                Assert.Equal(freshBuilder.holeRings, b.holeRings);
                Assert.Equal(freshBuilder.regionRings, b.regionRings);
                if (name == "rings-hole-region") {
                    Assert.True(b.outerRings > 0 && b.holeRings > 0 && b.regionRings > 0);
                }
                Assert.Equal(freshBuilder.WorkMergeInserts, b.WorkMergeInserts);
                Assert.Equal(freshBuilder.WorkPrefilterSteps, b.WorkPrefilterSteps);
                Assert.Equal(freshBuilder.WorkGridBuilds, b.WorkGridBuilds);
                Assert.Equal(freshBuilder.WorkCoverCalls, b.WorkCoverCalls);
                Assert.Equal(freshBuilder.WorkCoverCandidates, b.WorkCoverCandidates);
                Assert.Equal(freshBuilder.WorkGridHashes, b.WorkGridHashes);
                Assert.Equal(freshBuilder.WorkCoverSkipped, b.WorkCoverSkipped);
                Assert.Equal(freshBuilder.WorkCoverFallbacks, b.WorkCoverFallbacks);
                Assert.Equal(freshBuilder.WorkNearBuilt, b.WorkNearBuilt);
                Assert.Equal(freshBuilder.WorkNearEntries, b.WorkNearEntries);
                Assert.Equal(freshBuilder.WorkNearDedupChecks, b.WorkNearDedupChecks);
            }

            // Exercise Heights (crossing height + refV/refH/refHint via SetHeightOnReference) and refine-populated fields:
            // Run 1 mutates refinement state and adds a diagnostic; Run 2 is a no-op refine and must match a fresh no-refine Builder.
            var crossHeights = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(0, 8),
                    new Vector2d(1, 4), new Vector2d(7, 4), new Vector2d(4, 1), new Vector2d(4, 7)
                },
                Heights = new List<double> { 0, 8, 16, 8, 5, 11, 5, 11 }
            };
            crossHeights.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            crossHeights.Segments.Add(new Mesh2Segment(4, 5, 10));
            crossHeights.Segments.Add(new Mesh2Segment(6, 7, 11));
            int refineCall = 0;
            var rb = new ConstrainedDelaunayMesh2.Builder(crossHeights, true, default);
            rb.refine = self => {
                ++refineCall;
                if (refineCall == 1) {
                    int v = self.k.VertexCount;
                    self.k.InsertPoint(2.0, 2.0);
                    Assert.True(self.k.VertexCount > v);
                    self.SetHeightOnReference(v);
                    self.RefinementStart = v;
                    self.SteinerLimitReached = true;
                    self.DroppedInputPoints = new[] { 0 };
                    self.DroppedInputSegments = new[] { 0 };
                    self.diagnostics.Add("synthetic refine diagnostic");
                }
                return null;
            };
            var rr1 = rb.Run();
            Assert.Equal(Triangulation2Status.PointLimit, rr1.Status);
            Assert.True(rr1.Mesh.TriangleCount > 0);
            Assert.True(rr1.Mesh.SteinerLimitReached);
            Assert.Equal(new[] { 0 }, rr1.Mesh.DroppedInputPoints);
            Assert.Equal(new[] { 0 }, rr1.Mesh.DroppedInputSegments);
            Assert.Contains("synthetic refine diagnostic", rr1.Diagnostics);
            Assert.Contains(false, rr1.Mesh.ExistedBeforeRefinement);
            var rr1HeightsBefore = rr1.Mesh.Heights.ToArray();
            Assert.All(rr1HeightsBefore, h => Assert.False(double.IsNaN(h) || double.IsInfinity(h)));

            var rr2 = rb.Run();
            var freshH = Builder(crossHeights).Run();
            Assert.Equal(Triangulation2Status.Success, rr2.Status);
            Assert.Equal(Triangulation2Status.Success, freshH.Status);
            Assert.True(rr2.Mesh.TriangleCount > 0);
            Assert.Equal(FilterCases.Hash(freshH), FilterCases.Hash(rr2));
            Assert.Equal(freshH.Mesh.Heights, rr2.Mesh.Heights);
            Assert.All(rr2.Mesh.Heights, h => Assert.False(double.IsNaN(h) || double.IsInfinity(h)));
            Assert.False(ReferenceEquals(rr1.Mesh.Heights, rr2.Mesh.Heights));
            Assert.False(rr2.Mesh.SteinerLimitReached);
            Assert.Empty(rr2.Mesh.DroppedInputPoints);
            Assert.Empty(rr2.Mesh.DroppedInputSegments);
            Assert.All(rr2.Mesh.ExistedBeforeRefinement, bFlag => Assert.True(bFlag));
            Assert.Empty(rr2.Diagnostics);
            // Run 1's returned mesh and diagnostics remain intact after Run 2.
            Assert.Equal(rr1HeightsBefore, rr1.Mesh.Heights.ToArray());
            Assert.True(rr1.Mesh.SteinerLimitReached);
            Assert.Equal(new[] { 0 }, rr1.Mesh.DroppedInputPoints);
            Assert.Contains("synthetic refine diagnostic", rr1.Diagnostics);

            // Second Run() after Empty (collinear points), Failed (unresolved crossing), and mid-run exception.
            var collinear = new ConstrainedMesh2Input {
                Points = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) }
            };
            var eb = Builder(collinear);
            var e1 = eb.Run();
            var e2 = eb.Run();
            var eFresh = Builder(collinear).Run();
            Assert.Equal(Triangulation2Status.Empty, e1.Status);
            Assert.Equal(Triangulation2Status.Empty, e2.Status);
            Assert.Equal(eFresh.Mesh.Vertices, e2.Mesh.Vertices);
            Assert.Equal(eFresh.Mesh.InputToVertex, e2.Mesh.InputToVertex);
            Assert.Empty(e2.Mesh.Triangles);
            Assert.Empty(e2.Mesh.Subsegments);
            Assert.Equal(eFresh.Diagnostics.ToArray(), e2.Diagnostics.ToArray());
            Assert.False(ReferenceEquals(e1.Diagnostics, e2.Diagnostics));

            var fb = new ConstrainedDelaunayMesh2.Builder(crossHeights, false, default);
            var f1 = fb.Run();
            var f2 = fb.Run();
            var fFreshBuilder = new ConstrainedDelaunayMesh2.Builder(crossHeights, false, default);
            var fFresh = fFreshBuilder.Run();
            Assert.Equal(Triangulation2Status.Failed, f1.Status);
            Assert.Equal(Triangulation2FailureKind.CrossingConstraints, f1.FailureKind);
            Assert.Equal(Triangulation2Status.Failed, f2.Status);
            Assert.Equal(fFresh.FailureKind, f2.FailureKind);
            Assert.Equal(fFresh.FailureDetail, f2.FailureDetail);
            Assert.Equal(fFresh.ProblemCoordinate, f2.ProblemCoordinate);
            Assert.Null(f2.Mesh);
            Assert.Equal(fFresh.Diagnostics.ToArray(), f2.Diagnostics.ToArray());
            Assert.False(ReferenceEquals(f1.Diagnostics, f2.Diagnostics));
            Assert.Equal(fFreshBuilder.sources.Count, fb.sources.Count);

            // Mid-run exception in refine followed by a clean second Run() that preserves caller options.
            bool throwOnce = true;
            var exb = new ConstrainedDelaunayMesh2.Builder(crossHeights, true, default) {
                NoMergePrefilter = true,
                ForceCoverFallback = true
            };
            exb.refine = self => {
                if (throwOnce) {
                    throwOnce = false;
                    self.SteinerLimitReached = true;
                    self.diagnostics.Add("before throw");
                    throw new InvalidOperationException("synthetic abort");
                }
                return null;
            };
            Assert.Throws<InvalidOperationException>(() => exb.Run());
            var recovered = exb.Run();
            Assert.Equal(Triangulation2Status.Success, recovered.Status);
            Assert.Equal(FilterCases.Hash(freshH), FilterCases.Hash(recovered));
            Assert.False(recovered.Mesh.SteinerLimitReached);
            Assert.Empty(recovered.Diagnostics);
            Assert.True(exb.NoMergePrefilter && exb.ForceCoverFallback);

            // Validate() throwing ArgumentException on Run 1, then succeeding after fixing the input.
            var fixable = new ConstrainedMesh2Input {
                Points = { new Vector2d(double.NaN, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4) }
            };
            var vb = Builder(fixable);
            Assert.Throws<ArgumentException>(() => vb.Run());
            fixable.Points[0] = new Vector2d(0, 0);
            var fixedRun = vb.Run();
            Assert.Equal(Triangulation2Status.Success, fixedRun.Status);
            Assert.Equal(FilterCases.Hash(Builder(fixable).Run()), FilterCases.Hash(fixedRun));
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The round-based carving of MeshAlphaWrap (Alpha Wrap 3.0 lever (B), docs/internal/design/ALPHA_WRAP_ROUNDS.md): the result
    /// does not depend on MaxThreads (1 is the serial reference of the round schedule) or on the run, keeps the wrap's
    /// guarantees, and RoundWindow = 0 is the serial loop before the rounds, bit for bit.
    /// </summary>
    public class AlphaWrapRoundsTests
    {
        // an input whose carving has rounds of many gates (queue / RoundQueueDivisor above the parallel threshold)
        internal static DMesh3 Input() { return AlphaWrapTests.Ellipsoid(5, 0.3, 0.45); }
        const double RelAlpha = 100, RelOffset = 1000;

        internal static string Fingerprint(MeshAlphaWrap w)
        {
            // the result bit for bit and the counts that are not timings
            var counts = w.Counts.Where(kv => !kv.Key.EndsWith("_ms")).OrderBy(kv => kv.Key, StringComparer.Ordinal)
                .Select(kv => kv.Key + "=" + kv.Value);
            return AlphaWrapManifoldStepTests.Hash(w.Result) + " " + string.Join(",", counts);
        }

        [Fact]
        public void Rounds_SameResultForEveryThreadCount_AndRun()
        {
            DMesh3 input = Input();
            var w1 = new MeshAlphaWrap(input) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 1 };
            Assert.True(w1.Compute(), w1.Error);
            AlphaWrapTests.CheckWrap(w1, AlphaWrapTests.Vertices(input));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w1.Result));
            AlphaWrapTests.AssertSeparationBound(w1, "rounds");
            // the rounds ran, with many gates each, and with the cases the parallel phases must keep apart
            Assert.True(w1.Counts["rounds"] > 0);
            Assert.True(w1.Counts["round_kept"] > 50 * w1.Counts["rounds"] / 10, $"{w1.Counts["round_kept"]} kept in {w1.Counts["rounds"]} rounds");
            Assert.True(w1.Counts["round_deferred"] > 0);
            Assert.True(w1.Counts["round_parallel"] > 100, $"{w1.Counts["round_parallel"]} of {w1.Counts["rounds"]} rounds large enough for the threads");
            Assert.True(w1.Counts["round_shared_outside"] > 0, "no two kept carvings of a round with the same outside cell");
            string reference = Fingerprint(w1);
            foreach (int threads in new[] { 2, 4, 8, 4 }) {
                var w = new MeshAlphaWrap(input) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = threads };
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(reference, Fingerprint(w));
            }
        }

        // the note's lemma, checked in every round (ValidateRounds): each kept gate, evaluated again against the state after the
        // gates kept before it in the round, gives its evaluation against the state at the start of the round; among them
        // carvings that share their outside cell with an earlier kept carving (W = {c} is a subset of R = {c, n}). The result
        // is that of the run without the check
        [Fact]
        public void Rounds_EachKeptGateAsInTheSerialOrder()
        {
            DMesh3 input = Input();
            var check = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4, ValidateRounds = true };
            Assert.True(check.Compute(), check.Error);
            Assert.Equal(0, check.Counts["round_check_mismatches"]);
            Assert.True(check.Counts["round_checked"] > 1000, $"{check.Counts["round_checked"]} gates checked");
            Assert.True(check.Counts["round_checked_shared_outside"] > 0);
            var plain = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4 };
            Assert.True(plain.Compute(), plain.Error);
            foreach (string k in new[] { "round_checked", "round_checked_shared_outside", "round_check_mismatches" })
                check.Counts.Remove(k);
            Assert.Equal(Fingerprint(plain), Fingerprint(check));
        }

        // RoundWindow = 0 is the serial loop: master's result before the rounds, pinned (soup 17 of
        // AlphaWrapManifoldStepTests.ManifoldStep_BitIdenticalToBefore), and the rounds give another wrap of the same size
        [Fact]
        public void RoundWindowZero_IsTheSerialLoop()
        {
            var serial = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(17)) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 200, RoundWindow = 0 };
            Assert.True(serial.Compute(), serial.Error);
            Assert.Equal("614F77D53A96BA60", AlphaWrapManifoldStepTests.Hash(serial.Result));
            Assert.False(serial.Counts.ContainsKey("rounds"));

            var w0 = new MeshAlphaWrap(Input()) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, RoundWindow = 0 };
            var wr = new MeshAlphaWrap(Input()) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset };
            Assert.True(w0.Compute(), w0.Error);
            Assert.True(wr.Compute(), wr.Error);
            Assert.NotEqual(AlphaWrapManifoldStepTests.Hash(w0.Result), AlphaWrapManifoldStepTests.Hash(wr.Result));
            // (the resolution does not change: triangle counts within a few percent)
            Assert.InRange(wr.Result.TriangleCount, 0.95 * w0.Result.TriangleCount, 1.05 * w0.Result.TriangleCount);
        }

        // the round-based carving pinned on the inputs of AlphaWrapManifoldStepTests.Pinned (several pinch rounds): a change of
        // the rounds' result shows here (hashes of this PR's first version; the serial carving keeps its pins there)
        [Theory]
        [InlineData(42, 60.0, 600.0, "FBFBB30F2A5DA1E5")]
        [InlineData(173, 20.0, 200.0, "8BFF8FB98FFFB003")]
        [InlineData(3, 20.0, 200.0, "86AF3AB6DE837E60")]
        [InlineData(17, 20.0, 200.0, "6CCA15C5329C9E76")]
        [InlineData(1, 40.0, 400.0, "7766673AF63F80D2")]
        public void Rounds_Pinned(int seed, double relAlpha, double relOffset, string hash)
        {
            var w = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(seed)) { SkipNearFacets = false, RelativeAlpha = relAlpha, RelativeOffset = relOffset };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            AlphaWrapTests.AssertSeparationBound(w, "soup " + seed);
            Assert.True(w.Counts["rounds"] > 0);
            Assert.Equal(hash, AlphaWrapManifoldStepTests.Hash(w.Result));
        }

        // the round bitsets are cleared by dirty word lists after every round and in the finally block on cancellation or
        // mid-round abort, so reusing an instance afterwards gives the exact result of a fresh wrap
        [Fact]
        public void Rounds_BitsetsClearedBetweenRounds_AndAfterCancel()
        {
            DMesh3 input = Input();
            var fresh = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4 };
            Assert.True(fresh.Compute(), fresh.Error);
            string expected = Fingerprint(fresh);

            int cancelChecks = 0;
            var cancelled = new MeshAlphaWrap(input) {
                RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4,
                CancelF = () => ++cancelChecks > 3
            };
            Assert.False(cancelled.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, cancelled.Status);

            var bf = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            Action<MeshAlphaWrap> assertCleared = w => {
                foreach (string listName in new[] { "dirtyMarkWords", "dirtyOutsideWords", "dirtyInnerWords" }) {
                    var dirty = (List<int>)typeof(MeshAlphaWrap).GetField(listName, bf).GetValue(w);
                    Assert.Empty(dirty);
                }
                foreach (string bitsName in new[] { "roundMarkBits", "roundOutsideBits", "roundInnerBits" }) {
                    var bits = (ulong[])typeof(MeshAlphaWrap).GetField(bitsName, bf).GetValue(w);
                    Assert.All(bits, word => Assert.Equal(0UL, word));
                }
            };
            assertCleared(cancelled);

            // Force a mid-round exception during Phase 3 selection at a point where dirtyMarkWords is non-empty,
            // proving the try/finally bitset cleanup runs before instance reuse.
            var dirtyMarkField = typeof(MeshAlphaWrap).GetField("dirtyMarkWords", bf);
            bool abortedMidRound = false;
            cancelled.CancelF = null;
            cancelled.RejectInsertF = _ => {
                if (((List<int>)dirtyMarkField.GetValue(cancelled)).Count > 0) {
                    abortedMidRound = true;
                    throw new InvalidOperationException("mid-round abort");
                }
                return false;
            };
            Assert.Throws<InvalidOperationException>(() => cancelled.Compute());
            Assert.True(abortedMidRound);
            assertCleared(cancelled);

            cancelled.RejectInsertF = null;
            Assert.True(cancelled.Compute(), cancelled.Error);
            Assert.Equal(expected, Fingerprint(cancelled));
        }

        static void AssertVecBitsEqual(Vector3d expected, Vector3d actual)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(actual.x));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(actual.y));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(actual.z));
        }

        // direct parallel publication of circumcenter / touch caches leaves zero negative (in-progress) stamps,
        // matches the serial reference and recomputed touch state bit for bit across all thread counts,
        // and skips packed touch caching safely once CellStamp exceeds int.MaxValue >> 1
        [Fact]
        public void Rounds_ParallelCachePublication_NoStaleOrNegativeStamps_BitIdentical()
        {
            DMesh3 input = Input();
            var serial = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 1 };
            Assert.True(serial.Compute(), serial.Error);
            string expected = Fingerprint(serial);

            var bf = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            var centerStampField = typeof(MeshAlphaWrap).GetField("centerStamp", bf);
            var centerCacheField = typeof(MeshAlphaWrap).GetField("centerCache", bf);
            var touchStampField = typeof(MeshAlphaWrap).GetField("touchStamp", bf);
            var touchesInputMi = typeof(MeshAlphaWrap).GetMethod("touches_input", bf);
            var cellTouchesMi = typeof(MeshAlphaWrap).GetMethod("cell_touches_input", bf);
            Assert.NotNull(touchesInputMi);
            Assert.NotNull(cellTouchesMi);

            MeshAlphaWrap lastWrap = null;
            foreach (int threads in new[] { 2, 4, 8 }) {
                var w = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = threads };
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(expected, Fingerprint(w));

                int[] cStamp = (int[])centerStampField.GetValue(w);
                Vector3d[] cCache = (Vector3d[])centerCacheField.GetValue(w);
                int[] tStamp = (int[])touchStampField.GetValue(w);
                int checkedTouch = 0;
                for (int c = 0; c < w.Triangulation.MaxCellID; ++c) {
                    Assert.True(cStamp[c] >= 0, $"cell {c} left with negative claim stamp {cStamp[c]}");
                    if (w.Triangulation.IsCell(c) && cStamp[c] == w.Triangulation.CellStamp(c))
                        AssertVecBitsEqual(w.Triangulation.Circumcenter(c), cCache[c]);
                    Assert.True(tStamp[c] >= 0, $"cell {c} left with negative touchStamp {tStamp[c]}");
                    if (w.Triangulation.IsCell(c) && (tStamp[c] >> 1) == w.Triangulation.CellStamp(c) && checkedTouch < 50) {
                        bool expectedTouch = (bool)touchesInputMi.Invoke(w, new object[] { c, null });
                        Assert.Equal(expectedTouch, (tStamp[c] & 1) != 0);
                        checkedTouch++;
                    }
                }
                Assert.True(checkedTouch > 0, "expected cached touchStamp entries to verify");
                lastWrap = w;
            }

            // High-stamp guard: when CellStamp > int.MaxValue >> 1, cell_touches_input must not overflow-pack into touchStamp.
            int sampleCell = lastWrap.Triangulation.CellIndices().First();
            int[] dtStamps = (int[])typeof(Delaunay3).GetField("stamp", bf).GetValue(lastWrap.Triangulation);
            int[] wrapTouchStamp = (int[])touchStampField.GetValue(lastWrap);
            int savedDtStamp = dtStamps[sampleCell];
            try {
                dtStamps[sampleCell] = (int.MaxValue >> 1) + 1;
                wrapTouchStamp[sampleCell] = 0;
                bool expectedTouch = (bool)touchesInputMi.Invoke(lastWrap, new object[] { sampleCell, null });
                bool actualTouch = (bool)cellTouchesMi.Invoke(lastWrap, new object[] { sampleCell, null });
                Assert.Equal(expectedTouch, actualTouch);
                Assert.Equal(0, wrapTouchStamp[sampleCell]);
            } finally {
                dtStamps[sampleCell] = savedDtStamp;
            }
        }

        // single-pass facet_empty_ball(c, i, out from, out to) matches dual_edge + EmptyBallRadius bit for bit
        // across ordinary facets, rescaled extreme-scale facets, and degenerate (NaN) facets
        [Fact]
        public void Rounds_FacetEmptyBall_SinglePassDualEdge_MatchesReference()
        {
            var bf = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            var dualEdgeMi = typeof(MeshAlphaWrap).GetMethod("dual_edge", bf);
            System.Reflection.MethodInfo singlePassMi = null;
            foreach (System.Reflection.MethodInfo m in typeof(MeshAlphaWrap).GetMethods(bf)) {
                if (m.Name == "facet_empty_ball" && m.GetParameters().Length == 4) {
                    singlePassMi = m;
                    break;
                }
            }
            Assert.NotNull(dualEdgeMi);
            Assert.NotNull(singlePassMi);

            Action<DMesh3, double, int> checkMesh = (src, scale, maxFacets) => {
                DMesh3 scaled = new DMesh3(src);
                if (scale != 1.0) {
                    foreach (int vid in scaled.VertexIndices())
                        scaled.SetVertex(vid, scaled.GetVertex(vid) * scale);
                }
                var w = new MeshAlphaWrap(scaled) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 200 };
                Assert.True(w.Compute(), w.Error);
                Delaunay3 dt = w.Triangulation;
                int checkedFacets = 0;
                foreach (int c in dt.CellIndices()) {
                    for (int i = 0; i < 4; ++i) {
                        object[] deArgs = { c, i, Vector3d.Zero, Vector3d.Zero };
                        dualEdgeMi.Invoke(w, deArgs);
                        var refFrom = (Vector3d)deArgs[2];
                        var refTo = (Vector3d)deArgs[3];
                        Index3i f = dt.FacetVertices(c, i);
                        double refR = MeshAlphaWrap.EmptyBallRadius(dt.GetVertex(f.a), dt.GetVertex(f.b), dt.GetVertex(f.c), refFrom, refTo);

                        object[] spArgs = { c, i, Vector3d.Zero, Vector3d.Zero };
                        double gotR = (double)singlePassMi.Invoke(w, spArgs);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(refR), BitConverter.DoubleToInt64Bits(gotR));
                        AssertVecBitsEqual(refFrom, (Vector3d)spArgs[2]);
                        AssertVecBitsEqual(refTo, (Vector3d)spArgs[3]);
                        checkedFacets++;
                        if (checkedFacets >= maxFacets) break;
                    }
                    if (checkedFacets >= maxFacets) break;
                }
                Assert.True(checkedFacets > 0);
            };

            DMesh3 soup = AlphaWrapTests.RandomSoup(17);
            checkMesh(soup, 1.0, 200);
            checkMesh(soup, ExactPoint3.ScaleB(1.0, -120), 60);
            checkMesh(soup, ExactPoint3.ScaleB(1.0, 120), 60);

            // Collinear/degenerate facet (FacetCircumcenter returns false -> NaN) matches dual_edge + EmptyBallRadius bit for bit
            var wDeg = new MeshAlphaWrap(soup) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 200 };
            Assert.True(wDeg.Compute(), wDeg.Error);
            int degCell = wDeg.Triangulation.CellIndices().First();
            Index3i degFacet = wDeg.Triangulation.FacetVertices(degCell, 0);
            var dtVerts = (List<Vector3d>)typeof(Delaunay3).GetField("vertices", bf).GetValue(wDeg.Triangulation);
            dtVerts[degFacet.c] = 0.5 * (dtVerts[degFacet.a] + dtVerts[degFacet.b]);
            object[] degDeArgs = { degCell, 0, Vector3d.Zero, Vector3d.Zero };
            dualEdgeMi.Invoke(wDeg, degDeArgs);
            double refDegR = MeshAlphaWrap.EmptyBallRadius(dtVerts[degFacet.a], dtVerts[degFacet.b], dtVerts[degFacet.c],
                (Vector3d)degDeArgs[2], (Vector3d)degDeArgs[3]);
            Assert.True(double.IsNaN(refDegR));
            object[] degSpArgs = { degCell, 0, Vector3d.Zero, Vector3d.Zero };
            double gotDegR = (double)singlePassMi.Invoke(wDeg, degSpArgs);
            Assert.True(double.IsNaN(gotDegR));
            Assert.Equal(BitConverter.DoubleToInt64Bits(refDegR), BitConverter.DoubleToInt64Bits(gotDegR));
            AssertVecBitsEqual((Vector3d)degDeArgs[2], (Vector3d)degSpArgs[2]);
            AssertVecBitsEqual((Vector3d)degDeArgs[3], (Vector3d)degSpArgs[3]);
        }

        // Compute twice on one instance: the same result
        [Fact]
        public void Rounds_Reuse_SameResult()
        {
            var w = new MeshAlphaWrap(Input()) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4 };
            Assert.True(w.Compute(), w.Error);
            string first = Fingerprint(w);
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(first, Fingerprint(w));
        }

        // invariance over Similarity.All(): the 2^k scales give the same wrap, scaled, bit for bit; every transform a clean
        // wrap with the separation bound
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Rounds_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Input();
            var w0 = new MeshAlphaWrap(input) { RelativeAlpha = 60, RelativeOffset = 600, MaxThreads = 4 };
            Assert.True(w0.Compute(), w0.Error);
            Assert.True(w0.Counts["rounds"] > 0);
            var w = new MeshAlphaWrap(Invariance.Transformed(input, s)) { RelativeAlpha = 60, RelativeOffset = 600, MaxThreads = 4 };
            if (s.IsRotated) {
                w.Alpha = s.ApplyLength(w0.UsedAlpha);
                w.Offset = s.ApplyLength(w0.UsedOffset);
            }
            Assert.True(w.Compute(), w.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            AlphaWrapTests.AssertSeparationBound(w, s.Name);
            if (s.IsExact)
                Assert.Equal("", Invariance.GeometricDifference(w0.Result, Invariance.MappedBack(w.Result, s)));
        }

        // the triangulation after the rounds is a valid Delaunay triangulation (adjacency, orientation, empty spheres)
        [Fact]
        public void Rounds_TriangulationStaysDelaunay()
        {
            var w = new MeshAlphaWrap(AlphaWrapTests.Ellipsoid(2, 0.5, 0.6)) { RelativeAlpha = 30, RelativeOffset = 300, MaxThreads = 4,
                RoundQueueDivisor = 4, MakeManifold = false, RefineNonManifold = false, RefineMinAngleDegrees = 0 };
            w.Compute();
            Assert.True(w.Counts["rounds"] > 0 && w.Counts["round_kept"] > 2 * w.Counts["rounds"]);
            Assert.Null(w.Triangulation.Validate(true));
        }

        // MaxSteinerPoints reached in the middle of a round, after a rejected insertion of that round (which does not count):
        // the gates before it are kept, the limit is exact, the status PointLimitReached, the result a closed wrap around the
        // input, the same for every thread count. (The first limit from 400 on with that case.)
        [Fact]
        public void Rounds_PointLimitMidRound_AfterARejection()
        {
            DMesh3 input = Input();
            Func<int, int, MeshAlphaWrap> wrap = (limit, threads) => {
                int calls = 0;
                var w = new MeshAlphaWrap(input) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = threads, MaxSteinerPoints = limit,
                    RefineNonManifold = false, RefineMinAngleDegrees = 0, RejectInsertF = (rule) => rule == 2 && ++calls % 2 == 0 };
                Assert.False(w.Compute());
                return w;
            };
            int found = -1;
            for (int limit = 400; limit < 500 && found < 0; ++limit)
                if (wrap(limit, 1).Counts.ContainsKey("round_limit_mid_round")) found = limit;
            Assert.True(found > 0, "no limit in the middle of a round after a rejected insertion");
            string reference = null;
            foreach (int threads in new[] { 1, 4 }) {
                MeshAlphaWrap w = wrap(found, threads);
                Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, w.Status);
                Assert.Equal(found, w.Counts["steiner_points"]);
                Assert.True(w.Counts["rejected_points"] > 0);
                Assert.Equal(1, w.Counts["round_limit_mid_round"]);
                Assert.True(w.Result.IsClosed());
                Assert.Empty(MeshIterators.BowtieVertices(w.Result));
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(w.Result));
                var spatial = new DMeshAABBTree3(w.Result, true);
                Assert.True(AlphaWrapTests.Vertices(input).All(p => spatial.WindingNumber(p) > 0.99));
                string f = Fingerprint(w);
                if (reference == null) reference = f;
                else Assert.Equal(reference, f);
            }
        }

        // cancelled between rounds: Cancelled, no result, for every thread count
        [Fact]
        public void Rounds_Cancel()
        {
            int calls = 0;
            var w = new MeshAlphaWrap(Input()) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 4, CancelF = () => ++calls > 20 };
            Assert.False(w.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, w.Status);
            Assert.Null(w.Result);
        }

        // the default path's quality, pinned where the round order moved it (the serial carving's bounds stay pinned with
        // RoundWindow = 0 in AlphaWrapTests): soup 42 at alpha = diagonal / 20 keeps one pinch spot for the manifold step, whose
        // facets have no angle bound (class comment), so a few triangles are below the bound of the carving's triangles (2.87
        // degrees); the separation bound and a clean result hold. Measured with this PR: min angle 2.12 degrees, 4 triangles below
        // the bound (the serial carving: 0)
        [Fact]
        public void Rounds_DefaultPath_Soup42_QualityPinned()
        {
            DMesh3 m = AlphaWrapTests.RandomSoup(42);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 20, RelativeOffset = 200 };
            Assert.True(w.Compute(), w.Error);
            AlphaWrapTests.CheckWrap(w, AlphaWrapTests.Vertices(m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            AlphaWrapTests.AssertSeparationBound(w, "soup 42");
            double alpha = w.UsedAlpha, off = w.UsedOffset;
            double lo = Math.Asin((1 - 1e-5) * Math.Min(off, alpha - off) / (2 * alpha)) * 180 / Math.PI;
            double min = 180; int below = 0;
            foreach (int tid in w.Result.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                w.Result.GetTriVertices(tid, ref a, ref b, ref c);
                Func<Vector3d, Vector3d, double> ang = (u, v) => Math.Atan2(u.Cross(v).Length, u.Dot(v)) * 180 / Math.PI;
                double t = Math.Min(ang(b - a, c - a), Math.Min(ang(a - b, c - b), ang(a - c, b - c)));
                min = Math.Min(min, t);
                if (t < lo) below++;
            }
            Assert.True(min >= 2.0, $"min angle {min}");
            Assert.True(below <= 4, $"{below} triangles below {lo}");
        }

        // MaxThreads = 0: all cores on a thread of its own, one thread on a thread-pool thread (inside a caller that is parallel
        // already); the result is the same either way. The settings of the callers reach the wrap
        [Fact]
        public void MaxThreads_Default_OneThreadInsideParallelCallers_AndForwarded()
        {
            DMesh3 input = Input();
            MeshAlphaWrap own = null, pooled = null;
            var t = new System.Threading.Thread(() => {
                own = new MeshAlphaWrap(input) { RelativeAlpha = 60, RelativeOffset = 600 };
                own.Compute();
            });
            t.Start(); t.Join();
            System.Threading.Tasks.Task.Run(() => {
                pooled = new MeshAlphaWrap(input) { RelativeAlpha = 60, RelativeOffset = 600 };
                pooled.Compute();
            }).GetAwaiter().GetResult();
            Assert.Equal(Environment.ProcessorCount, own.UsedThreads);
            Assert.Equal(1, pooled.UsedThreads);
            Assert.Equal(Fingerprint(own), Fingerprint(pooled));
            var tm = new MeshTetrahedralization(AlphaWrapTests.Ellipsoid(2, 0.5, 0.6)) { MaxVolumeError = 0, RequireSameTopology = false, MaxThreads = 3, RelativeAlpha = 12, RelativeOffset = 200 };
            tm.Compute();
            Assert.Equal(3, tm.Wrap.UsedThreads);
        }

        // Exact copy of the pre-C1 4-array arity-2 max-heap so GateQueue pop-order identity (including ties) stays pinned.
        sealed class Reference4ArrayGateQueue
        {
            double[] key = new double[256];
            int[] cell = new int[256], facet = new int[256], stamp = new int[256];
            int count = 0;
            public int Count { get { return count; } }
            public void Clear() { count = 0; }
            public void Push(double k, int c, int f, int s)
            {
                if (count == key.Length) {
                    int n = 2 * count;
                    Array.Resize(ref key, n); Array.Resize(ref cell, n); Array.Resize(ref facet, n); Array.Resize(ref stamp, n);
                }
                int i = count++;
                while (i > 0) {
                    int p = (i - 1) / 2;
                    if (key[p] >= k) break;
                    move(p, i);
                    i = p;
                }
                key[i] = k; cell[i] = c; facet[i] = f; stamp[i] = s;
            }
            public void Pop(out double k0, out int c, out int f, out int s)
            {
                k0 = key[0]; c = cell[0]; f = facet[0]; s = stamp[0];
                count--;
                if (count == 0) return;
                double k = key[count];
                int lc = cell[count], lf = facet[count], ls = stamp[count];
                int i = 0;
                while (true) {
                    int l = 2 * i + 1;
                    if (l >= count) break;
                    int r = l + 1;
                    int m = (r < count && key[r] > key[l]) ? r : l;
                    if (key[m] <= k) break;
                    move(m, i);
                    i = m;
                }
                key[i] = k; cell[i] = lc; facet[i] = lf; stamp[i] = ls;
            }
            void move(int from, int to)
            {
                key[to] = key[from]; cell[to] = cell[from]; facet[to] = facet[from]; stamp[to] = stamp[from];
            }
        }

        [Fact]
        public void GateQueue_EntryStruct_Is16Bytes()
        {
            Assert.Equal(16, System.Runtime.InteropServices.Marshal.SizeOf(typeof(MeshAlphaWrap.GateQueue.GateEntry)));
        }

        [Fact]
        public void GateQueue_EqualKeys_PopOrderPinned()
        {
            var q = new MeshAlphaWrap.GateQueue();
            var r = new Reference4ArrayGateQueue();
            // Repeated equal keys force multi-level sift-up/sift-down tie-breaking across both children.
            (double k, int c, int f, int s)[] batch1 = {
                (10.0, 1, 0, 1),
                (5.0, 2, 1, 2),
                (5.0, 3, 2, 3),
                (5.0, 4, 3, 4),
                (5.0, 5, 0, 5),
                (8.0, 6, 1, 6),
                (5.0, 7, 2, 7),
                (1.0, 8, 3, 8),
                (5.0, 9, 0, 9),
                (5.0, 10, 1, 10),
            };
            foreach (var e in batch1) { q.Push(e.k, e.c, e.f, e.s); r.Push(e.k, e.c, e.f, e.s); }

            // Explicit pop order pinned from the pre-C1 4-array heap:
            (double k, int c, int f, int s)[] expectedFirst3 = {
                (10.0, 1, 0, 1),
                (8.0, 6, 1, 6),
                (5.0, 9, 0, 9),
            };
            var actual = new List<(double k, int c, int f, int s)>();
            for (int p = 0; p < 3; ++p) {
                q.Pop(out double qk, out int qc, out int qf, out int qs);
                r.Pop(out double rk, out int rc, out int rf, out int rs);
                Assert.Equal((rk, rc, rf, rs), (qk, qc, qf, qs));
                actual.Add((qk, qc, qf, qs));
            }
            Assert.Equal(expectedFirst3, actual.ToArray());

            // Interleave pushes past initial capacity 256 while maintaining ties.
            for (int i = 0; i < 300; ++i) {
                double k = (i % 5 == 0) ? 5.0 : (i % 7);
                int c = 20 + i, f = i & 3, s = 100 + i;
                q.Push(k, c, f, s);
                r.Push(k, c, f, s);
            }
            while (r.Count > 0) {
                q.Pop(out double qk, out int qc, out int qf, out int qs);
                r.Pop(out double rk, out int rc, out int rf, out int rs);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rk), BitConverter.DoubleToInt64Bits(qk));
                Assert.Equal((rc, rf, rs), (qc, qf, qs));
            }
            Assert.Equal(0, q.Count);
        }

        [Fact]
        public void GateQueue_RandomizedWithEqualKeys_BitIdenticalToReference4ArrayHeap()
        {
            var q = new MeshAlphaWrap.GateQueue();
            var r = new Reference4ArrayGateQueue();
            var rng = new Random(20261210);
            double[] palette = { double.NegativeInfinity, -0.0, 0.0, 1.0, 2.0, 2.0, 3.5, 4.0, double.PositiveInfinity, double.NaN };
            q.Push(1.0, 1, 0, 1); q.Push(2.0, 2, 1, 2);
            r.Push(1.0, 1, 0, 1); r.Push(2.0, 2, 1, 2);
            q.Clear(); r.Clear();
            Assert.Equal(0, q.Count);
            for (int phase = 0; phase < 3; ++phase) {
                q.Clear(); r.Clear();
                for (int step = 0; step < 2500; ++step) {
                    if (r.Count == 0 || rng.Next(100) < 62) {
                        double k = rng.Next(100) < 70
                            ? palette[rng.Next(palette.Length)]
                            : rng.NextDouble() * 100.0;
                        int c = rng.Next(0, 1 << 20);
                        int f = rng.Next(0, 4);
                        int s = rng.Next(int.MinValue, int.MaxValue);
                        q.Push(k, c, f, s);
                        r.Push(k, c, f, s);
                    } else {
                        q.Pop(out double qk, out int qc, out int qf, out int qs);
                        r.Pop(out double rk, out int rc, out int rf, out int rs);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(rk), BitConverter.DoubleToInt64Bits(qk));
                        Assert.Equal((rc, rf, rs), (qc, qf, qs));
                    }
                    Assert.Equal(r.Count, q.Count);
                }
                while (r.Count > 0) {
                    q.Pop(out double qk, out int qc, out int qf, out int qs);
                    r.Pop(out double rk, out int rc, out int rf, out int rs);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rk), BitConverter.DoubleToInt64Bits(qk));
                    Assert.Equal((rc, rf, rs), (qc, qf, qs));
                }
            }
        }

        [Fact]
        public void GateQueue_BoundaryPackingAndGuards()
        {
            var q = new MeshAlphaWrap.GateQueue();
            (double k, int c, int f, int s)[] cases = {
                (1.5, 0, 0, 0),
                (2.5, (1 << 30) - 1, 3, int.MinValue),
                (-0.0, 1234567, 2, int.MaxValue),
                (0.5, 42, 1, -1),
            };
            foreach (var e in cases) q.Push(e.k, e.c, e.f, e.s);

            q.Pop(out double k0, out int c0, out int f0, out int s0);
            Assert.Equal((2.5, (1 << 30) - 1, 3, int.MinValue), (k0, c0, f0, s0));
            q.Pop(out double k1, out int c1, out int f1, out int s1);
            Assert.Equal((1.5, 0, 0, 0), (k1, c1, f1, s1));
            q.Pop(out double k2, out int c2, out int f2, out int s2);
            Assert.Equal((0.5, 42, 1, -1), (k2, c2, f2, s2));
            q.Pop(out double k3, out int c3, out int f3, out int s3);
            Assert.Equal(BitConverter.DoubleToInt64Bits(-0.0), BitConverter.DoubleToInt64Bits(k3));
            Assert.Equal((1234567, 2, int.MaxValue), (c3, f3, s3));

            Assert.Throws<ArgumentOutOfRangeException>(() => q.Push(1.0, -1, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => q.Push(1.0, 1 << 30, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => q.Push(1.0, 0, -1, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => q.Push(1.0, 0, 4, 0));
        }
    }
}

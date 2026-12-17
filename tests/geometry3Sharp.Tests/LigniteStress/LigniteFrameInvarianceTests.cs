using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue 3000, part 3, kernel level: the same ground stamped twice into one world (patch A and its image under a grid symmetry, patch B), the same cuts applied to both
    /// by the cut API, then compared. The whole simulation is not a frame-covariant system (see the issue: machine start places are fractions of the canvas, the geology
    /// reference is the canvas centre, edge clamps); this is the part of it that is: terrain, cutter, exact Boolean, seams, repair, booking.
    /// </summary>
    public class LigniteFrameInvarianceTests
    {
        readonly ITestOutputHelper _out;
        public LigniteFrameInvarianceTests(ITestOutputHelper o) { _out = o; }

        static List<LigniteCut> Cuts(LignitePatchWorld w, int n, ulong seed)
        {
            var l = new List<LigniteCut>();
            foreach (var cls in new[] { CutClass.Random, CutClass.Coplanar, CutClass.Grazing })
                l.AddRange(LigniteCutFuzz.Sequence(cls, seed, n, w));
            return l;
        }

        sealed class Pair
        {
            public List<CutVerdict> A = new List<CutVerdict>(), B = new List<CutVerdict>();
        }

        // each cut goes to A and then to B; both must hold every oracle
        static Pair RunPair(LignitePatchWorld w, IReadOnlyList<LigniteCut> cuts, ITestOutputHelper o)
        {
            var p = new Pair();
            foreach (var c in cuts) {
                var va = LigniteCutOracle.Run(w.Store, w.FA.Apply(c));
                var vb = LigniteCutOracle.Run(w.Store, w.FB.Apply(c));
                if (!va.Ok) o.WriteLine("A: " + va);
                if (!vb.Ok) o.WriteLine("B: " + vb);
                p.A.Add(va); p.B.Add(vb);
            }
            return p;
        }

        /// <summary> sum over the cells of a box of |h00 + h11 - h10 - h01| / 6: the volume between the two triangulations of the base data, an upper bound of the change of any removed volume under a diagonal flip </summary>
        static double DiagonalBound(LignitePatchWorld w, LigniteCut c)
        {
            var (ox, oy) = w.FA.Sample(0, 0);
            double R = LigniteCutFuzz.Reach(c.ROut, c.Window, c.TanB) + 2;
            int u0 = Math.Max(0, (int)(c.Px - R)), u1 = Math.Min(w.S - 1, (int)(c.Px + R)), v0 = Math.Max(0, (int)(c.Py - R)), v1 = Math.Min(w.S - 1, (int)(c.Py + R));
            double sum = 0;
            for (int v = v0; v <= v1; ++v)
                for (int u = u0; u <= u1; ++u) {
                    double h00 = w.Store.CellHeight(ox + u, oy + v), h10 = w.Store.CellHeight(ox + u + 1, oy + v), h01 = w.Store.CellHeight(ox + u, oy + v + 1), h11 = w.Store.CellHeight(ox + u + 1, oy + v + 1);
                    sum += Math.Abs(h00 + h11 - h10 - h01) / 6.0;
                }
            return sum;
        }

        void Compare(string name, LignitePatchWorld w, Pair p, IReadOnlyList<LigniteCut> cuts, bool keepsDiagonal, bool seamsMap, double volTol, out int statusDiffs, out int volDiffs, out double maxDiff, out int topoDiffs)
        {
            statusDiffs = 0; volDiffs = 0; topoDiffs = 0; maxDiff = 0;
            for (int i = 0; i < cuts.Count; ++i) {
                var a = p.A[i]; var b = p.B[i];
                Assert.True(a.Ok, $"{name} A cut {i}: {a}");
                Assert.True(b.Ok, $"{name} B cut {i}: {b}");
                bool sa = a.Record.Refused, sb = b.Record.Refused;
                if (sa != sb || a.Record.UsedMode != b.Record.UsedMode) { ++statusDiffs; _out.WriteLine($"{name} cut {i} status differs: A {a.Record.UsedMode}/{a.Record.Refused} B {b.Record.UsedMode}/{b.Record.Refused}: {cuts[i]}"); continue; }
                if (sa) continue;
                double d = Math.Abs(a.RemovedExact - b.RemovedExact);
                double tol = keepsDiagonal ? volTol : volTol + DiagonalBound(w, cuts[i]);
                maxDiff = Math.Max(maxDiff, d);
                if (d > tol) { ++volDiffs; _out.WriteLine($"{name} cut {i} removed volume {a.RemovedExact:R} vs {b.RemovedExact:R} (diff {d:G3}, tolerance {tol:G3}): {cuts[i]}"); }
                if (seamsMap && keepsDiagonal && (a.Record.TrisAfter - a.Record.TrisBefore) != (b.Record.TrisAfter - b.Record.TrisBefore)) { ++topoDiffs; _out.WriteLine($"{name} cut {i} triangle change {a.Record.TrisAfter - a.Record.TrisBefore} vs {b.Record.TrisAfter - b.Record.TrisBefore}"); }
            }
        }

        // T1b: translation by a multiple of 16 m inside one binade of the x coordinate: the exact results are the same points, the nearest doubles are the same doubles
        [Trait("Category", "Slow")]   // two 256 m patches in one world, 9 exact cuts in each, a 5 km canvas; 7 s
        [Fact]
        public void T1b_Translation_SameBinade_IsBitIdentical()
        {
            var fB = WorldFrame.Translate(4400, 96);
            var w = LignitePatchWorld.Build(5, 256, 4112, 96, fB, tilesY: 1);
            var cuts = Cuts(w, 3, 11);
            var p = RunPair(w, cuts, _out);
            Compare("T1b", w, p, cuts, true, true, LigniteCutOracle.VolumeNoiseM3, out int st, out int vd, out double md, out int td);
            var va = LignitePatchWorld.Sorted(w.PatchVertices(w.FA, out int ta, out double volA));
            var vb = LignitePatchWorld.Sorted(w.PatchVertices(w.FB, out int tb, out double volB));
            _out.WriteLine($"T1b: {cuts.Count} cuts, status diffs {st}, volume diffs {vd} (max {md:G3}), triangle-change diffs {td}; patch triangles {ta} vs {tb}, vertices {va.Count} vs {vb.Count}, volume {volA:R} vs {volB:R}");
            Assert.Equal(0, st); Assert.Equal(0, vd);
            Assert.Equal(ta, tb);
            Assert.Equal(va.Count, vb.Count);
            int differ = 0;
            for (int i = 0; i < va.Count; ++i) if (va[i].x != vb[i].x || va[i].y != vb[i].y || va[i].z != vb[i].z) ++differ;
            Assert.Equal(0, differ);
        }

        public static IEnumerable<object[]> Frames()
        {
            yield return new object[] { "translate across a binade", WorldFrame.Translate(560, 96), true };
            yield return new object[] { "transpose", WorldFrame.Transpose(560, 96), true };
            yield return new object[] { "rot180", WorldFrame.Rot180(816, 352), true };
            yield return new object[] { "mirrorX", WorldFrame.MirrorX(816, 96), false };
            yield return new object[] { "rot90", WorldFrame.Rot90(816, 96), false };
        }

        // T1, T2, T3: aggregate equality to rounding (diagonal-keeping frames) or to the diagonal bound (frames that flip the cell split)
        [Trait("Category", "Slow")]   // two 256 m patches, 9 exact cuts in each, per frame; 6-8 s
        [Theory]
        [MemberData(nameof(Frames))]
        public void T123_GridSymmetries_GiveTheSameDig(string name, WorldFrame fB, bool keepsDiagonal)
        {
            Assert.Equal(keepsDiagonal, fB.KeepsCellDiagonal);
            var w = LignitePatchWorld.Build(1, 256, 96, 96, fB);
            var cuts = Cuts(w, 3, 21);
            var p = RunPair(w, cuts, _out);
            Compare(name, w, p, cuts, keepsDiagonal, true, LigniteCutOracle.VolumeNoiseM3, out int st, out int vd, out double md, out int td);
            var va = w.PatchVertices(w.FA, out int ta, out double volA);
            var vb = w.PatchVertices(w.FB, out int tb, out double volB);
            double maxTop = TopSurfaceDeviation(w, 600, out int misses);
            int un9 = keepsDiagonal ? LignitePatchWorld.Unmatched(va, vb, 1e-9, out _) : -1, un6 = keepsDiagonal ? LignitePatchWorld.Unmatched(va, vb, 1e-6, out _) : -1, un3 = keepsDiagonal ? LignitePatchWorld.Unmatched(va, vb, 1e-3, out _) : -1;
            _out.WriteLine($"{name}: {cuts.Count} cuts, status diffs {st}, volume diffs {vd} (max {md:G3}), triangle-change diffs {td}; patch triangles {ta} vs {tb}; unmatched vertices at 1e-9 / 1e-6 / 1e-3: {un9} / {un6} / {un3}; top surface at 600 random points: max deviation {maxTop:G3} m ({misses} misses); patch volume {volA:R} vs {volB:R}");
            Assert.Equal(0, st); Assert.Equal(0, vd);
            if (keepsDiagonal) {
                // observation (issue 3000 part 3): a transposed or rotated copy is the same solid (volume to 1e-8 m3, top surface to 1e-8 m) but not always the same mesh: the tessellation of a coplanar
                // face (vertices along a straight edge) and a few slivers differ (the transposition: 2 triangles in 3 of 12 cuts, 145 vertices of one cut at other places). Bounded here, counted in the output.
                Assert.True(Math.Abs(ta - tb) <= 2 * cuts.Count, $"patch triangles {ta} vs {tb}");
                Assert.Equal(0, misses);
                Assert.True(maxTop <= 1e-8, $"top surface deviates by {maxTop:G3} m");
                Assert.True(Math.Abs(volA - volB) <= LigniteCutOracle.VolumeNoiseM3, $"patch volume {volA:R} vs {volB:R}");
                if (fB.Name.StartsWith("translate", StringComparison.Ordinal)) { Assert.Equal(0, td); Assert.Equal(ta, tb); Assert.Equal(0, un9); }
            } else {
                Assert.Equal(0, misses);
            }
        }

        // the solids compared as functions: the top surface at random patch points in both frames (the tessellation of coplanar faces may differ, the solid may not)
        double TopSurfaceDeviation(LignitePatchWorld w, int n, out int misses)
        {
            var r = new StressRng(99);
            var pts = new List<(double, double)>();
            for (int i = 0; i < n; ++i) pts.Add((r.U(2, w.S - 2), r.U(2, w.S - 2)));
            var a = w.TopHeights(w.FA, pts); var b = w.TopHeights(w.FB, pts);
            double max = 0; misses = 0;
            for (int i = 0; i < n; ++i) { if (double.IsNaN(a[i]) || double.IsNaN(b[i])) { ++misses; continue; } max = Math.Max(max, Math.Abs(a[i] - b[i])); }
            return max;
        }

        // T4: a shift that is no multiple of 16 m moves every seam: the volumes still agree (the exact result does not depend on the chunking), the triangles do not
        [Trait("Category", "Slow")]   // two 256 m patches, 9 exact cuts in each; 7 s
        [Fact]
        public void T4_NonChunkAlignedTranslation_SameRemovedVolumes()
        {
            var fB = WorldFrame.Translate(560 + 5, 96 + 3);
            var w = LignitePatchWorld.Build(1, 256, 96, 96, fB);
            var cuts = Cuts(w, 3, 31);
            var p = RunPair(w, cuts, _out);
            Compare("T4", w, p, cuts, true, false, LigniteCutOracle.VolumeNoiseM3, out int st, out int vd, out double md, out _);
            _out.WriteLine($"T4: {cuts.Count} cuts, status diffs {st}, volume diffs {vd} (max {md:G3})");
            Assert.Equal(0, vd);
            Assert.True(st <= 1, "refusal or fall-back decisions differ in more than one cut: " + st);
        }

        // canary (known gain): a cut list of B that differs from A's by 1 mm in x must be flagged by the comparison, or the harness cannot see a frame dependence
        [Fact]
        public void Canary_FrameDependenceIsVisible()
        {
            var fB = WorldFrame.Translate(560, 96);
            var w = LignitePatchWorld.Build(1, 256, 96, 96, fB);
            var cuts = LigniteCutFuzz.Sequence(CutClass.Random, 41, 4, w).Where(c => true).ToList();
            var a = new List<CutVerdict>(); var b = new List<CutVerdict>();
            foreach (var c in cuts) {
                a.Add(LigniteCutOracle.Run(w.Store, w.FA.Apply(c)));
                b.Add(LigniteCutOracle.Run(w.Store, w.FB.Apply(c.With(px: c.Px + 0.25))));   // a quarter metre of frame-dependent bias in x
            }
            var p = new Pair { A = a, B = b };
            Compare("canary", w, p, cuts, true, true, LigniteCutOracle.VolumeNoiseM3, out int st, out int vd, out _, out int td);
            Assert.True(st + vd + td > 0, "a 0.25 m shift of every cut in one frame was not detected");
            var va = w.PatchVertices(w.FA, out _, out _); var vb = w.PatchVertices(w.FB, out _, out _);
            Assert.True(LignitePatchWorld.Unmatched(va, vb, 1e-9, out _) > 0);
        }

        // the diagonal bound itself: flipping the split of a cell changes its volume by |h00 + h11 - h10 - h01| / 6 (analytic check on one cell)
        [Fact]
        public void DiagonalBound_MatchesTheAnalyticCellVolume()
        {
            double h00 = 1, h10 = 2, h01 = 4, h11 = 8;
            double a = (2 * h00 + h10 + h01 + 2 * h11) / 6.0, b = (h00 + 2 * h10 + 2 * h01 + h11) / 6.0;
            Assert.Equal(Math.Abs(h00 + h11 - h10 - h01) / 6.0, Math.Abs(a - b), 12);
        }

        [Fact]
        public void Frames_MapSamplesPointsAndCutsConsistently()
        {
            foreach (var f in new[] { WorldFrame.Translate(560, 96), WorldFrame.Transpose(560, 96), WorldFrame.Rot180(816, 352), WorldFrame.MirrorX(816, 96), WorldFrame.Rot90(816, 96) }) {
                var (sx, sy) = f.Sample(37, 91);
                var (px, py) = f.Point(37.5, 91.5);
                Assert.Equal(sx + 0.5, px); Assert.Equal(sy + 0.5, py);
                var (qx, qy) = f.InversePoint(px, py);
                Assert.Equal(37.5, qx); Assert.Equal(91.5, qy);
                // a seam column K k maps to a seam column when the patch has K m + 1 samples
                var (s0x, s0y) = f.Sample(16 * 5, 16 * 7);
                Assert.Equal(0, ((s0x % 16) + 16) % 16); Assert.Equal(0, ((s0y % 16) + 16) % 16);
                // the cutter direction: the point at distance 10 along the axis maps to the point along the mapped axis
                var c = new LigniteCut("t", 100.5, 120.5, 0.7, 0.4, 0.9, 1, 10, 0, 1, 1);
                var m = f.Apply(c);
                var (cx, cy) = f.Point(c.Px + 10 * Math.Cos(c.Axis), c.Py + 10 * Math.Sin(c.Axis));
                Assert.Equal(cx, m.Px + 10 * Math.Cos(m.Axis), 9); Assert.Equal(cy, m.Py + 10 * Math.Sin(m.Axis), 9);
                // the sector edge at axis + hi maps to the mapped sector's edge at axis' + hi' or axis' - lo'
                var (ex, ey) = f.Point(c.Px + 10 * Math.Cos(c.Axis + c.Hi), c.Py + 10 * Math.Sin(c.Axis + c.Hi));
                bool fits = Math.Abs(ex - (m.Px + 10 * Math.Cos(m.Axis + m.Hi))) < 1e-9 && Math.Abs(ey - (m.Py + 10 * Math.Sin(m.Axis + m.Hi))) < 1e-9;
                bool fitsMirrored = Math.Abs(ex - (m.Px + 10 * Math.Cos(m.Axis - m.Lo))) < 1e-9 && Math.Abs(ey - (m.Py + 10 * Math.Sin(m.Axis - m.Lo))) < 1e-9;
                Assert.True(f.Det == 1 ? fits : fitsMirrored, f.Name + ": sector edge");
                Assert.Equal(f.Det == 1 ? c.Lo : c.Hi, m.Lo, 12); Assert.Equal(f.Det == 1 ? c.Hi : c.Lo, m.Hi, 12);
            }
        }
    }
}

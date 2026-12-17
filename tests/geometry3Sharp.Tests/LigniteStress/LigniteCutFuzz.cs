using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    public enum CutClass { Random, Coplanar, Grazing, Seam, Degenerate, Huge }

    /// <summary> Cut generator of the stress harness (issue 3000, part 2): random and deliberately nasty cuts in the coordinates of a patch (sample (u, v) at (u + 0.5, v + 0.5)). </summary>
    public static class LigniteCutFuzz
    {
        const double TwoPi = 2 * Math.PI;

        /// <summary> ground height at a patch point (the chunk solids' triangle split: diagonal (i, j)-(i + 1, j + 1)), from the store's quantised samples </summary>
        public static double GroundAt(LignitePatchWorld w, double u, double v)
        {
            var (ox, oy) = w.FA.Sample(0, 0);
            double a = u - 0.5, b = v - 0.5;
            int i = (int)Math.Floor(a), j = (int)Math.Floor(b);
            double fx = a - i, fy = b - j;
            double H(int p, int q) => w.Store.CellHeight(ox + p, oy + q);
            double h00 = H(i, j), h10 = H(i + 1, j), h11 = H(i + 1, j + 1), h01 = H(i, j + 1);
            return fx >= fy ? h00 + fx * (h10 - h00) + fy * (h11 - h10) : h00 + fx * (h11 - h01) + fy * (h01 - h00);
        }

        /// <summary> horizontal reach of the cutter beyond its centre (ring plus the batter wedge) </summary>
        public static double Reach(double rOut, double window, double tanB) => rOut + window / Math.Max(tanB, 0.05);

        public static LigniteCut Make(CutClass cls, StressRng r, LignitePatchWorld w, LigniteCut? previous = null)
        {
            int s = w.S;
            double rOut = r.U(8, 36), rIn = r.Pick(new[] { 0.5, 3.0, 5.0 }), window = r.U(2, 30), tanB = r.Pick(new[] { 0.5, 0.75, 1.0, 1.5 });
            double axis = r.U(0, TwoPi), lo = r.U(0.1, 3.0), hi = r.U(0.1, 3.0), depth = r.U(0.5, 20.0);
            double eps = 0;
            string name = cls.ToString();
            double lowU = 12, highU = s - 12, lowV = 12, highV = s - 12;
            switch (cls) {
                case CutClass.Coplanar:
                    rOut = r.U(6, 14); window = r.Pick(new[] { 1.0, 6.0 }); tanB = 1.0; depth = 0;
                    lowU = 52; highU = s / 3.0 - 8; lowV = 52; highV = s - 52;   // the flat third of the patch
                    break;
                case CutClass.Grazing:
                    rOut = r.U(6, 16); window = r.U(2, 6); depth = 0; eps = r.Pick(new[] { 0.0, 1e-9, -1e-9, 1e-6, -1e-6, 1e-3, -1e-3 });
                    lowU = 52; highU = 2.0 * s / 3.0 - 8; lowV = 52; highV = s - 52;
                    break;
                case CutClass.Degenerate:
                    rOut = r.U(8, 20); window = 6; tanB = 1.0; depth = 1.0;
                    break;
                case CutClass.Huge:
                    rOut = 70; window = 30; tanB = 1.0; depth = 15; lo = hi = 1.5;
                    break;
            }
            double reach = Reach(rOut, window, tanB) + 2.0;
            double u = r.Dyadic(Math.Max(lowU, reach + 4), Math.Min(highU, s - reach - 4)), v = r.Dyadic(Math.Max(lowV, reach + 4), Math.Min(highV, s - reach - 4));
            u = Math.Floor(u) + 0.5; v = Math.Floor(v) + 0.5;   // on a sample column: the vertices of the ground lie there
            if (cls == CutClass.Seam) {
                int k = (int)Math.Floor((u - 0.5) / LignitePatchWorld.K);
                double off = r.Pick(new[] { 0.0, 0.0, Math.Pow(2, -40), -Math.Pow(2, -40), Math.Pow(2, -30), -Math.Pow(2, -30), Math.Pow(2, -20), -Math.Pow(2, -20), Math.Pow(2, -10) });
                u = k * LignitePatchWorld.K + 0.5 + off;
                if (r.I(3) == 0) { int kv = (int)Math.Floor((v - 0.5) / LignitePatchWorld.K); v = kv * LignitePatchWorld.K + 0.5 + r.Pick(new[] { 0.0, Math.Pow(2, -30), -Math.Pow(2, -20) }); }
                axis = r.Pick(new[] { 0.0, Math.PI / 2, Math.PI, 3 * Math.PI / 2 }); lo = hi = Math.PI / 2;   // a half disc whose straight edge lies on the seam plane (or its perpendicular)
                depth = r.U(1, 8); window = r.U(4, 16); rOut = r.U(8, 30);
            }
            double ground = GroundAt(w, u, v);
            double floor = ground - depth + eps;
            if (cls == CutClass.Coplanar && previous.HasValue && r.I(2) == 0) floor = previous.Value.FloorZ;   // the floor of the earlier cut: two coplanar cut floors
            if (cls == CutClass.Degenerate) {
                switch (r.I(7)) {
                    case 0: window = 0; break;
                    case 1: window = 1e-6; floor = ground; break;
                    case 2: lo = hi = 0; break;
                    case 3: lo = hi = Math.PI; break;
                    case 4: rIn = rOut; break;
                    case 5: rOut = 0.01; rIn = 0.0; break;
                    default: tanB = 1e-3; break;
                }
            }
            return new LigniteCut(name, u, v, axis, lo, hi, rIn, rOut, floor, window, tanB);
        }

        public static List<LigniteCut> Sequence(CutClass cls, ulong seed, int n, LignitePatchWorld w)
        {
            var r = new StressRng(seed ^ ((ulong)cls * 0x9E3779B97F4A7C15UL));
            var l = new List<LigniteCut>();
            LigniteCut? prev = null;
            for (int i = 0; i < n; ++i) { var c = Make(cls, r, w, prev); l.Add(c); prev = c; }
            return l;
        }
    }

    /// <summary> Result of one cut under the oracles. </summary>
    public sealed class CutVerdict
    {
        public LigniteCut Cut;
        public DigCutRecord Record;
        public List<string> Violations = new List<string>();
        public double RemovedExact, RegionDelta;
        public bool Ok => Violations.Count == 0;
        public override string ToString() => Cut + " -> " + (Record?.ToString() ?? "no record") + (Ok ? "" : "  VIOLATIONS: " + string.Join("; ", Violations));
    }

    /// <summary> The oracles of issue 3000 part 2: exact volume bookkeeping and the invariants of the chunk solids after every cut. </summary>
    public static class LigniteCutOracle
    {
        /// <summary> order-independent content hash of a mesh (sum of per-triangle hashes of the coordinate bits) </summary>
        public static ulong MeshHash(DMesh3 m)
        {
            ulong sum = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                var h = new[] { VHash(m.GetVertex(t.a)), VHash(m.GetVertex(t.b)), VHash(m.GetVertex(t.c)) };
                int min = h[0] <= h[1] && h[0] <= h[2] ? 0 : (h[1] <= h[2] ? 1 : 2);
                ulong x = 1469598103934665603UL;
                for (int k = 0; k < 3; ++k) { x ^= h[(min + k) % 3]; x *= 1099511628211UL; x ^= x >> 29; }
                sum += x;
            }
            return sum;
        }
        static ulong VHash(Vector3d p)
        {
            ulong x = (ulong)BitConverter.DoubleToInt64Bits(p.x) * 0x9E3779B97F4A7C15UL;
            x = (x ^ (ulong)BitConverter.DoubleToInt64Bits(p.y)) * 0xBF58476D1CE4E5B9UL;
            return (x ^ (ulong)BitConverter.DoubleToInt64Bits(p.z)) * 0x94D049BB133111EBUL;
        }

        public static (int, int, int, int) RegionOf(DgmTileStore store, LigniteCut c, int marginChunks = 1)
        {
            double R = LigniteCutFuzz.Reach(c.ROut, c.Window, c.TanB) + 1.0;
            int k = ExactDigWorld.ChunkCells;
            var w = store.EnsureExactWorld();
            int cx0 = Math.Max(0, (int)Math.Floor((c.Px - R) / k) - marginChunks), cx1 = Math.Min(w.ChunksX - 1, (int)Math.Floor((c.Px + R) / k) + marginChunks);
            int cy0 = Math.Max(0, (int)Math.Floor((c.Py - R) / k) - marginChunks), cy1 = Math.Min(w.ChunksY - 1, (int)Math.Floor((c.Py + R) / k) + marginChunks);
            return (cx0, cy0, cx1, cy1);
        }

        /// <summary> volume of every chunk of the region about its own local origin (summed in a fixed order), and the chunk meshes </summary>
        public static double RegionVolume(DgmTileStore store, (int, int, int, int) reg, Dictionary<(int, int), DMesh3> meshes = null)
        {
            var w = store.EnsureExactWorld();
            double v = 0;
            for (int cy = reg.Item2; cy <= reg.Item4; ++cy)
                for (int cx = reg.Item1; cx <= reg.Item3; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy);
                    meshes?.Add((cx, cy), m);
                    w.ChunkRange(cx, cy, out int x0, out _, out int y0, out _);
                    v += SurveyReconciliation.Volume(m, x0 + 0.5, y0 + 0.5);
                }
            return v;
        }

        /// <summary> the claimed exact volume must equal the change of the solids of the whole region (also the neighbours the cut did not report) </summary>
        public static string CheckVolume(double claimedExact, double regionBefore, double regionAfter, double scale)
        {
            double d = regionBefore - regionAfter;
            double tol = 1e-9 * Math.Max(1.0, Math.Max(Math.Abs(regionBefore), scale)) + 1e-9 * Math.Max(1.0, Math.Abs(claimedExact));
            return Math.Abs(d - claimedExact) <= tol ? null : $"volume bookkeeping: claimed {claimedExact:R} m3, region changed by {d:R} m3 (tolerance {tol:G3})";
        }

        /// <summary> the demo's own rule (ExactDigWorld.RepairAndCheck): slivers below 1e-12 of the squared chunk diagonal are exact pieces of the solid, counted and not a defect </summary>
        public static readonly double TinyArea = 1e-12 * 2.0 * ExactDigWorld.ChunkCells * ExactDigWorld.ChunkCells;
        /// <summary> noise floor of a volume check, m3: vertex rounding (1e-12 m) times the area of a chunk set; measured on the procedural harness runs (1e-8 .. 1.1e-6 seen), the tolerance is 10x the largest seen </summary>
        public const double VolumeNoiseM3 = 1e-5;
        public static double MinTriangleArea(DMesh3 m)
        {
            double min = double.MaxValue;
            foreach (int tid in m.TriangleIndices()) { Index3i t = m.GetTriangle(tid); double a = (m.GetVertex(t.b) - m.GetVertex(t.a)).Cross(m.GetVertex(t.c) - m.GetVertex(t.a)).Length * 0.5; if (a < min) min = a; }
            return min;
        }

        /// <summary> every chunk of the region is a clean closed solid and every neighbouring pair agrees on its seam plane bit for bit </summary>
        public static List<string> CheckSolids(DgmTileStore store, (int, int, int, int) reg)
        {
            var list = new List<string>();
            var w = store.EnsureExactWorld();
            for (int cy = reg.Item2; cy <= reg.Item4; ++cy)
                for (int cx = reg.Item1; cx <= reg.Item3; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy);
                    string why = MeshRobustRepair.NotCleanReason(m);
                    if (why.Length > 0 && !why.StartsWith("self-intersections", StringComparison.Ordinal) && !(why == "degenerate triangles" && MinTriangleArea(m) <= TinyArea))
                        list.Add($"chunk ({cx},{cy}) not clean: {why}");
                    if (cx < reg.Item3) { if (!w.SeamsAgreeWorld(m, w.ChunkMesh(cx + 1, cy), null, null, true, (cx + 1) * ExactDigWorld.ChunkCells + 0.5, cy, cy * ExactDigWorld.ChunkCells, (cy + 1) * ExactDigWorld.ChunkCells, null, out string d)) list.Add($"seam x ({cx},{cy})|({cx + 1},{cy}): {d}"); }
                    if (cy < reg.Item4) { if (!w.SeamsAgreeWorld(m, w.ChunkMesh(cx, cy + 1), null, null, false, (cy + 1) * ExactDigWorld.ChunkCells + 0.5, cx, cx * ExactDigWorld.ChunkCells, (cx + 1) * ExactDigWorld.ChunkCells, null, out string d)) list.Add($"seam y ({cx},{cy})|({cx},{cy + 1}): {d}"); }
                }
            return list;
        }

        /// <summary> Runs one cut through the cut API and checks it. The cut is given in the store's frame. </summary>
        public static CutVerdict Run(DgmTileStore store, LigniteCut c, double claimScale = 1.0, Func<double, double> tamperClaim = null)
        {
            var v = new CutVerdict { Cut = c };
            var reg = RegionOf(store, c);
            var before = new Dictionary<(int, int), DMesh3>();
            double vb = RegionVolume(store, reg, before);
            var hashBefore = before.ToDictionary(kv => kv.Key, kv => MeshHash(kv.Value));
            double sumBefore = store.RemovedByClass.Sum(), excBefore = store.ExcavatedM3;
            try { store.Carve(c.Px, c.Py, c.Axis, c.Lo, c.Hi, c.RIn, c.ROut, c.FloorZ, c.Window, c.TanB, out _); }
            catch (Exception e) { v.Violations.Add("exception " + e.GetType().Name + ": " + e.Message); return v; }
            var rec = store.DigLog[^1];
            v.Record = rec;
            var after = new Dictionary<(int, int), DMesh3>();
            double va = RegionVolume(store, reg, after);
            if (rec.FellBack) v.Violations.Add("fall-back to the grid: " + rec.Reason);
            if (rec.Refused) {
                foreach (var kv in after) if (hashBefore[kv.Key] != MeshHash(kv.Value)) { v.Violations.Add($"refused cut changed chunk {kv.Key}"); break; }
                return v;
            }
            if (rec.UsedMode == DigMode.ExactBoolean) {
                double claim = tamperClaim != null ? tamperClaim(rec.ExactRemovedM3) : rec.ExactRemovedM3;
                v.RemovedExact = rec.ExactRemovedM3; v.RegionDelta = vb - va;
                string vol = CheckVolume(claim, vb, va, claimScale);
                if (vol != null) v.Violations.Add(vol);
                if (rec.SeamMismatches != 0) v.Violations.Add($"{rec.SeamMismatches} seam mismatches");
                if (rec.ExactRemovedM3 < -VolumeNoiseM3) v.Violations.Add($"negative removed volume {rec.ExactRemovedM3:R}");
                if (!rec.Clean && !rec.FellBack) v.Violations.Add("record not clean: " + rec.Reason);
                double booked = store.RemovedByClass.Sum() - sumBefore;
                double bookedTol = Math.Max(0.10 * Math.Abs(rec.ExactRemovedM3), 2.0);   // documented: the booking samples one line per 1 m2 cell, up to a few % off on small cuts (LIGNITE_EXACT_DIG.md section 6)
                if (Math.Abs(booked - rec.ExactRemovedM3) > bookedTol) v.Violations.Add($"booked {booked:F3} m3 vs exact {rec.ExactRemovedM3:F3} m3");
                if (Math.Abs((store.ExcavatedM3 - excBefore) - booked) > 1e-6 * Math.Max(1.0, Math.Abs(booked))) v.Violations.Add("ExcavatedM3 and the class sums differ");
            }
            v.Violations.AddRange(CheckSolids(store, reg));
            int ov = store.EnsureExactWorld().WorldOverhangColumns();
            if (ov != 0) v.Violations.Add($"{ov} overhang columns in the world");
            return v;
        }

        /// <summary> The independent check of a single cut on a fresh world: the exact difference ground-before minus ground-after (two Booleans in SurveyReconciliation) and its prism reference (no Boolean). </summary>
        public static string CheckIndependent(DgmTileStore store, Func<int, int, double> groundBefore, LigniteCut c, double claimedExact)
        {
            var reg = RegionOf(store, c, 1);
            var rep = SurveyReconciliation.Reconcile(store, groundBefore, null, computeUntouched: true, withReference: true, chunkRange: (reg.Item1, reg.Item2, reg.Item3, reg.Item4));
            if (rep.ChunksFailed > 0) return "reconciliation failed on " + rep.ChunksFailed + " chunks: " + string.Join("; ", rep.Chunks.Where(x => x.Failure.Length > 0).Select(x => x.ToString()));
            double tol = 1e-6 * Math.Max(1.0, claimedExact);
            if (Math.Abs(rep.OverM3 - claimedExact) > tol) return $"independent difference {rep.OverM3:R} vs claimed {claimedExact:R} m3";
            if (Math.Abs(rep.RefOverM3 - claimedExact) > 1e-4 * Math.Max(1.0, claimedExact) + 1e-6) return $"prism reference {rep.RefOverM3:R} vs claimed {claimedExact:R} m3";
            if (rep.UnderM3 > VolumeNoiseM3) return $"cut added {rep.UnderM3:R} m3 of material";
            return null;
        }
    }
}

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Threading;

namespace TetCdtReference
{
    /// <summary>Step 1 on real meshes (pre-registration: issue 2736, "Step 1, real data"): reads an STL, welds vertices by exact equality, scales the
    /// coordinates exactly to integers (every float is a dyadic rational), checks the PLC exactly, runs segment recovery and the cavity route and
    /// verifies the result exactly. Prints one CSV row (header: `MeshRun.Header`). No mesh is kept.</summary>
    static class MeshRun
    {
        public const string Header = "id,status,verts,tris,segs,seg_steiner,present,recovered,failed,verify,fail_reason,seg_ms,cavity_ms,total_ms,coord_bits,dropped_tris,stl_note,passes,dt_ms,gabriel_ms,split_ms,point_bits,splits,variant";

        static long Ms(long ticks) { return ticks * 1000 / Stopwatch.Frequency; }

        public static int Run(string[] args)
        {
            string file = args[1], id = args[2]; int maxVerts = args.Length > 3 ? int.Parse(args[3]) : 400; Recovery.Cap = args.Length > 4 ? int.Parse(args[4]) : 20000;
            double dl = double.Parse(Environment.GetEnvironmentVariable("G3_DEADLINE_S") ?? "540", System.Globalization.CultureInfo.InvariantCulture); Recovery.Deadline = Stopwatch.GetTimestamp() + (long)(dl * Stopwatch.Frequency);   // below the timeout of the shard script, so a slow mesh reports its stage
            Variant.Apply(Environment.GetEnvironmentVariable("G3_VARIANT") ?? Variant.Default);
            var sw = Stopwatch.StartNew(); int PointBits = 0; int dropped = 0; string stlNote = "";
            string Row(string status, int v, int t, int s, int st, int pr, int rc, int fl, string ver, string why, long a, long b, int bits)
            { return string.Join(",", id, status, v, t, s, st, pr, rc, fl, ver, why.Replace(',', ';').Replace('\n', ' '), a, b, sw.ElapsedMilliseconds, bits, dropped, stlNote, Recovery.Passes, Ms(Recovery.DtTicks), Ms(Recovery.GabrielTicks), Ms(Recovery.SplitTicks), PointBits, Recovery.LastSplits, Variant.Current); }
            int emitted = 0;
            void Emit(string row) { if (Interlocked.Exchange(ref emitted, 1) == 0) Console.WriteLine(row); }
            // watchdog: a stage without deadline checks (or one long call) would otherwise end as a bare shell TIMEOUT; report the stage and the facet counter instead
            var dog = new Thread(() =>
            {
                long wait = Recovery.Deadline + 15 * Stopwatch.Frequency - Stopwatch.GetTimestamp();
                if (wait > 0) Thread.Sleep((int)Math.Min(int.MaxValue, wait * 1000 / Stopwatch.Frequency));
                if (Interlocked.Exchange(ref emitted, 1) == 0)
                {
                    Console.WriteLine(Row("TIMEOUT_STUCK", 0, 0, 0, Recovery.LastSplits, 0, 0, 0, "", "no deadline check reached; stage " + Recovery.Stage + " " + Recovery.StageCounter, 0, 0, 0));
                    Console.Out.Flush(); Environment.Exit(0);
                }
            }) { IsBackground = true };
            dog.Start();
            List<double[]> raw; List<(int, int, int)> tris;
            try { Weld(Read(file, out stlNote), out raw, out tris); }
            catch (Exception e) { Emit(Row("READ_ERROR", 0, 0, 0, 0, 0, 0, 0, "", e.GetType().Name, 0, 0, 0)); return 0; }
            int before = tris.Count;
            tris = tris.Where(t => t.Item1 != t.Item2 && t.Item2 != t.Item3 && t.Item1 != t.Item3).ToList();
            dropped = before - tris.Count;   // triangles with a repeated vertex after welding, reported in the row
            // #3297: flat faces recut to planar Delaunay first (G3_FLIP: flat within this share of the diagonal), then needle triangles split until
            // longest / shortest edge <= G3_REFINE, at most G3_REFINE_CAP splits (more: no mesh, row REFINE_CAP). A recut that makes faces cross is dropped.
            int inputVerts = raw.Count;
            string flip = Environment.GetEnvironmentVariable("G3_FLIP"), refine = Environment.GetEnvironmentVariable("G3_REFINE");
            if (flip != null && raw.Count <= maxVerts)
            {
                var inv = System.Globalization.CultureInfo.InvariantCulture;
                var p2 = new List<double[]>(raw); var t2 = new List<(int, int, int)>(tris);
                var ff = new FlatFlips(p2, t2, double.Parse(flip, inv)); ff.FlipAll();
                int cap = int.Parse(Environment.GetEnvironmentVariable("G3_REFINE_CAP") ?? "500", inv);
                if (refine != null) ff.Refine(double.Parse(refine, inv), cap + 1);
                if (ff.Splits > cap) { Emit(Row("REFINE_CAP", raw.Count, tris.Count, 0, 0, 0, 0, 0, "", "more than " + cap + " surface splits", 0, 0, 0)); return 0; }
                bool ok = true;
                try { Facets.CheckPlc(Scale(p2, out _), Segments(t2), t2); } catch (InvalidPlc) { ok = false; }
                catch (DeadlineExceeded) { Emit(Row("TIMEOUT_PLC", raw.Count, tris.Count, 0, 0, 0, 0, 0, "", "deadline in the PLC check", 0, 0, 0)); return 0; }
                Console.Error.WriteLine("flips," + id + "," + ff.Flips + "," + ff.Splits + "," + (ok ? "used" : "dropped") + "," + ff.MaxHeight.ToString("E1", inv) + "," + (FlatFlips.Volume(p2, t2) / FlatFlips.Volume(raw, tris) - 1).ToString("E1", inv));
                if (ok) { raw = p2; tris = t2; }
            }
            var segs = Segments(tris);
            if (inputVerts > maxVerts) { Emit(Row("SKIP_BIG", raw.Count, tris.Count, segs.Count, 0, 0, 0, 0, "", "", 0, 0, 0)); return 0; }
            var pts = Scale(raw, out int bits);
            Recovery.Stage = "plc-check";
            try { Facets.CheckPlc(pts, segs, tris); }
            catch (DeadlineExceeded) { Emit(Row("TIMEOUT_PLC", raw.Count, tris.Count, segs.Count, 0, 0, 0, 0, "", "deadline in the PLC check", 0, 0, bits)); return 0; }
            catch (InvalidPlc e) { Emit(Row("NOT_PLC", raw.Count, tris.Count, segs.Count, 0, 0, 0, 0, "", e.Message, 0, 0, bits)); return 0; }
            RecoveryResult seg;
            Recovery.Stage = "segment-recovery";
            try { seg = Recovery.Run(pts, segs); }
            catch (DeadlineExceeded) { Emit(Row("TIMEOUT_SEG", raw.Count, tris.Count, segs.Count, Recovery.LastSplits, 0, 0, 0, "", "deadline in segment recovery", sw.ElapsedMilliseconds, 0, bits)); return 0; }
            catch (NotTerminated) { Emit(Row("CAPPED", raw.Count, tris.Count, segs.Count, 0, 0, 0, 0, "", "segment recovery hit the split cap " + Recovery.Cap, sw.ElapsedMilliseconds, 0, bits)); return 0; }
            long segMs = sw.ElapsedMilliseconds;
            if (Environment.GetEnvironmentVariable("G3_PROFILE") != null) { double ms(long t) { return t * 1000.0 / Stopwatch.Frequency; } Console.Error.WriteLine("profile: begin " + ms(Recovery.BeginTicks).ToString("F0") + " ms, dt builds " + Recovery.DtBuilds + " in " + ms(Recovery.DtTicks).ToString("F0") + " ms, gabriel " + ms(Recovery.GabrielTicks).ToString("F0") + " ms, splits " + ms(Recovery.SplitTicks).ToString("F0") + " ms, passes " + Recovery.Passes + ", points " + seg.Points.Count + ", max point bits " + seg.Points.Max(p => (int)(new[] { p.X, p.Y, p.Z, p.W }.Max(q => System.Numerics.BigInteger.Abs(q).GetBitLength())))); }

            Cavity.Result cr;
            PointBits = seg.Points.Max(p => (int)new[] { p.X, p.Y, p.Z, p.W }.Max(q => System.Numerics.BigInteger.Abs(q).GetBitLength()));
            Recovery.Stage = "cavity";
            try { cr = Cavity.Run(seg.Points, tris, segs); }
            catch (DeadlineExceeded) { Emit(Row("TIMEOUT_CAVITY", raw.Count, tris.Count, segs.Count, seg.Steiner, 0, 0, 0, "", "deadline in the cavity stage", segMs, sw.ElapsedMilliseconds - segMs, bits)); return 0; }
            catch (NotTerminated) { Emit(Row("CAPPED", raw.Count, tris.Count, segs.Count, seg.Steiner, 0, 0, 0, "", "cavity stage did not terminate", segMs, sw.ElapsedMilliseconds - segMs, bits)); return 0; }
            long cavMs = sw.ElapsedMilliseconds - segMs;
            List<string> bad;
            Recovery.Stage = "verify";
            try { bad = Cavity.Verify(seg.Points, tris, seg.Chains, cr); }
            catch (DeadlineExceeded) { Emit(Row("TIMEOUT_VERIFY", raw.Count, tris.Count, segs.Count, seg.Steiner, cr.Present, cr.Recovered, cr.Failed.Count, "", "deadline in the verification", segMs, cavMs, bits)); return 0; }
            string status = cr.Failed.Count > 0 ? "FAIL_FACETS" : bad.Count > 0 ? "VERIFY_FAIL" : "OK";
            string why = cr.Failed.Count > 0 ? string.Join(" | ", cr.FailReasons.GroupBy(x => x).Select(g => g.Key + " x" + g.Count())) : string.Join(" | ", bad.Take(3));
            if (status == "OK" && Environment.GetEnvironmentVariable("G3_QUALITY") != null) Console.Error.WriteLine(CdtQuality.Row(id, cr.Points, tris, cr.Cells));
            string export = Environment.GetEnvironmentVariable("G3_EXPORT");
            if (status == "OK" && export != null) CdtQuality.Export(export, cr.Points, tris, cr.Cells);
            Emit(Row(status, raw.Count, tris.Count, segs.Count, seg.Steiner, cr.Present, cr.Recovered, cr.Failed.Count, bad.Count == 0 ? "ok" : "bad", why, segMs, cavMs, bits));
            return 0;
        }

        internal static List<(int, int)> Segments(List<(int, int, int)> tris)
        {
            var set = new HashSet<(int, int)>();
            foreach (var (a, b, c) in tris) foreach (var (u, v) in new[] { (a, b), (b, c), (c, a) }) set.Add(u < v ? (u, v) : (v, u));
            return set.OrderBy(x => x).ToList();
        }

        static List<float[]> Read(string file, out string note)
        {
            var bytes = File.ReadAllBytes(file); var list = new List<float[]>(); note = "";
            bool exact = bytes.Length >= 84 && 84L + 50L * BitConverter.ToUInt32(bytes, 80) == bytes.Length;
            // binary with trailing bytes (a size larger than 84 + 50 n): accepted unless the file looks like ASCII (starts with "solid" and has a "facet" in its first 2000 bytes)
            bool looksAscii = Encoding.ASCII.GetString(bytes, 0, Math.Min(bytes.Length, 2000)).TrimStart().StartsWith("solid", StringComparison.Ordinal) && Encoding.ASCII.GetString(bytes, 0, Math.Min(bytes.Length, 2000)).Contains("facet");
            bool binary = exact || (bytes.Length >= 84 && !looksAscii && 84L + 50L * BitConverter.ToUInt32(bytes, 80) <= bytes.Length);
            if (binary && !exact) note = "trailing_bytes";
            if (binary)
            {
                uint n = BitConverter.ToUInt32(bytes, 80);
                for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) { int o = 84 + 50 * i + 12 + 12 * k; list.Add(new[] { BitConverter.ToSingle(bytes, o), BitConverter.ToSingle(bytes, o + 4), BitConverter.ToSingle(bytes, o + 8) }); }
                return list;
            }
            foreach (var line in Encoding.ASCII.GetString(bytes).Split('\n'))
            {
                var w = line.Trim().Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (w.Length == 4 && w[0] == "vertex") list.Add(new[] { float.Parse(w[1], System.Globalization.CultureInfo.InvariantCulture), float.Parse(w[2], System.Globalization.CultureInfo.InvariantCulture), float.Parse(w[3], System.Globalization.CultureInfo.InvariantCulture) });
            }
            if (list.Count == 0 || list.Count % 3 != 0) throw new InvalidDataException("no triangles");
            return list;
        }

        static void Weld(List<float[]> corners, out List<double[]> verts, out List<(int, int, int)> tris)
        {
            var map = new Dictionary<(float, float, float), int>(); verts = new List<double[]>(); tris = new List<(int, int, int)>();
            var ids = new int[corners.Count];
            for (int i = 0; i < corners.Count; i++)
            {
                var c = corners[i]; if (float.IsNaN(c[0]) || float.IsInfinity(c[0]) || float.IsNaN(c[1]) || float.IsInfinity(c[1]) || float.IsNaN(c[2]) || float.IsInfinity(c[2])) throw new InvalidDataException("non-finite coordinate");
                var k = (c[0] == 0 ? 0f : c[0], c[1] == 0 ? 0f : c[1], c[2] == 0 ? 0f : c[2]);
                if (!map.TryGetValue(k, out int id)) { id = verts.Count; map[k] = id; verts.Add(new double[] { k.Item1, k.Item2, k.Item3 }); }
                ids[i] = id;
            }
            for (int i = 0; i < ids.Length; i += 3) tris.Add((ids[i], ids[i + 1], ids[i + 2]));
        }

        /// <summary>Exact integer image of the points: every coordinate m 2^e (m integer) is multiplied by 2^s, s the largest shift needed by any coordinate.</summary>
        internal static List<Pt> Scale(List<double[]> v, out int maxBits)
        {
            int minExp = 0; bool any = false;
            foreach (var p in v) foreach (double d in p) { if (d == 0) continue; var (m, e) = Decompose(d); if (!any || e < minExp) { minExp = e; any = true; } }
            var res = new List<Pt>(); maxBits = 0;
            BigInteger Conv(double d) { if (d == 0) return BigInteger.Zero; var (m, e) = Decompose(d); return m << (e - minExp); }
            foreach (var p in v) { var x = Conv(p[0]); var y = Conv(p[1]); var z = Conv(p[2]); maxBits = Math.Max(maxBits, (int)new[] { x, y, z }.Max(q => BigInteger.Abs(q).GetBitLength())); res.Add(new Pt(x, y, z, 1)); }
            return res;
        }

        static (BigInteger, int) Decompose(double d)
        {
            long bits = BitConverter.DoubleToInt64Bits(d); bool neg = bits < 0; int exp = (int)((bits >> 52) & 0x7FF); long frac = bits & 0xFFFFFFFFFFFFFL;
            long m; int e;
            if (exp == 0) { m = frac; e = -1074; } else { m = frac | (1L << 52); e = exp - 1075; }
            while (m != 0 && (m & 1) == 0) { m >>= 1; e++; }
            return (neg ? -m : m, e);
        }
    }
}

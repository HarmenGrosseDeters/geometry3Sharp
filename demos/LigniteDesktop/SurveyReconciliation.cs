using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> one planned or surveyed height band, a bench of the design or the ground below / above it </summary>
    public sealed class SurveyBand
    {
        public string Name = "";
        public double ZLo, ZHi;
        /// <summary> material the plan says stays but the survey no longer has (m3) </summary>
        public double OverM3;
        /// <summary> material the survey still has above the plan (m3) </summary>
        public double UnderM3;
    }

    /// <summary> result of one chunk of the reconciliation </summary>
    public sealed class SurveyChunkResult
    {
        public int Cx, Cy;
        public double OverM3, UnderM3;
        /// <summary> the same two volumes by the independent prism reference (<see cref="PrismReference"/>, no Boolean); NaN if not computed </summary>
        public double RefOverM3 = double.NaN, RefUnderM3 = double.NaN;
        public double Ms;
        /// <summary> positions where an exact difference touches itself (ExactMeshBoolean.Contacts of the two differences): plan and ground meet along lines or points </summary>
        public int Contacts;
        /// <summary> (V(plan) - V(mined)) - (over - under): zero for two correct differences </summary>
        public double IdentityMissM3;
        /// <summary> "": both differences were clean closed solids; otherwise the library's status or NotCleanReason. The volumes of such a chunk are the prism reference and <see cref="FellBack"/> is set </summary>
        public string Failure = "";
        public bool FellBack;
        public bool Skipped;
        public override string ToString() => $"chunk ({Cx},{Cy}) over {OverM3:F3} under {UnderM3:F3} m3, {Ms:F0} ms{(Failure.Length > 0 ? ", FAILED: " + Failure : "")}{(Skipped ? ", skipped (plan = ground)" : "")}";
    }

    /// <summary> survey reconciliation of a period: over- and under-excavation of the as-mined surface against a plan, per height band and per chunk </summary>
    public sealed class SurveyReport
    {
        public double OverM3, UnderM3;
        public double RefOverM3, RefUnderM3;
        public List<SurveyBand> Bands = new List<SurveyBand>();
        public List<SurveyChunkResult> Chunks = new List<SurveyChunkResult>();
        public int ChunksComputed, ChunksSkipped, ChunksFailed;
        public double TotalMs, MaxChunkMs;
        public bool Clean => ChunksFailed == 0;

        /// <param name="zReference"> the heights of the bands are given relative to this height </param>
        public string Summary(double zReference = 0.0)
        {
            var sb = new StringBuilder();
            var ci = CultureInfo.InvariantCulture;
            sb.Append(string.Format(ci, "over-excavation {0:F1} m3 (plan stays, survey gone), under-excavation {1:F1} m3 (survey above plan); {2} chunks computed, {3} skipped (plan = ground), {4} failed; {5:F1} s, slowest chunk {6:F2} s", OverM3, UnderM3, ChunksComputed, ChunksSkipped, ChunksFailed, TotalMs / 1000.0, MaxChunkMs / 1000.0));
            if (ChunksFailed > 0) sb.Append(string.Format(ci, "\n  NOTE: {0} failed chunks are counted at their prism-reference value (exact, no Boolean), not in the bands", ChunksFailed));
            foreach (var b in Bands) sb.Append(string.Format(ci, "\n  {0}: z {1:F1}..{2:F1}: over {3:F1}, under {4:F1} m3", b.Name, b.ZLo - zReference, b.ZHi - zReference, b.OverM3, b.UnderM3));
            return sb.ToString();
        }
    }

    /// <summary>
    /// Survey reconciliation: the as-mined ground (the exact chunk solids of <see cref="ExactDigWorld"/>) against a plan surface, by two exact Boolean
    /// differences per chunk: over-excavation = plan \ mined, under-excavation = mined \ plan, split by height band with an exact intersection with a slab.
    /// The solids share their side and bottom faces and are nearly coplanar wherever a bench floor was mined to the planned level. Pre-registration: issue 2958.
    /// </summary>
    public static class SurveyReconciliation
    {
        /// <summary> plan height of a sample column: the design stair, but never above the original ground (the design only removes material) </summary>
        public static Func<int, int, double> PlanFromDesign(DgmTileStore original, PitDesign design)
            => (gx, gy) => Math.Min(original.CellHeight(gx, gy), design.DesignZ(gx + 0.5, gy + 0.5));

        /// <summary> bands of a design: below the floor, every bench from toe to crest, above the top bench </summary>
        public static List<(string name, double lo, double hi)> BandsOf(PitDesign design)
        {
            var l = new List<(string, double, double)>();
            l.Add(("below floor", double.NegativeInfinity, design.P.FloorZ));
            foreach (var b in design.Benches.OrderBy(b => b.Index)) l.Add(("bench " + b.Index, b.ToeZ, b.CrestZ));
            double top = design.Benches.Count > 0 ? design.Benches.Max(b => b.CrestZ) : design.P.FloorZ;
            l.Add(("above top", top, double.PositiveInfinity));
            return l;
        }

        /// <summary>
        /// Reconcile. <paramref name="plan"/> gives the plan height of a sample column; <paramref name="bands"/> split the volumes by height (null: one band).
        /// A chunk whose plan equals the ground grid on its whole footprint is skipped unless <paramref name="computeUntouched"/> (a stress run does not skip).
        /// </summary>
        public static SurveyReport Reconcile(DgmTileStore store, Func<int, int, double> plan, IReadOnlyList<(string name, double lo, double hi)> bands = null,
            bool computeUntouched = false, bool withReference = true, Action<ExactMeshBoolean> configure = null, int maxParallel = 0, (int cx0, int cy0, int cx1, int cy1)? chunkRange = null)
        {
            var world = store.EnsureExactWorld();
            var sw = Stopwatch.StartNew();
            var bandList = bands ?? new List<(string, double, double)> { ("all", double.NegativeInfinity, double.PositiveInfinity) };
            var report = new SurveyReport();
            foreach (var b in bandList) report.Bands.Add(new SurveyBand { Name = b.name, ZLo = b.lo, ZHi = b.hi });
            var keys = new List<(int cx, int cy)>();
            int ax0 = chunkRange?.cx0 ?? 0, ay0 = chunkRange?.cy0 ?? 0;
            int ax1 = Math.Min(world.ChunksX - 1, chunkRange?.cx1 ?? int.MaxValue), ay1 = Math.Min(world.ChunksY - 1, chunkRange?.cy1 ?? int.MaxValue);
            for (int cy = ay0; cy <= ay1; ++cy)
                for (int cx = ax0; cx <= ax1; ++cx) keys.Add((cx, cy));
            var results = new SurveyChunkResult[keys.Count];
            var bandOver = new double[keys.Count][];
            var bandUnder = new double[keys.Count][];
            var meshes = new DMesh3[keys.Count];
            // as-mined chunks are fetched serially (Get may rebuild from the grid); the booleans run in parallel
            for (int i = 0; i < keys.Count; ++i) {
                var (cx, cy) = keys[i];
                world.ChunkRange(cx, cy, out int x0, out int x1, out int y0, out int y1);
                bool same = true;
                for (int y = y0; y <= y1 && same; ++y)
                    for (int x = x0; x <= x1; ++x)
                        if (plan(x, y) != store.CellHeight(x, y)) { same = false; break; }
                results[i] = new SurveyChunkResult { Cx = cx, Cy = cy };
                if (same && !computeUntouched) { results[i].Skipped = true; continue; }
                meshes[i] = world.ChunkMesh(cx, cy);
            }
            var opts = new ParallelOptions { MaxDegreeOfParallelism = maxParallel > 0 ? maxParallel : Environment.ProcessorCount };
            Parallel.For(0, keys.Count, opts, i => {
                var r = results[i];
                if (r.Skipped) return;
                var t0 = Stopwatch.StartNew();
                world.ChunkRange(r.Cx, r.Cy, out int x0, out int x1, out int y0, out int y1);
                try {
                    DMesh3 mined = meshes[i];
                    DMesh3 planMesh = world.BuildPlanChunkMesh(r.Cx, r.Cy, plan);
                    if (withReference) PrismReference(mined, planMesh, out r.RefOverM3, out r.RefUnderM3);
                    bandOver[i] = new double[bandList.Count]; bandUnder[i] = new double[bandList.Count];
                    int contacts = 0;
                    string why = Difference(planMesh, mined, bandList, configure, x0, x1, y0, y1, store.ZMin, out double over, bandOver[i], ref contacts);
                    double under = 0;
                    if (why.Length == 0) why = Difference(mined, planMesh, bandList, configure, x0, x1, y0, y1, store.ZMin, out under, bandUnder[i], ref contacts);
                    if (why.Length == 0) {
                        // identity of the two differences: V(mined) = V(plan) - over + under, an independent check of both exact results (they are separate booleans)
                        double vPlan = Volume(planMesh, x0 + 0.5, y0 + 0.5), vMined = Volume(mined, x0 + 0.5, y0 + 0.5);
                        double miss = (vPlan - vMined) - (over - under);
                        r.IdentityMissM3 = miss;
                        why = IdentityBreak(vPlan, vMined, over, under);
                    }
                    r.Contacts = contacts;
                    if (why.Length > 0) DumpPair(r, planMesh, mined, why, x0, y0);
                    if (why.Length > 0) { r.Failure = why; } else { r.OverM3 = over; r.UnderM3 = under; }
                } catch (Exception e) { r.Failure = "exception " + e.GetType().Name + ": " + e.Message; }
                r.Ms = t0.Elapsed.TotalMilliseconds;
            });
            for (int i = 0; i < keys.Count; ++i) {
                var r = results[i];
                report.Chunks.Add(r);
                if (r.Skipped) { ++report.ChunksSkipped; continue; }
                ++report.ChunksComputed;
                report.MaxChunkMs = Math.Max(report.MaxChunkMs, r.Ms);
                if (r.Failure.Length > 0) {
                    ++report.ChunksFailed; r.FellBack = true;
                    if (!double.IsNaN(r.RefOverM3)) { r.OverM3 = r.RefOverM3; r.UnderM3 = r.RefUnderM3; }   // prism value, flagged
                    // (its split by band is not known: it is counted in the totals only)
                } else {
                    for (int b = 0; b < bandList.Count; ++b) { report.Bands[b].OverM3 += bandOver[i][b]; report.Bands[b].UnderM3 += bandUnder[i][b]; }
                }
                report.OverM3 += r.OverM3; report.UnderM3 += r.UnderM3;
                if (!double.IsNaN(r.RefOverM3)) { report.RefOverM3 += r.RefOverM3; report.RefUnderM3 += r.RefUnderM3; }
            }
            report.TotalMs = sw.Elapsed.TotalMilliseconds;
            return report;
        }

        /// <summary> debugging aid: with G3_SURVEY_DUMP=dir a failing chunk pair is written there (OBJ of the plan and the mined solid, in the store's frame, plus a note); never committed </summary>
        static void DumpPair(SurveyChunkResult r, DMesh3 plan, DMesh3 mined, string why, int x0, int y0)
        {
            string dir = Environment.GetEnvironmentVariable("G3_SURVEY_DUMP");
            if (string.IsNullOrEmpty(dir)) return;
            System.IO.Directory.CreateDirectory(dir);
            void Obj(string name, DMesh3 m)
            {
                var sb = new StringBuilder();
                var map = new Dictionary<int, int>(); int n = 0;
                foreach (int vid in m.VertexIndices()) { map[vid] = ++n; var v = m.GetVertex(vid); sb.Append(string.Format(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R}\n", v.x, v.y, v.z)); }
                foreach (int tid in m.TriangleIndices()) { var t = m.GetTriangle(tid); sb.Append($"f {map[t.a]} {map[t.b]} {map[t.c]}\n"); }
                System.IO.File.WriteAllText(System.IO.Path.Combine(dir, name), sb.ToString());
            }
            string id = $"chunk_{r.Cx}_{r.Cy}";
            Obj(id + "_mined.obj", mined); Obj(id + "_plan.obj", plan);
            System.IO.File.WriteAllText(System.IO.Path.Combine(dir, id + ".txt"), $"chunk ({r.Cx},{r.Cy}), frame: world metres, sample column origin ({x0},{y0}) = x {x0 + 0.5}, y {y0 + 0.5}\nfailure: {why}\nops: plan minus mined, then mined minus plan, ExactMeshBoolean with RoundingMaxDisplacement = {RoundingDisplacement.ToString("R", CultureInfo.InvariantCulture)}\n");
        }

        // the displacement bound of the rounding repair, relative to the solid's diagonal: ten times tighter than the library's default 1e-5. The default lets the repair contract an
        // edge of 4.5e-5 m, which moved one chunk's volume by 6.0e-4 m3, more than the volume identity (1e-6 relative) allows; the exact result needs about 1e-9 m there (#2978)
        internal const double RoundingDisplacement = 1e-6;

        // the booleans of the survey, the whole difference and the slab of a band: both with the survey's bound and the conflict search
        static ExactMeshBoolean Boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations operation, Action<ExactMeshBoolean> configure)
        {
            var op = new ExactMeshBoolean(a, b, operation) { RoundingMaxDisplacement = RoundingDisplacement, RoundingConflictSearch = true };     // (a result that is not clean fails the chunk, #2978)
            configure?.Invoke(op);
            return op;
        }

        // a minus b as a clean closed solid; its volume (about a local origin) in total and per band
        internal static string Difference(DMesh3 a, DMesh3 b, IReadOnlyList<(string name, double lo, double hi)> bands, Action<ExactMeshBoolean> configure,
            int x0, int x1, int y0, int y1, double zMin, out double volume, double[] perBand, ref int contacts)
        {
            volume = 0;
            ExactMeshBoolean op = Boolean(a, new DMesh3(b), ExactMeshBoolean.Operations.Difference, configure);
            if (!op.Compute() || op.Result == null) return $"boolean {op.Status}: {op.Error}";
            DMesh3 res = op.Result;
            if (res.TriangleCount == 0) return "";
            string why = CleanReason(op);
            if (why.Length > 0) return "result not clean: " + why;
            contacts += op.Contacts;
            double ox = x0 + 0.5, oy = y0 + 0.5;
            volume = Volume(res, ox, oy);
            if (volume < 0) return "negative volume " + volume.ToString("G6", CultureInfo.InvariantCulture);
            if (bands.Count == 1 && double.IsNegativeInfinity(bands[0].lo) && double.IsPositiveInfinity(bands[0].hi)) { perBand[0] = volume; return ""; }
            double sum = 0;
            for (int k = 0; k < bands.Count; ++k) {
                var (name, lo, hi) = bands[k];
                DMesh3 slab = Slab(x0 - 1.0, x1 + 2.0, y0 - 1.0, y1 + 2.0, Math.Max(lo, zMin - 10.0), Math.Min(hi, 1e5));
                ExactMeshBoolean iop = Boolean(res, slab, ExactMeshBoolean.Operations.Intersection, configure);
                if (!iop.Compute() || iop.Result == null) return $"slab {name}: boolean {iop.Status}: {iop.Error}";
                if (iop.Result.TriangleCount == 0) continue;
                string w2 = CleanReason(iop);
                if (w2.Length > 0) return $"slab {name}: result not clean: {w2}";
                perBand[k] = Volume(iop.Result, ox, oy);
                sum += perBand[k];
            }
            // the bands tile the z axis, so they must add up to the whole (the slabs cover the chunk column)
            if (Math.Abs(sum - volume) > 1e-6 * Math.Max(1.0, volume)) return $"bands add up to {sum.ToString("G9", CultureInfo.InvariantCulture)}, whole {volume.ToString("G9", CultureInfo.InvariantCulture)}";
            return "";
        }

        /// <summary>
        /// "" if the result of <paramref name="op"/> is a clean closed solid. Where the plan and the ground touch (a bench floor mined to the planned level, a
        /// wall that ends on the plan) the exact result touches itself at points or along edges: ExactMeshBoolean.Contacts &gt; 0, RoundingClean, and
        /// MeshRobustRepair.NotCleanReason says "self-intersections" by documented design. Such a result is accepted; any other reason, or contacts the rounding made
        /// (RoundingClean false), is a failure.
        /// </summary>
        static string CleanReason(ExactMeshBoolean op)
        {
            string why = CleanReason(MeshRobustRepair.NotCleanReason(op.Result), op.RoundingClean, op.Contacts);
            if (why.Length > 0 && Environment.GetEnvironmentVariable("G3_SURVEY_DIAG") != null)
                Console.WriteLine($"DIAG {why}; roundingClean {op.RoundingClean} contacts {op.Contacts} status {op.Status} remaining inter/degen/contacts {op.Rounding?.RemainingIntersections}/{op.Rounding?.RemainingDegenerate}/{op.Rounding?.RemainingFalseContacts}; all reasons: {MeshRobustRepair.NotCleanReasons(op.Result)}");
            return why;
        }

        /// <summary> the rule of <see cref="CleanReason(ExactMeshBoolean)"/> on its three inputs (the reason of NotCleanReason, ExactMeshBoolean.RoundingClean, ExactMeshBoolean.Contacts) </summary>
        internal static string CleanReason(string notCleanReason, bool roundingClean, int contacts)
        {
            if (notCleanReason.Length == 0) return "";
            if (notCleanReason == "self-intersections" && roundingClean && contacts > 0) return "";
            return notCleanReason + (roundingClean ? "" : " (rounding not clean)");
        }

        /// <summary> "" if V(plan) - V(mined) = over - under to 1e-6 relative (plus 1e-6 m3); else the message of the failure </summary>
        internal static string IdentityBreak(double vPlan, double vMined, double over, double under)
        {
            double miss = (vPlan - vMined) - (over - under);
            return Math.Abs(miss) > 1e-6 * Math.Max(1.0, Math.Abs(vPlan - vMined)) + 1e-6 ? $"volume identity broken by {miss.ToString("G6", CultureInfo.InvariantCulture)} m3" : "";
        }

        /// <summary> volume of a closed mesh about the local origin (ox, oy, 0): the sum about the world origin is cancellation noise for a small solid at UTM-like coordinates </summary>
        public static double Volume(DMesh3 m, double ox, double oy)
        {
            double v = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                a.x -= ox; a.y -= oy; b.x -= ox; b.y -= oy; c.x -= ox; c.y -= oy;
                v += a.Cross(b).Dot(c) / 6.0;
            }
            return v;
        }

        static DMesh3 Slab(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            var m = new DMesh3();
            var v = new int[8];
            for (int i = 0; i < 8; ++i) v[i] = m.AppendVertex(new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1));
            int[][] q = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (var f in q) { m.AppendTriangle(v[f[0]], v[f[1]], v[f[2]]); m.AppendTriangle(v[f[0]], v[f[2]], v[f[3]]); }
            if (ExactDigWorld.SignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary>
        /// Independent reference without a Boolean: over = integral of max(0, zPlan - zMined) and under = integral of max(0, zMined - zPlan) over the plan view. Both
        /// ground solids have no overhangs, so each is the graph of a piecewise linear function over the chunk footprint, given by its upward-facing triangles
        /// (walls project to zero area). Every pair of a plan triangle and a mined triangle is clipped in plan (convex, double arithmetic), the difference of the two
        /// linear heights is linear on the overlap, and the positive and negative parts are integrated per fan triangle with <see cref="PositivePart"/>. Walls and
        /// cut faces are part of the mined function, so unlike a sample-grid reference this holds where the machine cut between the samples.
        /// </summary>
        internal static void PrismReference(DMesh3 mined, DMesh3 plan, out double over, out double under)
        {
            var mt = UpwardTriangles(mined); var pt = UpwardTriangles(plan);
            over = 0; under = 0;
            var poly = new List<(double x, double y)>(12);
            foreach (var p in pt) {
                foreach (var m in mt) {
                    if (m.MaxX <= p.MinX || m.MinX >= p.MaxX || m.MaxY <= p.MinY || m.MinY >= p.MaxY) continue;
                    ClipTriangles(p, m, poly);
                    if (poly.Count < 3) continue;
                    var (x0, y0) = poly[0];
                    for (int i = 1; i + 1 < poly.Count; ++i) {
                        var (x1, y1) = poly[i]; var (x2, y2) = poly[i + 1];
                        double area2 = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);   // twice the area, counter-clockwise
                        if (!(area2 > 0)) continue;
                        double d0 = p.Z(x0, y0) - m.Z(x0, y0), d1 = p.Z(x1, y1) - m.Z(x1, y1), d2 = p.Z(x2, y2) - m.Z(x2, y2);
                        over += area2 * PositivePart(d0, d1, d2);          // PositivePart is for an area of 1/2, so 2 * area scales it
                        under += area2 * PositivePart(-d0, -d1, -d2);
                    }
                }
            }
        }

        sealed class UpTri
        {
            public double Ax, Ay, Bx, By, Cx, Cy, Za, Zb, Zc, MinX, MaxX, MinY, MaxY, Det;
            public double Z(double x, double y)
            {
                double l1 = ((x - Ax) * (Cy - Ay) - (Cx - Ax) * (y - Ay)) / Det, l2 = ((Bx - Ax) * (y - Ay) - (x - Ax) * (By - Ay)) / Det;
                return Za + l1 * (Zb - Za) + l2 * (Zc - Za);
            }
        }

        static List<UpTri> UpwardTriangles(DMesh3 m)
        {
            var l = new List<UpTri>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                double det = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);   // > 0: counter-clockwise in plan = faces up
                if (!(det > 0)) continue;
                l.Add(new UpTri { Ax = a.x, Ay = a.y, Bx = b.x, By = b.y, Cx = c.x, Cy = c.y, Za = a.z, Zb = b.z, Zc = c.z, Det = det,
                    MinX = Math.Min(a.x, Math.Min(b.x, c.x)), MaxX = Math.Max(a.x, Math.Max(b.x, c.x)), MinY = Math.Min(a.y, Math.Min(b.y, c.y)), MaxY = Math.Max(a.y, Math.Max(b.y, c.y)) });
            }
            return l;
        }

        // Sutherland-Hodgman: triangle p clipped by the three half planes of triangle m (both counter-clockwise)
        static void ClipTriangles(UpTri p, UpTri m, List<(double x, double y)> poly)
        {
            poly.Clear();
            poly.Add((p.Ax, p.Ay)); poly.Add((p.Bx, p.By)); poly.Add((p.Cx, p.Cy));
            double[] ex = { m.Ax, m.Bx, m.Cx }, ey = { m.Ay, m.By, m.Cy };
            var tmp = new List<(double x, double y)>(12);
            for (int e = 0; e < 3 && poly.Count > 0; ++e) {
                double x0 = ex[e], y0 = ey[e], x1 = ex[(e + 1) % 3], y1 = ey[(e + 1) % 3];
                double Side(double x, double y) => (x1 - x0) * (y - y0) - (y1 - y0) * (x - x0);   // >= 0: left of the edge = inside
                tmp.Clear();
                for (int i = 0; i < poly.Count; ++i) {
                    var a = poly[i]; var b = poly[(i + 1) % poly.Count];
                    double sa = Side(a.x, a.y), sb = Side(b.x, b.y);
                    if (sa >= 0) tmp.Add(a);
                    if ((sa >= 0) != (sb >= 0)) { double t = sa / (sa - sb); tmp.Add((a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))); }
                }
                poly.Clear(); poly.AddRange(tmp);
            }
        }

        /// <summary> integral of max(d, 0) over a triangle of area 1/2 where d is linear with the given corner values </summary>
        public static double PositivePart(double d0, double d1, double d2)
        {
            double a = Math.Min(d0, Math.Min(d1, d2)), c = Math.Max(d0, Math.Max(d1, d2)), b = d0 + d1 + d2 - a - c;
            const double area = 0.5;
            if (a >= 0) return area * (a + b + c) / 3.0;
            if (c <= 0) return 0;
            if (b <= 0) return area * c * c * c / (3.0 * (c - a) * (c - b));   // one corner above
            return area * (a + b + c) / 3.0 + area * (-a) * (-a) * (-a) / (3.0 * (b - a) * (c - a));          // two corners above: whole integral plus the negative part
        }
    }

    /// <summary>
    /// A plan built from planned cuts: the nominal floor of every planned strip (annular sector rIn..rOut, down to its floor, vertical walls, no batter), on the
    /// 1 m grid of the store. The plan height of a sample column is the lowest planned floor over it, never above the original ground. Against the as-mined
    /// ground (curved batter beyond rOut, reach window) it shows where the machine took more (batter wedge, over-excavation) or less (reach limit, under-excavation).
    /// </summary>
    public sealed class SurveyPlan
    {
        readonly DgmTileStore _original;
        readonly Dictionary<long, double> _floor = new Dictionary<long, double>();
        public int MinX = int.MaxValue, MaxX = int.MinValue, MinY = int.MaxValue, MaxY = int.MinValue;
        public int Cuts { get; private set; }
        readonly object _lock = new object();

        /// <summary> an immutable copy of the plan as it is now: the live plan keeps growing on the sim thread while a reconciliation runs off it </summary>
        public SurveyPlan Snapshot()
        {
            lock (_lock) {
                var c = new SurveyPlan(_original) { MinX = MinX, MaxX = MaxX, MinY = MinY, MaxY = MaxY, Cuts = Cuts };
                foreach (var kv in _floor) c._floor[kv.Key] = kv.Value;
                return c;
            }
        }

        /// <param name="original"> the ground before any planned cut (<see cref="DgmTileStore.Original"/>) </param>
        public SurveyPlan(DgmTileStore original) { _original = original ?? throw new ArgumentNullException(nameof(original)); }

        static long Key(int x, int y) => ((long)y << 32) | (uint)x;

        /// <summary> add a planned strip (same arguments as a cut) </summary>
        public void AddStrip(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ)
        {
            lock (_lock) AddStripLocked(px, py, axis, lo, hi, rIn, rOut, floorZ);
        }

        void AddStripLocked(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ)
        {
            double r0 = Math.Max(rIn, 0.5);
            if (!(rOut - r0 > 0.01) || lo + hi <= 1e-9) return;
            double floor = Math.Max(floorZ, _original.ZMin + 1.0);
            bool full = lo + hi >= 2 * Math.PI - 1e-9;
            int x0 = (int)Math.Floor(px - rOut - 1), x1 = (int)Math.Ceiling(px + rOut + 1), y0 = (int)Math.Floor(py - rOut - 1), y1 = (int)Math.Ceiling(py + rOut + 1);
            x0 = Math.Max(0, x0); y0 = Math.Max(0, y0);
            int maxX = _original.TilesX * DgmTileStore.TileSize - 1, maxY = _original.TilesY * DgmTileStore.TileSize - 1;
            x1 = Math.Min(maxX, x1); y1 = Math.Min(maxY, y1);
            ++Cuts;
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    double dx = x + 0.5 - px, dy = y + 0.5 - py, r = Math.Sqrt(dx * dx + dy * dy);
                    if (r < r0 || r > rOut) continue;
                    if (!full) {
                        double d = Math.IEEERemainder(Math.Atan2(dy, dx) - axis, 2 * Math.PI);
                        if (d < -lo || d > hi) continue;
                    }
                    long k = Key(x, y);
                    if (!_floor.TryGetValue(k, out double f) || floor < f) _floor[k] = floor;
                    MinX = Math.Min(MinX, x); MaxX = Math.Max(MaxX, x); MinY = Math.Min(MinY, y); MaxY = Math.Max(MaxY, y);
                }
        }

        public void AddCut(DigCutRecord r) { if (!r.Refused) AddStrip(r.Px, r.Py, r.Axis, r.Lo, r.Hi, r.RIn, r.ROut, r.FloorZ); }

        /// <summary> plan height of a sample column </summary>
        public double Height(int gx, int gy)
        {
            double g = _original.CellHeight(gx, gy);
            return _floor.TryGetValue(Key(gx, gy), out double f) && f < g ? f : g;
        }

        /// <summary> chunk range covering the planned cuts (null if there are none) </summary>
        public (int cx0, int cy0, int cx1, int cy1)? ChunkRange(int chunkCells)
            => Cuts == 0 || MinX > MaxX ? ((int, int, int, int)?)null : (Math.Max(0, MinX / chunkCells - 1), Math.Max(0, MinY / chunkCells - 1), MaxX / chunkCells + 1, MaxY / chunkCells + 1);
    }
}

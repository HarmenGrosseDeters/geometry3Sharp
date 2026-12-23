// Round 4 (#3204): features merged since round 3 or not probed yet. Limits are the ones registered on the issue before the first run.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    // ---------------------------------------------------------------- SolidPlaneCut

    static void PlaneCutGround(Ground g)
    {
        foreach (var (name, o, n) in CutPlanes(g.Plain, 77 + (ulong)g.Id).Where(p => p.name is "oblique" or "best-fit" or "cell-diagonal")) {
            var op = new SolidPlaneCut(new DMesh3(g.Mesh), o, n); var sw = Stopwatch.StartNew(); bool ok; string thrown = "";
            try { ok = op.Compute(); } catch (Exception e) { ok = false; thrown = e.GetType().Name; }
            double ms = sw.Elapsed.TotalMilliseconds, total = Vol(g.Mesh);
            // Kept is on the side the normal points away from
            bool Half(DMesh3 m, Vector3d nn, double shift, SolidPlaneCut.HalfKind kind, out ColumnOracle.Outcome c)
            { c = ColumnOracle.CheckCut(m, g.Mesh, o + shift * nn, nn, 300, 9, 1e-6); return c.Bad == 0 && c.Unbalanced == 0 && (m.TriangleCount == 0 || kind == SolidPlaneCut.HalfKind.SolidWithContacts || Clean(m) == ""); }
            bool right = false, seen = true; int bad = -1, unbalanced = -1; double worst = double.NaN, missing = double.NaN;
            if (ok) {
                bool a = Half(op.Kept, n, 0, op.KeptKind, out var ca), b = Half(op.Removed, -n, 0, op.RemovedKind, out var cb);
                missing = Math.Abs(Vol(op.Kept) + Vol(op.Removed) - total) / total; bad = ca.Bad + cb.Bad; unbalanced = ca.Unbalanced + cb.Unbalanced; worst = Math.Max(ca.WorstM, cb.WorstM);
                right = a && b && missing <= 1e-9;
                foreach (var (m, nn, kind) in new[] { (op.Kept, n, op.KeptKind), (op.Removed, -n, op.RemovedKind) }) {
                    bool Rejected(DMesh3 r, double shift = 0) => !Half(r, nn, shift, kind, out _);
                    if (m.TriangleCount == 0) seen &= Rejected(g.Mesh);
                    else if (Math.Abs(Vol(m) - total) < 1e-9 * total) seen &= Rejected(new DMesh3());
                    else seen &= Rejected(m, 0.01) && Rejected(m, -0.01) && Rejected(g.Mesh) && Rejected(new DMesh3());
                }
            }
            Row(new { kind = "planecut", verdict = Verdict("planecut", ok || thrown != "", right && thrown == "", seen), g.Id, g.Class, ground = g.Kind, plane = name, status = op.Status.ToString(), error = thrown != "" ? thrown : ok ? "" : op.Status.ToString(), op.IsExact, keptKind = op.KeptKind.ToString(), removedKind = op.RemovedKind.ToString(), bad, worst, unbalanced, volMissing = missing, ms = Math.Round(ms), inTris = g.Mesh.TriangleCount });
        }
    }

    // ---------------------------------------------------------------- SolidFracture

    static void FractureGround(Ground g, int seeds)
    {
        var box = g.Mesh.GetBounds(); var at = SolidFracture.RandomSeeds(g.Mesh, seeds, 100 + g.Id);
        var op = new SolidFracture(new DMesh3(g.Mesh), at) { MinPieceFraction = 0 }; var cts = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(300)); op.Cancellation = cts.Token;
        var sw = Stopwatch.StartNew(); bool ok; string thrown = "";
        try { ok = op.Compute(); } catch (Exception e) { ok = false; thrown = e.GetType().Name; }
        double ms = sw.Elapsed.TotalMilliseconds, total = Vol(g.Mesh);
        bool right = false, seen = false; string why = ""; double volOff = double.NaN; int judged = 0;
        if (ok) {
            var pieces = op.Pieces.Select(p => (mesh: p.Mesh, seed: p.SeedIndex)).ToList();
            var rng = new SplitMix(5); var ground = Soup(g.Mesh); var d = new DistanceOracle(g.Mesh, 2); var walls = pieces.Select(p => new DistanceOracle(p.mesh, 2)).ToArray();
            var pts = new List<(Vector3d p, bool inside, int nearest)>();
            var all = Enumerable.Range(0, 3000).Select(_ => new Vector3d(box.Min.x + rng.Next() * box.Width, box.Min.y + rng.Next() * box.Height, box.Min.z + rng.Next() * box.Depth)).ToArray();
            var kept = new (Vector3d, bool, int, bool)[all.Length];
            System.Threading.Tasks.Parallel.For(0, all.Length, i => {
                var q = all[i]; var order = Enumerable.Range(0, at.Count).OrderBy(k => q.Distance(at[k])).Take(2).ToArray();
                bool clear = d.Distance(q) > 1e-3 && (order.Length < 2 || (q.Distance(at[order[1]]) - q.Distance(at[order[0]])) > 2e-3);
                kept[i] = (q, Math.Abs(Winding(ground, q)) > 0.5, order[0], clear);
            });
            pts = kept.Where(k => k.Item4).Select(k => (k.Item1, k.Item2, k.Item3)).ToList(); judged = pts.Count;
            string Why(List<(DMesh3 mesh, int seed)> ps)
            {
                if (ps.Count == 0) return "no pieces";
                double v = ps.Sum(p => Vol(p.mesh)); if (Math.Abs(v - total) > 1e-9 * total) return "volumes";
                var soups = ps.Select(p => (soup: Soup(p.mesh), box: p.mesh.GetBounds(), p.seed)).ToArray(); int wrong = 0, seed = 0;
                System.Threading.Tasks.Parallel.For(0, pts.Count, i => {
                    var (q, inside, nearest) = pts[i]; int n = 0, s = -1;
                    foreach (var p in soups) if (p.box.Contains(q) && Math.Abs(Winding(p.soup, q)) > 0.5) { ++n; s = p.seed; }
                    if (n != (inside ? 1 : 0)) System.Threading.Interlocked.Increment(ref wrong); else if (inside && s != nearest) System.Threading.Interlocked.Increment(ref seed);
                });
                return wrong > 0 ? $"{wrong} points in the wrong number of pieces" : seed > 0 ? $"{seed} points in a piece of another seed" : "";
            }
            why = Why(pieces); volOff = Math.Abs(pieces.Sum(p => Vol(p.mesh)) - total) / total;
            int unclean = pieces.Count(p => Clean(p.mesh) != ""); if (why == "" && unclean > 0) why = unclean + " pieces not clean";
            right = why == "";
            if (right) {
                int big = Enumerable.Range(0, pieces.Count).OrderByDescending(i => Vol(pieces[i].mesh)).First();
                List<(DMesh3 mesh, int seed)> With(Action<List<(DMesh3 mesh, int seed)>> change) { var l = pieces.ToList(); change(l); return l; }
                seen = Why(With(l => l.RemoveAt(big))) != "" && Why(With(l => l.Add(l[big]))) != "" && Why(With(l => l[big] = (Moved(l[big].mesh, new Vector3d(1, 0, 0)), l[big].seed))) != ""
                    && Why(With(l => l[big] = (l[big].mesh, (l[big].seed + 1) % at.Count))) != "";
            }
        }
        Row(new { kind = "fracture", verdict = Verdict("fracture", ok || thrown != "", right && thrown == "", seen), g.Id, g.Class, ground = g.Kind, seeds = at.Count, status = op.Status.ToString(), error = thrown != "" ? thrown : op.Error ?? "", pieces = op.Pieces.Count, why, volOff, judged, op.SeedsMoved, ms = Math.Round(ms), inTris = g.Mesh.TriangleCount });
    }

    // ---------------------------------------------------------------- tets with a surface tolerance

    static void TetToleranceGround(Ground g)
    {
        const double T = 0.001; var input = g.Mesh; double inVol = Vol(input), diag = input.GetBounds().DiagonalLength, near = T * diag;
        var topo = TetTopology(input); var op = new MeshTetrahedralization(new DMesh3(input)) { SurfaceTolerance = T };
        var sw = Stopwatch.StartNew(); op.CancelF = () => sw.Elapsed.TotalSeconds > 400; bool ok; string thrown = "";
        try { ok = op.Compute(); } catch (Exception e) { ok = false; thrown = e.GetType().Name + ": " + e.Message; }
        double ms = sw.Elapsed.TotalMilliseconds; bool within = ok && op.Counts.TryGetValue("surface_tolerance", out long used) && used == 1;
        double area = input.TriangleIndices().Sum(t => input.GetTriArea(t)); string why = ""; bool right = false, seen = false; double out1 = double.NaN, out2 = double.NaN;
        var place = ok && !within ? new TetPlace(input, op.UsedOffset, op.UsedAlpha) : null; var toInput = within ? new DistanceOracle(input, 2) : null;
        if (ok) {
            string Why(Tets m, bool measure)
            {
                string bad = TetInvalid(m); if (bad != "") return bad;
                var b = BoundaryMesh(m);
                if (TetTopology(b) != topo) return "topology";
                if (!within) return Math.Abs(TetVolume(m) / inVol - 1) > 0.05 ? "volume" : TetLocationOff(place, op.Wrap.Result, b, new TetMeasure(), !measure);
                if (Math.Abs(TetVolume(m) - inVol) > area * near) return "volume";
                double a = toInput.Largest(b, 0.5).max; if (measure) out1 = a; if (a > near * (1 + 1e-6)) return "boundary too far from the ground";
                var tree = new DistanceOracle(b, 2); double v = input.VertexIndices().Max(i => tree.Distance(input.GetVertex(i))); if (measure) out2 = v;
                return v > 2 * near * (1 + 1e-6) ? "ground vertex too far from the boundary" : "";
            }
            var result = new Tets(op.Result); why = Why(result, true); right = why == "";
            var onTop = TopVertex(g, result.B.Select(f => result.V[f.a]).ToArray());
            Tets Planted(Action<Tets> change) { var m = result.Copy(); change(m); return m; }
            Tets All(Func<Vector3d, Vector3d> map) => Planted(m => { for (int i = 0; i < m.V.Length; ++i) m.V[i] = map(m.V[i]); });
            var plants = new[] { Planted(m => m.T.RemoveAt(m.T.Count / 2)), All(p => p - 0.5 * Vector3d.AxisZ), All(p => p + 0.5 * Vector3d.AxisX), All(Dent(onTop, 3, -1)), Planted(m => { m.T.Clear(); m.B.Clear(); }) };
            seen = right && plants.All(m => Why(m, false) != "");
        }
        bool hollow = topo.hollows > 0; if (hollow && !ok && op.Status == MeshTetrahedralization.TetStatus.CavityInput) { right = true; seen = true; }
        // a fallback to the wrap counts as refused by the tolerance way, and its result is judged by the location rules
        string verdict = Verdict(within || (hollow && !ok) || thrown != "" ? "tettol" : "tettol-fallback", ok || thrown != "" || (hollow && right), right && thrown == "", seen);
        Row(new { kind = "tettol", verdict, within, g.Id, g.Class, ground = g.Kind, status = op.Status.ToString(), refusal = op.SurfaceToleranceRefusal ?? "", why, near, toGround = out1, fromGround = out2, tets = op.Result?.Tets.Count ?? 0, ms = Math.Round(ms), inTris = input.TriangleCount });
    }

    // ---------------------------------------------------------------- damaged ground

    static void DamagedGround(Ground g)
    {
        var good = g.Mesh; var box = good.GetBounds(); double z = g.Height(0, 0), diag = box.DiagonalLength;
        var tool = BoxMesh(BoxPts(-8, -8, z - 5, 8, 8, box.Max.z + 5));
        var bo = new ExactMeshBoolean(good, tool, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
        if (!bo.Compute() || Clean(bo.Result) != "") { Row(new { kind = "damaged-skipped", g.Id, ground = g.Kind, status = bo.Status.ToString() }); return; }
        foreach (string damage in new[] { "flipped", "doubled", "hole" }) {
            var rng = new SplitMix(900 + (ulong)g.Id); var m = new DMesh3(good); var tris = m.TriangleIndices().ToArray(); double limit = 1e-6 * diag;
            if (damage == "flipped") foreach (int t in tris) { if (rng.Next() < 0.05) m.ReverseTriOrientation(t); }
            if (damage == "doubled") {
                var soup = new DMesh3(); foreach (int v in m.VertexIndices()) soup.AppendVertex(m.GetVertex(v));
                var pick = new HashSet<int>(); while (pick.Count < 20) pick.Add(tris[(int)(rng.Next() * tris.Length)]);
                foreach (int t in tris) soup.AppendTriangle(m.GetTriangle(t));
                // (a third triangle on an edge is refused by DMesh3, so a doubled triangle gets its own vertices)
                foreach (int t in pick) { var q = m.GetTriangle(t); soup.AppendTriangle(soup.AppendVertex(m.GetVertex(q.a)), soup.AppendVertex(m.GetVertex(q.b)), soup.AppendVertex(m.GetVertex(q.c))); }
                m = soup;
            }
            if (damage == "hole") {
                var patch = tris.Where(t => m.GetTriNormal(t).z > 0.2 && m.GetTriCentroid(t).xy.Distance(new Vector2d(18, 3)) < 3).ToArray();
                if (patch.Length == 0) { Row(new { kind = "damaged-skipped", g.Id, ground = g.Kind, damage }); continue; }
                var zs = patch.SelectMany(t => { var q = m.GetTriangle(t); return new[] { m.GetVertex(q.a).z, m.GetVertex(q.b).z, m.GetVertex(q.c).z }; }).ToArray(); limit += zs.Max() - zs.Min() + 0.001;
                foreach (int t in patch) m.RemoveTriangle(t);
            }
            foreach (string way in new[] { "pipeline", "repair" }) {
                var want = way == "pipeline" ? bo.Result : good; var wantTree = new DistanceOracle(want, 2);
                DMesh3 result = null; string status, how = ""; var sw = Stopwatch.StartNew(); bool ok = false; string thrown = "";
                try {
                    if (way == "pipeline") {
                        var op = new SolidBooleanPipeline(new DMesh3(m), tool, ExactMeshBoolean.Operations.Difference) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, Cancellation = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(300)).Token };
                        ok = op.Compute(); status = op.Status.ToString(); result = op.Result; how = string.Join(",", op.Report.RepairedInputs.Select(r => r.Method));
                    } else {
                        var op = new MeshRobustRepair(new DMesh3(m)) { CancelF = () => sw.Elapsed.TotalSeconds > 300 }; ok = op.Apply(); status = op.ResultReason; result = op.Mesh; how = op.ResultPath.ToString();
                    }
                } catch (Exception e) { status = thrown = e.GetType().Name + ": " + e.Message; }
                double ms = sw.Elapsed.TotalMilliseconds, a = double.NaN, b = double.NaN;
                string Why(DMesh3 r, bool measure)
                {
                    if (r == null || r.TriangleCount == 0) return "empty";
                    string c = Clean(r); if (c != "") return c;
                    double x = wantTree.Largest(r, 0.5).max, y = new DistanceOracle(r, 2).Largest(want, 0.5).max; if (measure) { a = x; b = y; }
                    return Math.Max(x, y) <= limit ? "" : "shape off";
                }
                string why = ok ? Why(result, true) : ""; bool right = ok && why == "", seen = right && Why(Moved(result, new Vector3d(limit + 0.1, 0, 0)), false) != "" && Why(Moved(result, new Vector3d(0, 0, -limit - 0.1)), false) != "" && Why(new DMesh3(), false) != "";
                Row(new { kind = "damaged", verdict = Verdict("damaged-" + way, ok || thrown != "", right && thrown == "", seen), g.Id, g.Class, ground = g.Kind, damage, way, status, how, why, limit, toWant = a, fromWant = b, ms = Math.Round(ms), inTris = m.TriangleCount });
            }
        }
    }
}

// Probe 3 of #3204: is the machine in the ground? Every collision query of the library against the exact clearance of ClearanceOracle.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using LigniteDesktop;

static partial class Program
{
    /// <summary> five closed parts, about 20 m: two crawlers, a body, a boom that points down, a wheel at its tip; the coordinates are multiples of 2^-20 m </summary>
    static DMesh3 Machine(double heading)
    {
        var m = new DMesh3();
        void Add(DMesh3 part, Func<Vector3d, Vector3d> f) { var map = new Dictionary<int, int>(); foreach (int v in part.VertexIndices()) map[v] = m.AppendVertex(Snap(Rot(f(part.GetVertex(v)), heading))); foreach (int t in part.TriangleIndices()) { var x = part.GetTriangle(t); m.AppendTriangle(map[x.a], map[x.b], map[x.c]); } }
        Add(BoxMesh(BoxPts(-5, -4, 0, 5, -2, 1.5)), p => p); Add(BoxMesh(BoxPts(-5, 2, 0, 5, 4, 1.5)), p => p);
        Add(BoxMesh(BoxPts(-4, -2.5, 1.75, 4, 2.5, 5)), p => p);
        double c = Math.Cos(0.12), s = Math.Sin(0.12);
        Add(BoxMesh(BoxPts(0, -0.5, -0.5, 11, 0.5, 0.5)), p => new Vector3d(4.25 + c * p.x + s * p.z, p.y, 4 - s * p.x + c * p.z));
        Add(Wheel(0).Mesh, p => new Vector3d(17 + 0.35 * p.x, p.y * 0.5, 0.25 + 0.35 * p.z));
        return m;
    }
    static Vector3d Snap(Vector3d p) => new Vector3d(Math.Round(p.x * 1048576) / 1048576, Math.Round(p.y * 1048576) / 1048576, Math.Round(p.z * 1048576) / 1048576);

    sealed class Tally { public int Asked, Contacts, Missed, False; public string First = ""; }

    static void Ask(Dictionary<string, Tally> tally, string query, bool got, bool want, string where)
    {
        if (!tally.TryGetValue(query, out var t)) tally[query] = t = new Tally();
        ++t.Asked; if (want) ++t.Contacts; if (want && !got) ++t.Missed; if (!want && got) ++t.False;
        if (want != got && t.First == "") t.First = where + (want ? " missed" : " false contact");
    }

    static void AskAll(Dictionary<string, Tally> tally, DMesh3 machine, DMesh3 ground, DMeshAABBTree3 gt, bool want, string where)
    {
        var mt = new DMeshAABBTree3(machine, true);
        Ask(tally, "tree.Test(mesh)", gt.TestIntersection(machine), want, where);
        Ask(tally, "tree.Test(tree)", gt.TestIntersection(mt), want, where);
        Ask(tally, "tree.Test(tree) swapped", mt.TestIntersection(gt), want, where);
        // (FindNearestTriangles works in doubles: whether it says exactly 0 is not asked, only its error, see worstDist)
        var all = gt.FindAllIntersections(mt); Ask(tally, "FindAll", all.Points.Count + all.Segments.Count > 0, want, where);
    }

    static void CollisionBlock(DgmTileStore s, int id, Block b, double e0 = 0, double n0 = 0)
    {
        var ground = Moved(Terrain(s, b, 40, 1), new Vector3d(e0, n0, 0)); var gt = new DMeshAABBTree3(ground, true);
        var tally = new Dictionary<string, Tally>(); var planted = new Dictionary<string, Tally>(); int plantedTimes = 0, plantedSeen = 0; var rng = new SplitMix((ulong)(100 + id));
        double worstDist = 0, sweepMs = 0, sweepExactMs = 0, testMs = 0; int sweeps = 0, sweepWrong = 0, lateEstimate = 0; string firstSweep = ""; double earliest = 0;
        for (int spot = 0; spot < 3; ++spot) foreach (double heading in new[] { 0.0, 36.86989764584402 }) {
            double x = Math.Round((rng.Next() * 2 - 1) * 12), y = Math.Round((rng.Next() * 2 - 1) * 12); if (spot == 2) { x += 0.5; y += 0.25; }
            var up = Moved(Machine(heading), new Vector3d(x + e0, y + n0, ground.GetBounds().Max.z + 8)); up = Quantised(up);
            if (!ClearanceOracle.Smallest(up, ground, 2, false, out Frac high)) throw new InvalidOperationException("no line meets both");
            // the contact height as the library sees it: move down by the clearance, then try the neighbourhood; each position is judged by its own exact clearance
            double down = high.Nearest(); var at = Moved(up, new Vector3d(0, 0, -down)); double ulp = Math.BitIncrement(Math.Abs(at.GetBounds().Max.z)) - Math.Abs(at.GetBounds().Max.z);
            var steps = new List<double> { 0 }; for (int k = 1; k <= 3; ++k) { steps.Add(k * ulp); steps.Add(-k * ulp); } foreach (double d in new[] { 1e-9, 1e-6, 1e-3 }) { steps.Add(d); steps.Add(-d); }
            foreach (double step in steps) {
                var m = Moved(at, new Vector3d(0, 0, step));
                if (!ClearanceOracle.Smallest(m, ground, 2, false, out Frac c)) throw new InvalidOperationException("no line meets both");
                var sw = Stopwatch.StartNew(); gt.TestIntersection(m); testMs = Math.Max(testMs, sw.Elapsed.TotalMilliseconds);
                // planted: a query that is asked 1 mm too high must miss contacts, one asked 1 mm too low must see false ones
                Ask(planted, "1 mm too high", gt.TestIntersection(Moved(m, new Vector3d(0, 0, 0.001))), c.Sign <= 0, ""); Ask(planted, "1 mm too low", gt.TestIntersection(Moved(m, new Vector3d(0, 0, -0.001))), c.Sign <= 0, "");
                AskAll(tally, m, ground, gt, c.Sign <= 0, $"spot {spot} heading {heading:F0} step {step:E1} clearance {c.Nearest():E2}");
            }
            // distance from 0.1 m and 3 m above
            foreach (double h in new[] { 0.1, 3.0 }) {
                var m = Moved(at, new Vector3d(0, 0, h)); double want = ClearanceOracle.Distance(m, ground); gt.FindNearestTriangles(new DMeshAABBTree3(m, true), null, out double got); worstDist = Math.Max(worstDist, Math.Abs(got - want));
            }
            // a drop by 4 m from 1.7 m above the contact, and a drive by 8 m along x from 0.3 m above it
            foreach (int axis in new[] { 2, 0 }) {
                var start = Quantised(Moved(at, new Vector3d(0, 0, axis == 2 ? 1.7 : 0.3))); double len = axis == 2 ? 4 : 8; var dir = axis == 2 ? new Vector3d(0, 0, -4) : new Vector3d(8, 0, 0);
                // along +x the clearance is ground - mover: mirror both, so that the mover comes from above in the oracle's sense
                bool any = axis == 2 ? ClearanceOracle.Smallest(start, ground, 2, true, out Frac gap) : ClearanceOracle.Smallest(MirrorX(start), MirrorX(ground), 0, true, out gap);
                var end = new Vector3d[start.MaxVertexID]; foreach (int v in start.VertexIndices()) end[v] = start.GetVertex(v) + dir; var stay = new Vector3d[ground.MaxVertexID]; foreach (int v in ground.VertexIndices()) stay[v] = ground.GetVertex(v);
                bool hit = any && gap.CompareTo(len) <= 0; double t = hit ? (gap / len).Nearest() : double.PositiveInfinity; ++sweeps;
                var ex = new MeshSweepCollision(start, end, ground, stay) { ExactCertification = true }; var sw = Stopwatch.StartNew(); var st = ex.Compute(); sweepExactMs = Math.Max(sweepExactMs, sw.Elapsed.TotalMilliseconds);
                bool okx = hit ? st == MeshSweepStatus.Collision && ex.ExactEarliestTimeOfImpact.ToDoubleNearest() == t : st == MeshSweepStatus.NoCollision;
                if (!okx) { ++sweepWrong; if (firstSweep == "") firstSweep = $"spot {spot} heading {heading:F0} axis {"xyz"[axis]}: {st} {ex.ExactEarliestTimeOfImpact.ToDoubleNearest():R}, oracle {t:R}"; }
                // planted: the same move, 0.1 % longer and shorter, must give another time
                if (hit) foreach (double off in new[] { 0.001, -0.001 }) { ++plantedTimes; var p = new MeshSweepCollision(start, start.VertexIndices().Select(v => start.GetVertex(v) + dir * (1 + off)).ToArray(), ground, stay) { ExactCertification = true }; p.Compute(); if (p.ExactEarliestTimeOfImpact.ToDoubleNearest() != t) ++plantedSeen; }
                var co = new MeshSweepCollision(start, end, ground, stay); sw.Restart(); var sc = co.Compute(); sweepMs = Math.Max(sweepMs, sw.Elapsed.TotalMilliseconds);
                if (hit && !(co.EarliestTimeOfImpact <= t)) ++lateEstimate; if (hit) earliest = Math.Max(earliest, t - co.EarliestTimeOfImpact);
            }
        }
        bool seen = planted["1 mm too high"].Missed > 0 && planted["1 mm too low"].False > 0;
        foreach (var kv in tally) Row(new { kind = "collision", verdict = Verdict("collision " + kv.Key, true, kv.Value.Missed + kv.Value.False == 0 && kv.Value.Contacts > 0 && kv.Value.Contacts < kv.Value.Asked, seen), id, b.Class, utm = e0 != 0, query = kv.Key, kv.Value.Asked, kv.Value.Contacts, kv.Value.Missed, falseContact = kv.Value.False, first = kv.Value.First });
        Row(new { kind = "collision-sweep", verdict = Verdict("collision-sweep", true, sweepWrong == 0 && lateEstimate == 0 && worstDist < 1e-8, plantedTimes > 0 && plantedSeen == plantedTimes), plantedTimes, plantedSeen, id, b.Class, utm = e0 != 0, sweeps, wrongExact = sweepWrong, first = firstSweep, lateEstimate, largestEarly = earliest, exactMs = Math.Round(sweepExactMs), ms = Math.Round(sweepMs), testMs = Math.Round(testMs, 2), distanceError = worstDist });
    }
    static DMesh3 Quantised(DMesh3 m) { foreach (int v in m.VertexIndices()) m.SetVertex(v, Snap(m.GetVertex(v))); return m; }
    static DMesh3 MirrorX(DMesh3 m) { var c = new DMesh3(m); foreach (int v in c.VertexIndices()) { var p = c.GetVertex(v); c.SetVertex(v, new Vector3d(-p.x, p.y, p.z)); } return c; }

    static void CollisionCanaries()
    {
        // a 2 m box over a plate with its top at z = 0.1 (not a dyadic number)
        var plate = BoxMesh(BoxPts(-5, -5, -1, 5, 5, 0.1)); var gt = new DMeshAABBTree3(plate, true);
        DMesh3 Box(double z) => BoxMesh(BoxPts(-1, -1, z, 1, 1, z + 2));
        foreach (var (z, want) in new[] { (0.1, 0), (Math.BitIncrement(0.1), 1), (Math.BitDecrement(0.1), -1) }) {
            ClearanceOracle.Smallest(Box(z), plate, 2, false, out Frac c); var tally = new Dictionary<string, Tally>(); AskAll(tally, Box(z), plate, gt, c.Sign <= 0, "");
            Expect("collision-plate", c.Sign == want && tally.Values.All(t => t.Missed + t.False == 0), new { want, got = c.Sign, wrong = string.Join(", ", tally.Where(t => t.Value.Missed + t.Value.False > 0).Select(t => t.Key)) });
        }
        // a corner of the ground under a wall of the box that leans by 2^-30 m, so it is seen almost edge-on, does not hide the higher block beside it (this oracle once missed that)
        var two = BoxMesh(BoxPts(1, 0, -1, 3, 3, 0.125)); MeshEditor.Append(two, BoxMesh(BoxPts(-0.5, -0.5, -1, 0.5, 0.5, 0.75)));
        var lean = Box(2); foreach (int v in new[] { 5, 6 }) lean.SetVertex(v, lean.GetVertex(v) + new Vector3d(Math.ScaleB(1, -30), 0, 0));
        foreach (bool ahead in new[] { false, true }) { bool any = ClearanceOracle.Smallest(lean, two, 2, ahead, out Frac w); Expect("collision-corner-under-wall", any && w.Nearest() == 1.25, new { clearance = any ? w.Nearest() : double.NaN }); }
        // the reviewer's case: a corner just outside a triangle that is seen almost edge-on must not end the search (the answer is 5; the second version of this oracle found nothing)
        foreach (double e in new[] { 1.2e-6, 2e-6, 4e-6, 1e-4 }) foreach (bool x in new[] { false, true }) {
            DMesh3 Soup(params Vector3d[] p) { var m = new DMesh3(); foreach (var q in p) m.AppendVertex(x ? new Vector3d(q.z, q.x, q.y) : q); for (int i = 0; i < p.Length; i += 3) m.AppendTriangle(i, i + 1, i + 2); return m; }
            double k = e / 4, off = 9e-8 / 4; var floor = Soup(new(-9, -9, 0), new(9, -9, 0), new(0, 9, 0), new(-1, -1, 0), new(1, 1, 0), new(k, -k, -60)); var mover = Soup(new(-off, off, 5), new(-1, 0.5, 5), new(-0.5, 1, 5));
            bool any = ClearanceOracle.Smallest(mover, floor, x ? 0 : 2, false, out Frac w); Expect("collision-corner-beside-edge-on" + (x ? "-x" : ""), any && w.Nearest() == 5, new { e, clearance = any ? w.Nearest() : double.NaN });
        }
        // against the version that uses fractions only and leaves nothing out: small random soups with corners that repeat, triangles seen edge-on or almost, both axes, with and without "ahead only"
        var rs = new SplitMix(41); int compared = 0, differ = 0, hits = 0;
        for (int n = 0; n < 1500; ++n) {
            DMesh3 Random(double z) { var m = new DMesh3(); for (int i = 0; i < 12; ++i) { double C(int q) { double v = (int)(rs.Next() * q) - q / 2; double r = rs.Next(); return r < 0.5 ? v : r < 0.75 ? v + (rs.Next() - 0.5) * Math.Pow(10, -1 - 12 * rs.Next()) : v + rs.Next(); } var p = new Vector3d(C(4), C(4), C(4)); if (n % 2 == 1) m.AppendVertex(new Vector3d(p.z + z, p.x, p.y)); else m.AppendVertex(new Vector3d(p.x, p.y, p.z + z)); } for (int i = 0; i < 12; i += 3) m.AppendTriangle(i, i + 1, i + 2); return m; }
            var g = Random(0); var mv = Random(n % 3 == 0 ? 1 : 6); bool ahead = n % 4 < 2; int axis = n % 2 == 1 ? 0 : 2;
            bool a = ClearanceOracle.Smallest(mv, g, axis, ahead, out Frac fa), q0 = ClearanceOracle.SmallestSlow(mv, g, axis, ahead, out Frac fq); ++compared; if (q0) ++hits; if (a != q0 || (a && fa.CompareTo(fq) != 0)) ++differ;
        }
        Expect("clearance-against-fractions-only", differ == 0 && hits > compared / 2, new { compared, hits, differ });
        // the oracle sees one raised corner
        var up = new DMesh3(plate); up.SetVertex(6, new Vector3d(5, 5, Math.BitIncrement(0.1))); ClearanceOracle.Smallest(Box(0.1), up, 2, false, out Frac r); Expect("collision-raised-corner-is-seen", r.Sign < 0, new { clearance = r.Nearest() });
        // a drop with a known time: from 0.1 + 1 to 0.1 - 3
        var start = Box(1.1); var end = new Vector3d[8]; for (int v = 0; v < 8; ++v) end[v] = start.GetVertex(v) - new Vector3d(0, 0, 4); var stay = Enumerable.Range(0, 8).Select(plate.GetVertex).ToArray();
        var sc = new MeshSweepCollision(start, end, plate, stay) { ExactCertification = true }; sc.Compute(); Expect("collision-drop", Math.Abs(sc.ExactEarliestTimeOfImpact.ToDoubleNearest() - 0.25) < 1e-15, new { t = sc.ExactEarliestTimeOfImpact.ToDoubleNearest() });
        Expect("distance", Math.Abs(ClearanceOracle.Distance(Box(3.1), plate) - 3) < 1e-15, "");
    }

    // ---------------------------------------------------------------- probe 1b: cuts on top of cuts

    static void ChainBlock(DgmTileStore s, int id, Block b)
    {
        foreach (var tool in new[] { Blade(0), UBlade(0) }) {
            var ground = Terrain(s, b, 32, 1); var state = ground; var hulls = new List<Vector3d[]>(); double drift = 0;
            Vector3d At(double x, double y, double d) => new Vector3d(x, y, H(s, b.X + x, b.Y + y) - d);
            var passes = new List<(string, List<Vector3d>)>();
            for (int k = 0; k < 7; ++k) { int lane = k == 3 ? 0 : k < 3 ? k : k - 4; double depth = k < 4 ? 0.5 : 0.8; passes.Add((k == 3 ? "repeat" : k < 3 ? "layer1" : "layer2", Enumerable.Range(-12, 25).Select(i => At(i, (lane - 1) * 8, depth)).ToList())); }
            foreach (var (name, path) in passes) {
                double before = Vol(state); hulls.AddRange(SweepHulls(tool, path));
                var cycle = new ExactMeshSweptVolume(tool.Mesh, path).BuildExactSweepCycle(out _, out string err);
                var bo = new ExactMeshBoolean(state, cycle, ExactMeshBoolean.Operations.Difference) { SafeRounding = true }; var sw = Stopwatch.StartNew(); bool ok = bo.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
                if (!ok) { Row(new { kind = "chain", verdict = Verdict("chain", false, false, false), id, cls = b.Class, tool = tool.Name, name, status = bo.Status.ToString(), err }); break; }
                var was = state; state = bo.Result; drift += bo.Rounding?.MaxDrift ?? 0; double tol = Math.Min(RoundingTol, Math.Max(1e-6, 2 * drift)); var o = ColumnOracle.Check(state, ground, hulls, true, 250, 7, tol);
                // planted: the result against tools 1 cm higher and lower, and the state before this cut (a repeated cut changes nothing, so there the untouched ground)
                bool seen = new[] { 0.01, -0.01 }.All(h => ColumnOracle.Check(state, ground, hulls.Select(q => q.Select(p => p + new Vector3d(0, 0, h)).ToArray()).ToList(), true, 250, 7, tol).Bad > 0) && ColumnOracle.Check(name == "repeat" ? ground : was, ground, hulls, true, 250, 7, tol).Bad > 0;
                Row(new { kind = "chain", verdict = Verdict("chain", true, Clean(state) == "" && o.Right, seen), meanLen = o.ColumnVolume, id, cls = b.Class, tool = tool.Name, name, status = bo.Status.ToString(), ms = Math.Round(ms), tris = state.TriangleCount, clean = Clean(state), bo.RoundingClean, drift, tol, bad = o.Bad, worst = o.WorstM, unbalanced = o.Unbalanced, at = o.Bad > 0 ? o.WorstAt : "", removed = before - Vol(state) });
            }
        }
    }
}

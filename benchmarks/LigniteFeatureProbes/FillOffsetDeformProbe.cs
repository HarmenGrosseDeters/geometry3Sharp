// Hole filling, round offset and deformation on real terrain (#3204), each against own checks: the surface that was cut away, distances to every triangle near a point, and motions with a known answer.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    // ---------------------------------------------------------------- hole fill

    static (Vector3d, Vector3d, Vector3d) Key(DMesh3 m, int t) { var v = m.GetTriangle(t); Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b), c = m.GetVertex(v.c); int F(Vector3d p, Vector3d q) => p.x != q.x ? p.x.CompareTo(q.x) : p.y != q.y ? p.y.CompareTo(q.y) : p.z.CompareTo(q.z); while (F(a, b) > 0 || F(a, c) > 0) (a, b, c) = (b, c, a); return (a, b, c); }

    /// <summary> the triangles whose corners are not in the set: a triangle that both meshes have needs no distance, it is 0 </summary>
    static DMesh3 Without(DMesh3 m, HashSet<(Vector3d, Vector3d, Vector3d)> known) { var r = new DMesh3(); foreach (int t in m.TriangleIndices()) if (!known.Contains(Key(m, t))) { var v = m.GetTriangle(t); r.AppendTriangle(r.AppendVertex(m.GetVertex(v.a)), r.AppendVertex(m.GetVertex(v.b)), r.AppendVertex(m.GetVertex(v.c))); } return r; }

    static void HoleGround(Ground g)
    {
        var m = g.Mesh; var surface = m.TriangleIndices().Where(t => { var v = m.GetTriangle(t); return m.GetTriNormal(t).z > 0 && new[] { v.a, v.b, v.c }.All(i => { var p = m.GetVertex(i); return Math.Abs(p.x) < 31 && Math.Abs(p.y) < 31 && Math.Abs(g.Height(p.x, p.y) - p.z) < 1e-6 && p.x == Math.Round(p.x) && p.y == Math.Round(p.y); }); }).ToArray();
        // three holes of radius 4 m: around the steepest face, over the thinnest cover of the hollow, and somewhere
        var rng = new SplitMix((ulong)(700 + g.Id)); var steep = surface.Where(t => m.GetTriCentroid(t).xy.Length < 24).OrderBy(t => m.GetTriNormal(t).z).First();
        foreach (var (name, at) in new[] { ("steepest", m.GetTriCentroid(steep).xy), ("thin cover", new Vector2d(-14.5, 6.5)), ("anywhere", new Vector2d(40 * rng.Next() - 20, 40 * rng.Next() - 20)) }) {
            var gone = surface.Where(t => (m.GetTriCentroid(t).xy - at).Length < 4).ToArray(); if (gone.Length < 10) { Row(new { kind = "hole-skipped", g.Id, ground = g.Kind, name, why = "surface missing there" }); continue; }
            double lo = gone.Min(t => m.GetTriBounds(t).Min.z), hi = gone.Max(t => m.GetTriBounds(t).Max.z); var open = new DMesh3(m); foreach (int t in gone) open.RemoveTriangle(t); open = new DMesh3(open, true);
            var loops = new MeshBoundaryLoops(open); if (loops.Count != 1 || Shells(open).shells != Shells(m).shells) { Row(new { kind = "hole-skipped", g.Id, ground = g.Kind, name, why = "not one hole" }); continue; }
            var da = new DistanceOracle(m, 2); var kept = open.TriangleIndices().Select(t => Key(open, t)).ToHashSet(); var all = m.TriangleIndices().Select(t => Key(m, t)).ToHashSet(); double limit = Math.Max(0.5, hi - lo);
            foreach (string how in new[] { "liepa", "biharmonic", "smoothed", "smoothed inside", "refine and fair" }) {
                var r = new DMesh3(open); var loop = new MeshBoundaryLoops(r).Loops[0]; bool ok; string note = ""; int[] fill; var sw = Stopwatch.StartNew();
                if (how == "liepa") { var f = new LiepaHoleFill(r, loop); ok = f.Apply(); note = f.FailureReason; fill = f.FillTriangles; }
                else if (how == "biharmonic") { var f = new BiharmonicHoleFill(r, loop); ok = f.Apply(); note = f.FailureReason; fill = f.FillTriangles; }
                else { var f = new SmoothedHoleFill(r, loop) { TargetEdgeLength = 1, ConstrainToHoleInterior = how != "smoothed", RefineAndFair = how == "refine and fair" }; ok = f.Apply(); fill = f.FillTriangles; note = (f.ConstrainedFallbackUsed ? "fallback " : "") + (f.VolumeGuardRetried ? "volume guard " : "") + (f.RefinedAndFaired ? "faired" : ""); }
                double ms = sw.Elapsed.TotalMilliseconds;
                // right: clean; every triangle outside the hole as it was (the unconstrained fill may change a ring around it); the fill no farther from the surface that was there than the heights in the hole differ (at least 0.5 m)
                bool Right(DMesh3 x, out string why, out double far) { far = double.PositiveInfinity; why = Clean(x); if (why == "" && !x.IsClosed()) why = "open"; if (why == "" && how != "smoothed") { var now = x.TriangleIndices().Select(t => Key(x, t)).ToHashSet(); if (!kept.IsSubsetOf(now)) why = "outside changed"; } if (why != "") return false; DMesh3 more = Without(x, all), less = Without(m, x.TriangleIndices().Select(t => Key(x, t)).ToHashSet()); far = Math.Max(more.TriangleCount == 0 ? 0 : da.Largest(more, 0.4).max, less.TriangleCount == 0 ? 0 : new DistanceOracle(x, 2).Largest(less, 0.4).max); if (far > limit) why = "far"; return why == ""; }
                if (!ok) { Row(new { kind = "hole", verdict = Verdict("hole " + how, false, false, false), g.Id, g.Class, ground = g.Kind, name, how, note, loop = loop.VertexCount }); continue; }
                bool right = Right(r, out string why, out double far); double mean = fill == null || fill.Length == 0 ? double.NaN : fill.Where(r.IsTriangle).Average(t => da.Distance(r.GetTriCentroid(t)));
                var plants = new List<DMesh3> { open }; var inside = fill.Where(r.IsTriangle).First(); var c1 = new DMesh3(r); c1.PokeTriangle(inside, out DMesh3.PokeTriangleInfo pk); c1.SetVertex(pk.new_vid, c1.GetVertex(pk.new_vid) + new Vector3d(0, 0, 3 * limit + 20)); plants.Add(c1); var c2 = new DMesh3(r); c2.RemoveTriangle(inside); plants.Add(c2);
                if (how != "smoothed") { var c3 = new DMesh3(r); int far0 = c3.VertexIndices().First(v => (c3.GetVertex(v).xy - at).Length > 12 && c3.GetVertex(v).x < 30); c3.SetVertex(far0, c3.GetVertex(far0) + new Vector3d(0, 0, 1e-6)); plants.Add(c3); }
                Row(new { kind = "hole", verdict = Verdict("hole " + how, true, right, plants.All(p => !Right(p, out _, out _))), why, g.Id, g.Class, ground = g.Kind, name, how, note, loop = loop.VertexCount, relief = Math.Round(hi - lo, 2), farthest = far, mean, volume = Vol(r) - Vol(m), ms = Math.Round(ms), fill = fill.Length });
            }
        }
    }

    // ---------------------------------------------------------------- round offset

    /// <summary> points with a forced answer for the round offset: inside exactly where the signed distance is below d. Undecided within tol of it </summary>
    static OffsetJudge.Outcome JudgeRound(DMesh3 solid, DistanceOracle dist, DMesh3 result, double d, double tol, int samples, ulong seed)
    {
        var o = new OffsetJudge.Outcome(); var rng = new SplitMix(seed); var st = solid.TriangleIndices().ToArray(); var rt = result.TriangleIndices().ToArray(); var pts = new List<Vector3d>(); double a = Math.Abs(d); double[] level = { 0.3, 0.8, 0.9, 1.1, 1.2, 1.5, 2 }; var box = solid.GetBounds(); box.Expand(3 * a); if (rt.Length > 0) box.Contain(result.GetBounds());
        for (int i = 0; i < samples; ++i) {
            if (i % 5 == 4) { pts.Add(new Vector3d(box.Min.x + rng.Next() * box.Width, box.Min.y + rng.Next() * box.Height, box.Min.z + rng.Next() * box.Depth)); continue; }
            bool onResult = i % 5 == 3 && rt.Length > 0; var m = onResult ? result : solid; int t = onResult ? rt[(int)(rng.Next() * rt.Length)] : st[(int)(rng.Next() * st.Length)]; double u = rng.Next(), v = rng.Next(); if (u + v > 1) { u = 1 - u; v = 1 - v; } var q = m.GetTriangle(t);
            pts.Add(m.GetVertex(q.a) * (1 - u - v) + m.GetVertex(q.b) * u + m.GetVertex(q.c) * v + m.GetTriNormal(t) * (onResult ? (rng.Next() < 0.5 ? 2 : -2) * tol : Math.Sign(d) * a * level[(int)(rng.Next() * level.Length)]));
        }
        var ins = new ColumnOracle.Inside(solid); var inr = new ColumnOracle.Inside(result); var ans = new int[pts.Count];
        Parallel.For(0, pts.Count, i => { double x = dist.Distance(pts[i]); if (ins.At(pts[i], out bool b1)) x = -x; bool r = inr.At(pts[i], out bool b2); if (!b1 || !b2) System.Threading.Interlocked.Increment(ref o.Open); ans[i] = Math.Abs(x - d) <= tol ? 0 : x < d ? (r ? 1 : 2) : (r ? 4 : 3); });
        foreach (int v in ans) { if (v == 0) ++o.Undecided; else if (v < 3) { ++o.MustIn; if (v == 2) ++o.MissingIn; } else { ++o.MustOut; if (v == 4) ++o.ExtraOut; } }
        return o;
    }

    static void RoundOffsetGround(Ground g)
    {
        var dist = new DistanceOracle(g.Mesh, 2);
        foreach (double d in new[] { 1.0, -1.0 }) {
            var op = new MeshOffset(g.Mesh, d); var sw = Stopwatch.StartNew(); bool ok = op.Compute() && op.ResultStatus == MeshOffset.Status.Success; double ms = sw.Elapsed.TotalMilliseconds, tol = Math.Min(0.15, op.BandDeviation) + 1e-6;
            var o = ok ? JudgeRound(g.Mesh, dist, op.Result, d, tol, 20000, 4) : null; string clean = ok ? Clean(op.Result) : "";
            bool seen = ok && !JudgeRound(g.Mesh, dist, op.Result, 1.25 * d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, op.Result, 0.75 * d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, new DMesh3(), d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, g.Mesh, d, tol, 20000, 4).Right;
            Row(new { kind = "round-offset", verdict = Verdict("round offset", ok, ok && o.Right && clean == "", seen && o.Decides), g.Id, g.Class, ground = g.Kind, d, status = op.ResultStatus.ToString(), ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean, judge = o?.ToString() ?? "", undecidedShare = o?.UndecidedShare, op.BandCertified, op.BandDeviation, op.SelfIntersectionFree, cell = op.UsedCellSize, shells = ok ? Shells(op.Result).ToString() : "" });
        }
    }

    // ---------------------------------------------------------------- deformation

    /// <summary>
    /// The as-rigid-as-possible energy of a pose (Sorkine and Alexa 2007: every vertex with its edges, cotangent weights, negative sums set to 0 as the class documents), and how much of it an own
    /// minimisation still removes from that pose: rounds of best rotations (Horn 1987) and Gauss-Seidel steps. Near 0 for a pose that is a minimum.
    /// </summary>
    static (double energy, double removed) RigidEnergy(DMesh3 rest, DMesh3 pose, int[] free, int rounds)
    {
        var w = new double[rest.MaxEdgeID]; foreach (int t in rest.TriangleIndices()) { var v = rest.GetTriangle(t); for (int i = 0; i < 3; ++i) { int a = v[i], b = v[(i + 1) % 3], c = v[(i + 2) % 3]; Vector3d p = rest.GetVertex(b) - rest.GetVertex(a), q = rest.GetVertex(c) - rest.GetVertex(a); w[rest.FindEdge(b, c)] += 0.5 * p.Dot(q) / p.Cross(q).Length; } }
        for (int e = 0; e < w.Length; ++e) w[e] = Math.Max(0, w[e]); var x = new Vector3d[rest.MaxVertexID]; foreach (int v in rest.VertexIndices()) x[v] = pose.GetVertex(v);
        var cells = free.Concat(free.SelectMany(v => rest.VtxVerticesItr(v))).Distinct().ToArray(); var rot = new Quaterniond[rest.MaxVertexID]; Array.Fill(rot, Quaterniond.Identity); var ring = cells.ToDictionary(v => v, v => rest.VtxVerticesItr(v).Select(u => (u, w: w[rest.FindEdge(v, u)], e: rest.GetVertex(v) - rest.GetVertex(u))).ToArray());
        void Turn(int v)
        {
            // the rotation that fits the edges best is the eigenvector of the largest eigenvalue of Horn's 4 x 4 matrix (1987)
            double xx = 0, xy = 0, xz = 0, yx = 0, yy = 0, yz = 0, zx = 0, zy = 0, zz = 0; foreach (var (u, wu, e) in ring[v]) { Vector3d d = wu * (x[v] - x[u]); xx += e.x * d.x; xy += e.x * d.y; xz += e.x * d.z; yx += e.y * d.x; yy += e.y * d.y; yz += e.y * d.z; zx += e.z * d.x; zy += e.z * d.y; zz += e.z * d.z; }
            var es = new SymmetricEigenSolver(4, 200); es.Solve(new[] { xx + yy + zz, yz - zy, zx - xz, xy - yx, yz - zy, xx - yy - zz, xy + yx, zx + xz, zx - xz, xy + yx, yy - xx - zz, yz + zy, xy - yx, zx + xz, yz + zy, zz - xx - yy }, SymmetricEigenSolver.SortType.Decreasing);
            var q = es.GetEigenvector(0); rot[v] = new Quaterniond(q[1], q[2], q[3], q[0]); rot[v].Normalize();
        }
        double Energy() { double s = 0; foreach (int v in cells) { Turn(v); foreach (var (u, wu, e) in ring[v]) s += wu * (x[v] - x[u] - rot[v] * e).LengthSquared; } return s; }
        double first = Energy(); for (int r = 0; r < rounds; ++r) { for (int k = 0; k < 5; ++k) foreach (int v in free) { Vector3d s = Vector3d.Zero; double sw = 0; foreach (var (u, wu, e) in ring[v]) { s += wu * (x[u] + 0.5 * (rot[v] * e + rot[u] * e)); sw += wu; } if (sw > 0) x[v] = s / sw; } foreach (int v in cells) Turn(v); }
        double last = Energy(); return (first, first > 0 ? 1 - last / first : 0);
    }

    static void DeformGround(Ground g)
    {
        var m = g.Mesh; Vector2d c = new Vector2d(3, -2); double R(int v) => (m.GetVertex(v).xy - c).Length; bool Top(int v) { var p = m.GetVertex(v); return Math.Abs(g.Height(p.x, p.y) - p.z) < 1e-6; }
        var near = m.VertexIndices().Where(v => R(v) < 12).ToArray(); var pushed = near.Where(v => R(v) < 3 && Top(v)).ToArray(); var stay = m.VertexIndices().Where(v => R(v) >= 12).ToArray(); if (pushed.Length < 5) { Row(new { kind = "deform-skipped", g.Id, ground = g.Kind }); return; }
        var rot = new Quaterniond(new Vector3d(0.3, 0.2, 1).Normalized, 30);
        foreach (string how in new[] { "arap", "biharmonic" }) foreach (string motion in new[] { "none", "rigid", "up 1 m", "down 1 m", "aside 1 m" }) {
            Vector3d move = motion == "up 1 m" ? new Vector3d(0, 0, 1) : motion == "down 1 m" ? new Vector3d(0, 0, -1) : motion == "aside 1 m" ? new Vector3d(0.8, 0.6, 0) : Vector3d.Zero; if (motion == "rigid" && how == "biharmonic") move = new Vector3d(3, -2, 5);        // (a biharmonic surface keeps shifts, not rotations)
            bool known = motion is "none" or "rigid"; Vector3d Rigid(Vector3d p) => motion == "none" ? p : how == "arap" ? rot * p + new Vector3d(3, -2, 5) : p + move;
            Dictionary<int, Vector3d> Handles(double f) { var h = new Dictionary<int, Vector3d>(); foreach (int v in stay) h[v] = known ? Rigid(m.GetVertex(v)) : m.GetVertex(v); foreach (int v in pushed) h[v] = known ? Rigid(m.GetVertex(v)) : m.GetVertex(v) + f * move; return h; }
            var sw = Stopwatch.StartNew(); DMesh3 r; string status, si = ""; bool ok; var hs = Handles(1);
            (DMesh3, string, string) Run(Dictionary<int, Vector3d> h) { if (how == "arap") { var a = new ArapMeshDeformer(m) { Options = { CheckSelfIntersections = true } }.Compute(h); return (a.Mesh, a.Status.ToString(), a.SelfIntersections.ToString()); } var b = new BiharmonicMeshDeformer(m).Compute(h); return (b.Mesh, b.Status.ToString(), ""); }
            (r, status, si) = Run(hs); double ms = sw.Elapsed.TotalMilliseconds; ok = r != null && status is "Success" or "MaxIterations";
            // right: the handles exactly where they were asked to be, everything finite, no vertex moved more than 1.5 times as far as the push; a motion with a known answer gives it within 1e-6 m; the biharmonic result of half the push is half the way
            DMesh3 half = ok && how == "biharmonic" && !known ? Run(Handles(0.5)).Item1 : null;
            bool Right(DMesh3 x, out string why, out double worst)
            {
                worst = 0; why = ""; foreach (var kv in hs) if (!(x.GetVertex(kv.Key) - kv.Value).Length.Equals(0.0)) { why = "handle"; worst = (x.GetVertex(kv.Key) - kv.Value).Length; if (worst > 1e-9) return false; why = ""; }
                foreach (int v in near) { var p = x.GetVertex(v); double e = known ? (p - Rigid(m.GetVertex(v))).Length : Math.Max((p - m.GetVertex(v)).Length - 1.5, half != null ? ((p - m.GetVertex(v)) - 2 * (half.GetVertex(v) - m.GetVertex(v))).Length : 0); if (!(e <= worst)) worst = e; } if (!(worst <= 1e-6)) why = "position"; return why == "";
            }
            if (!ok) { Row(new { kind = "deform", verdict = Verdict("deform " + how, false, false, false), g.Id, g.Class, ground = g.Kind, how, motion, status }); continue; }
            bool plantsOk = true; bool right = Right(r, out string w, out double far); string clean = Clean(r); if (how == "arap" && right && (si == "Clean") != (clean != "self-intersections") && clean is "" or "self-intersections" && (si == "Clean") != (clean == "")) { right = false; w = "verdict on crossings differs"; }
            double energy = double.NaN, removed = double.NaN; if (how == "arap" && !known) { var free1 = near.Where(v => !hs.ContainsKey(v)).ToArray(); (energy, removed) = RigidEnergy(m, r, free1, 40); var start = new DMesh3(m); foreach (var kv in hs) start.SetVertex(kv.Key, kv.Value); var bent = new DMesh3(r); foreach (int v in free1) bent.SetVertex(v, r.GetVertex(v) + 0.1 * (m.GetVertex(v) - r.GetVertex(v))); if (!(removed < 1e-3)) { right = false; w = "not a minimum"; } plantsOk = RigidEnergy(m, start, free1, 40).removed > 1e-3 && RigidEnergy(m, bent, free1, 40).removed > 1e-3; }
            DMesh3 P(int v, double z) { var x = new DMesh3(r); x.SetVertex(v, x.GetVertex(v) + new Vector3d(0, 0, z)); return x; } int free = near.First(v => !hs.ContainsKey(v)); bool seen = plantsOk && !Right(P(pushed[0], 1e-6), out _, out _) && !Right(P(free, 4), out _, out _) && !Right(P(free, -4), out _, out _) && (motion == "none" || !Right(m, out _, out _));
            Row(new { kind = "deform", verdict = Verdict("deform " + how, true, right, seen), why = w, g.Id, g.Class, ground = g.Kind, how, motion, status, reported = si, clean, worst = far, energy, removed, free = near.Length - pushed.Length, ms = Math.Round(ms) });
        }
    }

    static void RoundOffsetCanaries()
    {
        // two boxes at a distance d in every face are not a round offset at the corners; a box inset is a box
        var box = BoxMesh(BoxPts(0, 0, 0, 10, 8, 6)); var dist = new DistanceOracle(box, 2); var ins = BoxMesh(BoxPts(1, 1, 1, 9, 7, 5)); var mitred = BoxMesh(BoxPts(-1, -1, -1, 11, 9, 7));
        var a = JudgeRound(box, dist, ins, -1, 0.02, 8000, 1); var b = JudgeRound(box, dist, mitred, 1, 0.02, 8000, 1); Expect("round-inset-of-a-box", a.Right && a.Decides && !JudgeRound(box, dist, ins, -1.05, 0.02, 8000, 1).Right && !JudgeRound(box, dist, ins, -0.95, 0.02, 8000, 1).Right, a.ToString()); Expect("mitred-box-is-not-round", b.ExtraOut > 0 && b.MissingIn == 0, b.ToString());
    }
}

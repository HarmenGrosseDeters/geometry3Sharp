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
            var da = new DistanceOracle(m, 2); var kept = open.TriangleIndices().Select(t => Key(open, t)).ToHashSet(); var all = m.TriangleIndices().Select(t => Key(m, t)).ToHashSet(); var shells = Shells(m); 
            // the ring of every triangle around the hole: 1 touches the loop. The unconstrained fill remeshes twice, each time a region grown by 2 rings, and each remesh can change the ring next to it: 6 rings
            var ringOf = new Dictionary<(Vector3d, Vector3d, Vector3d), int>(); var front = loops.Loops[0].Vertices.ToHashSet(); for (int ring = 1; front.Count > 0; ++ring) { var grown = new HashSet<int>(); foreach (int v in front) foreach (int t in open.VtxTrianglesItr(v)) if (ringOf.TryAdd(Key(open, t), ring)) { var tv = open.GetTriangle(t); grown.Add(tv.a); grown.Add(tv.b); grown.Add(tv.c); } front = grown; }
            int Reach(DMesh3 x) { var now = x.TriangleIndices().Select(t => Key(x, t)).ToHashSet(); return kept.Where(k => !now.Contains(k)).Select(k => ringOf.GetValueOrDefault(k, int.MaxValue)).DefaultIfEmpty(0).Max(); }
            double limit = Math.Max(0.5, hi - lo);
            foreach (string how in new[] { "liepa", "biharmonic", "smoothed", "smoothed inside", "refine and fair" }) {
                var r = new DMesh3(open); var loop = new MeshBoundaryLoops(r).Loops[0]; bool ok; string note = ""; int[] fill; var sw = Stopwatch.StartNew();
                if (how == "liepa") { var f = new LiepaHoleFill(r, loop); ok = f.Apply(); note = f.FailureReason; fill = f.FillTriangles; }
                else if (how == "biharmonic") { var f = new BiharmonicHoleFill(r, loop); ok = f.Apply(); note = f.FailureReason; fill = f.FillTriangles; }
                else { var f = new SmoothedHoleFill(r, loop) { TargetEdgeLength = 1, ConstrainToHoleInterior = how != "smoothed", KeepSurroundings = false, RefineAndFair = how == "refine and fair" }; ok = f.Apply(); fill = f.FillTriangles; note = (f.ConstrainedFallbackUsed ? "fallback " : "") + (f.VolumeGuardRetried ? "volume guard " : "") + (f.RefinedAndFaired ? "faired" : ""); }
                double ms = sw.Elapsed.TotalMilliseconds;
                // right: clean; every triangle outside the hole as it was (the unconstrained fill may change 6 rings of triangles around it); the same shells; the fill no farther from the surface that was there than the heights in the hole differ (at least 0.5 m)
                bool Right(DMesh3 x, out string why, out double far) { far = double.PositiveInfinity; why = Clean(x); if (why == "" && !x.IsClosed()) why = "open"; if (why == "" && Shells(x) != shells) why = "shells"; if (why == "" && Reach(x) > (how == "smoothed" ? 6 : 0)) why = "outside changed"; if (why != "") return false; DMesh3 more = Without(x, all), less = Without(m, x.TriangleIndices().Select(t => Key(x, t)).ToHashSet()); far = Math.Max(more.TriangleCount == 0 ? 0 : da.Largest(more, 0.4).max, less.TriangleCount == 0 ? 0 : new DistanceOracle(x, 2).Largest(less, 0.4).max); if (far > limit) why = "far"; return why == ""; }
                if (!ok) { Row(new { kind = "hole", verdict = Verdict("hole " + how, false, false, false), g.Id, g.Class, ground = g.Kind, name, how, note, loop = loop.VertexCount }); continue; }
                bool right = Right(r, out string why, out double far); double mean = fill == null || fill.Length == 0 ? double.NaN : fill.Where(r.IsTriangle).Average(t => da.Distance(r.GetTriCentroid(t)));
                var plants = new List<DMesh3> { open }; var inside = fill.Where(r.IsTriangle).First(); var c1 = new DMesh3(r); c1.PokeTriangle(inside, out DMesh3.PokeTriangleInfo pk); c1.SetVertex(pk.new_vid, c1.GetVertex(pk.new_vid) + new Vector3d(0, 0, 3 * limit + 20)); plants.Add(c1); var c2 = new DMesh3(r); c2.RemoveTriangle(inside); plants.Add(c2);
                // a vertex moved by 1e-6 m where nothing may change (a mesh so coarse that 6 rings cover it has no such vertex for the unconstrained fill)
                int far0 = r.VertexIndices().Where(v => r.VtxTrianglesItr(v).All(t => ringOf.GetValueOrDefault(Key(r, t)) > (how == "smoothed" ? 6 : 0))).DefaultIfEmpty(-1).First(); if (far0 >= 0) { var c3 = new DMesh3(r); c3.SetVertex(far0, c3.GetVertex(far0) + new Vector3d(0, 0, 1e-6)); plants.Add(c3); }
                // a small closed box above the hole, within the distance that is allowed; and a vertex that is not a number
                var c4 = new DMesh3(r); MeshEditor.Append(c4, Moved(BoxMesh(BoxPts(-0.15, -0.15, -0.15, 0.15, 0.15, 0.15)), new Vector3d(at.x, at.y, m.GetTriCentroid(gone.OrderBy(t => (m.GetTriCentroid(t).xy - at).Length).First()).z + 0.6 * limit))); plants.Add(c4); var c5 = new DMesh3(r); c5.SetVertex(c5.GetTriangle(inside).a, new Vector3d(double.NaN, 0, 0)); plants.Add(c5);
                Row(new { kind = "hole", verdict = Verdict("hole " + how, true, right, plants.All(p => !Right(p, out _, out _))), why, g.Id, g.Class, ground = g.Kind, name, how, note, loop = loop.VertexCount, relief = Math.Round(hi - lo, 2), farthest = far, mean, volume = Vol(r) - Vol(m), ms = Math.Round(ms), fill = fill.Length, reach = Reach(r), plants = plants.Count });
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

    /// <summary> one vertex of every component of the result lies at the distance d from the ground, on the right side of it, so no piece is there that does not belong there, however small </summary>
    static bool PiecesAt(DMesh3 solid, DistanceOracle dist, DMesh3 result, double d, double tol)
    {
        var cc = new MeshConnectedComponents(result); cc.FindConnectedT(); var ins = new ColumnOracle.Inside(solid);
        return cc.Components.All(c => { var p = result.GetVertex(result.GetTriangle(c.Indices[0]).a); return Math.Abs((ins.At(p, out _) ? -1 : 1) * dist.Distance(p) - d) <= tol; });
    }

    /// <summary> points of the offset surface: faces, edges and corners of the ground moved by d, kept where the ground is nowhere nearer than |d|; depth: how thick the part is there (straight on by t, the ground is t / 2 farther) </summary>
    static (Vector3d[] pts, double[] depth) OffsetPoints(DMesh3 m, DistanceOracle dist, double d, int count)
    {
        var tris = m.TriangleIndices().ToArray(); var sum = new double[tris.Length]; double a = 0; for (int i = 0; i < tris.Length; ++i) sum[i] = a += m.GetTriArea(tris[i]);
        var edges = m.EdgeIndices().Where(e => !m.IsBoundaryEdge(e)).ToArray(); var verts = m.VertexIndices().ToArray(); var pts = new Vector3d[count]; var keep = new bool[count]; var depth = new double[count];
        System.Threading.Tasks.Parallel.For(0, count, i => {
            var r = new Random(unchecked(i * 7919 + 13)); Vector3d p, n;
            if (i % 20 < 12) { int k = Array.BinarySearch(sum, r.NextDouble() * a); if (k < 0) k = Math.Min(~k, tris.Length - 1); double u = Math.Sqrt(r.NextDouble()), v = r.NextDouble(); var t = m.GetTriangle(tris[k]); p = (1 - u) * m.GetVertex(t.a) + u * (1 - v) * m.GetVertex(t.b) + u * v * m.GetVertex(t.c); n = m.GetTriNormal(tris[k]); }
            else if (i % 20 < 17) { int e = edges[r.Next(edges.Length)]; var ev = m.GetEdgeV(e); var et = m.GetEdgeT(e); double s = r.NextDouble(), w = r.NextDouble(); p = (1 - s) * m.GetVertex(ev.a) + s * m.GetVertex(ev.b); n = (1 - w) * m.GetTriNormal(et.a) + w * m.GetTriNormal(et.b); }
            else { int v = verts[r.Next(verts.Length)]; p = m.GetVertex(v); n = Vector3d.Zero; foreach (int t in m.VtxTrianglesItr(v)) n += -Math.Log(1 - r.NextDouble()) * m.GetTriNormal(t); }
            if (n.Length < 1e-6) return; pts[i] = p + d * n.Normalized; keep[i] = dist.Distance(pts[i]) >= Math.Abs(d) - 1e-7; if (!keep[i]) return;
            n = n.Normalized; double ad = Math.Abs(d); foreach (double t in new[] { 0.0005, 0.001, 0.002, 0.003, 0.004, 0.005, 0.01, 0.02 }) if (dist.Distance(p + Math.Sign(d) * (ad + t) * n) >= ad + 0.5 * t) depth[i] = t; else break;
        });
        return (pts.Where((_, i) => keep[i]).ToArray(), depth.Where((_, i) => keep[i]).ToArray());
    }
    static double[] Gaps(Vector3d[] pts, DMesh3 result) { var o = new DistanceOracle(result, 1); var w = new double[pts.Length]; System.Threading.Tasks.Parallel.For(0, pts.Length, i => w[i] = o.Distance(pts[i])); return w; }

    /// <summary> the result lacks no more surface than it says, and a certified one no more than the tolerance </summary>
    static bool Surface(double missing, double bound, bool certified, double band) => missing <= bound + 1e-6 && (!certified || missing <= band + 1e-6);

    /// <summary> the inset of a box by 1 m is known: no point of it is missing from that box, and 1 m from a box whose top lies 1 m lower </summary>
    static void MissingCanaries()
    {
        var box = BoxMesh(BoxPts(0, 0, 0, 8, 8, 8)); var (pts, depth) = OffsetPoints(box, new DistanceOracle(box, 2), -1, 4000);
        double whole = pts.Length == 0 ? double.NaN : Gaps(pts, BoxMesh(BoxPts(1, 1, 1, 7, 7, 7))).Max(), cut = pts.Length == 0 ? double.NaN : Gaps(pts, BoxMesh(BoxPts(1, 1, 1, 7, 7, 6))).Max();
        int thick = depth.Count(t => t >= 0.005);
        Expect("offset-missing-patch", pts.Length > 1000 && thick > 0.9 * pts.Length && whole < 1e-9 && Math.Abs(cut - 1) < 0.02 && !Surface(cut, 2, true, 0.125) && !Surface(cut, 0.5, false, 0.125) && Surface(whole, 0.125, true, 0.125), new { points = pts.Length, thick, whole, cut });
    }

    static void MissingGround(Ground g)
    {
        var dist = new DistanceOracle(g.Mesh, 2); string only = Environment.GetEnvironmentVariable("G3_ONLY");
        foreach (double d in new[] { 1.0, -1.0 }) {
            if (only != null && only != g.Kind + "/" + d) continue; var (pts, depth) = OffsetPoints(g.Mesh, dist, d, 200000); double cellFirst = 0;
            for (int round = 0; round < 2; ++round) {
                var op = new MeshOffset(g.Mesh, d); if (round == 1) op.RefineMissingSurface = op.RefineUncertified = op.FallbackToFinerCell = true;
                var sw = Stopwatch.StartNew(); op.CancelF = () => sw.Elapsed.TotalSeconds > 900; bool ok = op.Compute() && op.ResultStatus == MeshOffset.Status.Success; double ms = sw.Elapsed.TotalMilliseconds, tol = 0.15 + 1e-6, own = double.PositiveInfinity, ownThin = 0, thinDepth = 0, planted = 0; string clean = ""; bool shape = false, seen = false; int far = 0, beyond = 0; double cell = op.UsedCellSize;
                if (round == 0) cellFirst = cell; double band = 0.5 * cellFirst;      // (the tolerance stays that of the first cell)
                if (ok) {
                    clean = Clean(op.Result); shape = JudgeRound(g.Mesh, dist, op.Result, d, Math.Min(tol, op.BandDeviation + 1e-6), 20000, 4).Right && PiecesAt(g.Mesh, dist, op.Result, d, Math.Min(tol, op.BandDeviation + 1e-6));
                    var w = Gaps(pts, op.Result); own = 0; for (int i = 0; i < w.Length; ++i) if (depth[i] >= 0.02 * cell) { own = Math.Max(own, w[i]); if (w[i] > band) ++far; } else { ownThin = Math.Max(ownThin, w[i]); if (w[i] > op.MissingBound + 1e-6) { ++beyond; thinDepth = Math.Max(thinDepth, depth[i]); } }
                    int c = pts.Length / 2; for (int tries = 0; tries < 20 && !seen; ++tries, c = (c + 7919) % pts.Length) {      // (a second sheet nearer than the hole can hide it)
                        var holed = new DMesh3(op.Result); foreach (int t in op.Result.TriangleIndices()) if ((op.Result.GetTriCentroid(t) - pts[c]).Length < 0.5 || op.Result.GetTriangle(t).array.Any(v => (op.Result.GetVertex(v) - pts[c]).Length < 0.5)) holed.RemoveTriangle(t);
                        var near = pts.Where((q, i) => i != c && depth[i] >= 0.02 * cell && (q - pts[c]).Length < 1).ToArray(); planted = near.Length == 0 ? 0 : Gaps(near, holed).Max();
                        seen = !Surface(planted, op.MissingBound, true, band);      // (the holed result through the same test as the real one, as if certified)
                    }
                }
                bool honest = own <= op.MissingBound + 1e-6;
                bool surface = Surface(own, op.MissingBound, op.BandCertified, band);
                Row(new { kind = "round-missing", verdict = Verdict("round missing", ok, ok && shape && clean == "" && surface, seen), g.Id, g.Class, ground = g.Kind, d, refine = round == 1, status = op.ResultStatus.ToString(), ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean, shape, points = pts.Length, ownMissing = own, ownThin, beyond, thinDepth, thinPoints = depth.Count(x => x < 0.02 * cell), far, honest, planted, op.BandCertified, op.BandDeviation, op.SurfaceComplete, op.MissingBound, op.MissingPoints, op.MissingDistance, op.OffsetPointsChecked, cell, band, finer = op.FinerCellUsed, op.RefineRejectReason });
                if (op.BandCertified) break;
            }
        }
    }

    static void RoundOffsetGround(Ground g)
    {
        var dist = new DistanceOracle(g.Mesh, 2);
        foreach (double d in new[] { 1.0, -1.0 }) {
            var op = new MeshOffset(g.Mesh, d); var sw = Stopwatch.StartNew(); bool ok = op.Compute() && op.ResultStatus == MeshOffset.Status.Success; double ms = sw.Elapsed.TotalMilliseconds, tol = Math.Min(0.15, op.BandDeviation) + 1e-6;
            var o = ok ? JudgeRound(g.Mesh, dist, op.Result, d, tol, 20000, 4) : null; string clean = ok ? Clean(op.Result) : "";
            var extra = ok ? new DMesh3(op.Result) : null; if (ok) { var bb = op.Result.GetBounds(); MeshEditor.Append(extra, Moved(BoxMesh(BoxPts(0, 0, 0, 0.2, 0.2, 0.2)), new Vector3d(bb.Center.x, bb.Center.y, bb.Max.z + 2))); } bool pieces = ok && PiecesAt(g.Mesh, dist, op.Result, d, tol);
            bool seen = ok && !PiecesAt(g.Mesh, dist, extra, d, tol) && !JudgeRound(g.Mesh, dist, op.Result, 1.25 * d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, op.Result, 0.75 * d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, new DMesh3(), d, tol, 20000, 4).Right && !JudgeRound(g.Mesh, dist, g.Mesh, d, tol, 20000, 4).Right;
            Row(new { kind = "round-offset", verdict = Verdict("round offset", ok, ok && o.Right && pieces && clean == "", seen && o.Decides), g.Id, g.Class, ground = g.Kind, d, status = op.ResultStatus.ToString(), ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean, judge = o?.ToString() ?? "", undecidedShare = o?.UndecidedShare, pieces, op.BandCertified, op.BandDeviation, op.SelfIntersectionFree, cell = op.UsedCellSize, shells = ok ? Shells(op.Result).ToString() : "" });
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

    /// <summary>
    /// An own solve of what the biharmonic deformer states: the displacements that minimise the squared cotangent Laplacian over the vertex areas, with the handles fixed. Dense Cholesky with one correction step; the
    /// factor is made once for a set of free vertices.
    /// </summary>
    sealed class BiharmonicReference
    {
        readonly DMesh3 m; readonly int[] free; readonly Dictionary<int, int> at = new(); readonly Dictionary<int, double>[] rows; readonly double[] area; readonly double[][] a, l; readonly double[] scale;
        public BiharmonicReference(DMesh3 mesh, int[] freeVertices)
        {
            m = mesh; free = freeVertices; int n = free.Length; for (int i = 0; i < n; ++i) at[free[i]] = i; rows = new Dictionary<int, double>[m.MaxVertexID]; area = new double[m.MaxVertexID]; foreach (int v in m.VertexIndices()) rows[v] = new Dictionary<int, double>();
            void Add(int i, int j, double w) { rows[i][j] = rows[i].GetValueOrDefault(j) - w; rows[i][i] = rows[i].GetValueOrDefault(i) + w; }
            foreach (int t in m.TriangleIndices()) { var v = m.GetTriangle(t); double third = m.GetTriArea(t) / 3; for (int k = 0; k < 3; ++k) { int i = v[(k + 1) % 3], j = v[(k + 2) % 3]; Vector3d p = m.GetVertex(i) - m.GetVertex(v[k]), q = m.GetVertex(j) - m.GetVertex(v[k]); double w = 0.5 * p.Dot(q) / p.Cross(q).Length; Add(i, j, w); Add(j, i, w); area[v[k]] += third; } }
            a = new double[n][]; for (int i = 0; i < n; ++i) a[i] = new double[n];
            foreach (int v in m.VertexIndices()) foreach (var x in rows[v]) if (at.TryGetValue(x.Key, out int i)) foreach (var y in rows[v]) if (at.TryGetValue(y.Key, out int j)) a[i][j] += x.Value * y.Value / area[v];
            scale = a.Select((x, i) => 1 / Math.Sqrt(x[i])).ToArray(); l = new double[n][]; for (int i = 0; i < n; ++i) l[i] = new double[i + 1];
            for (int j = 0; j < n; ++j) { double d = a[j][j] * scale[j] * scale[j]; for (int k = 0; k < j; ++k) d -= l[j][k] * l[j][k]; l[j][j] = Math.Sqrt(d); Parallel.For(j + 1, n, i => { var li = l[i]; var lj = l[j]; double s = a[i][j] * scale[i] * scale[j]; for (int k = 0; k < j; ++k) s -= li[k] * lj[k]; li[j] = s / lj[j]; }); }
        }
        double[] Solve(double[] b) { int n = b.Length; var x = new double[n]; for (int i = 0; i < n; ++i) { double s = b[i] * scale[i]; for (int k = 0; k < i; ++k) s -= l[i][k] * x[k]; x[i] = s / l[i][i]; } for (int i = n - 1; i >= 0; --i) { x[i] /= l[i][i]; for (int k = 0; k < i; ++k) x[k] -= l[i][k] * x[i]; } for (int i = 0; i < n; ++i) x[i] *= scale[i]; return x; }
        /// <summary> the positions of the free vertices, and the largest last correction (how accurate the reference is) </summary>
        public Dictionary<int, Vector3d> Positions(Dictionary<int, Vector3d> handles, out double correction)
        {
            var u = new Vector3d[m.MaxVertexID]; foreach (var h in handles) u[h.Key] = h.Value - m.GetVertex(h.Key); correction = 0;
            for (int round = 0; round < 3; ++round) {
                var g = new Vector3d[free.Length]; foreach (int v in m.VertexIndices()) { Vector3d s = Vector3d.Zero; foreach (var x in rows[v]) s += x.Value * (u[x.Key] - u[v]); s /= area[v]; foreach (var x in rows[v]) if (at.TryGetValue(x.Key, out int i)) g[i] -= x.Value * s; }        // (a row sums to 0, so differences keep the digits)
                double[] dx = Solve(g.Select(p => p.x).ToArray()), dy = Solve(g.Select(p => p.y).ToArray()), dz = Solve(g.Select(p => p.z).ToArray()); correction = 0; for (int i = 0; i < free.Length; ++i) { var d = new Vector3d(dx[i], dy[i], dz[i]); u[free[i]] += d; correction = Math.Max(correction, d.Length); }
            }
            return free.ToDictionary(v => v, v => m.GetVertex(v) + u[v]);
        }
    }

    static void DeformGround(Ground g)
    {
        var m = g.Mesh; Vector2d c = new Vector2d(3, -2); double R(int v) => (m.GetVertex(v).xy - c).Length; bool Top(int v) { var p = m.GetVertex(v); return Math.Abs(g.Height(p.x, p.y) - p.z) < 1e-6; }
        var near = m.VertexIndices().Where(v => R(v) < 12).ToArray(); var pushed = near.Where(v => R(v) < 3 && Top(v)).ToArray(); var stay = m.VertexIndices().Where(v => R(v) >= 12).ToArray(); if (pushed.Length < 5) { Row(new { kind = "deform-skipped", g.Id, ground = g.Kind }); return; }
        var free1 = near.Except(pushed).ToArray(); var reference = new BiharmonicReference(m, free1); var rot = new Quaterniond(new Vector3d(0.3, 0.2, 1).Normalized, 30);
        foreach (string how in new[] { "arap", "biharmonic" }) foreach (string motion in new[] { "none", "rigid", "up 1 m", "down 1 m", "aside 1 m" }) {
            Vector3d move = motion == "up 1 m" ? new Vector3d(0, 0, 1) : motion == "down 1 m" ? new Vector3d(0, 0, -1) : motion == "aside 1 m" ? new Vector3d(0.8, 0.6, 0) : Vector3d.Zero; if (motion == "rigid" && how == "biharmonic") move = new Vector3d(3, -2, 5);        // (a biharmonic surface keeps shifts, not rotations)
            bool known = motion is "none" or "rigid"; Vector3d Rigid(Vector3d p) => motion == "none" ? p : how == "arap" ? rot * p + new Vector3d(3, -2, 5) : p + move;
            Dictionary<int, Vector3d> Handles(double f) { var h = new Dictionary<int, Vector3d>(); foreach (int v in stay) h[v] = known ? Rigid(m.GetVertex(v)) : m.GetVertex(v); foreach (int v in pushed) h[v] = known ? Rigid(m.GetVertex(v)) : m.GetVertex(v) + f * move; return h; }
            var sw = Stopwatch.StartNew(); DMesh3 r; string status, si = ""; bool ok; var hs = Handles(1);
            (DMesh3, string, string) Run(Dictionary<int, Vector3d> h) { if (how == "arap") { var a = new ArapMeshDeformer(m) { Options = { CheckSelfIntersections = true } }.Compute(h); return (a.Mesh, a.Status.ToString(), a.SelfIntersections.ToString()); } var b = new BiharmonicMeshDeformer(m).Compute(h); return (b.Mesh, b.Status.ToString(), ""); }
            (r, status, si) = Run(hs); double ms = sw.Elapsed.TotalMilliseconds; ok = r != null && status is "Success" or "MaxIterations";
            // right: every vertex finite, the same triangles, the handles where they were asked to be; a motion with a known answer gives it within 1e-6 m; the biharmonic result is the own solution within 1e-6 m;
            // ARAP: no vertex moved more than 1.5 times as far as the push, and the pose is a minimum (below)
            double correction = 0; var own = how == "biharmonic" ? reference.Positions(hs, out correction) : null;
            bool Right(DMesh3 x, out string why, out double worst)
            {
                worst = 0; why = ""; if (x.TriangleCount != m.TriangleCount || x.VertexCount != m.VertexCount || !m.TriangleIndices().All(t => x.IsTriangle(t) && x.GetTriangle(t) == m.GetTriangle(t))) { why = "triangles"; return false; } foreach (int v in m.VertexIndices()) if (!x.GetVertex(v).IsFinite) { why = "not finite"; return false; }
                foreach (var kv in hs) { double e = (x.GetVertex(kv.Key) - kv.Value).Length; if (!(e <= 1e-9)) { why = "handle"; worst = e; return false; } }
                foreach (int v in free1) { var p = x.GetVertex(v); double e = known ? (p - Rigid(m.GetVertex(v))).Length : own != null ? (p - own[v]).Length : (p - m.GetVertex(v)).Length - 1.5; if (!(e <= 1e-6)) why = "position"; worst = Math.Max(worst, e); } return why == "";
            }
            if (!ok) { Row(new { kind = "deform", verdict = Verdict("deform " + how, false, false, false), g.Id, g.Class, ground = g.Kind, how, motion, status }); continue; }
            bool plantsOk = true; bool right = Right(r, out string w, out double far); string clean = Clean(r); if (clean is not ("" or "self-intersections")) { right = false; w = clean; } if (how == "arap" && right && (si == "Clean") != (clean == "")) { right = false; w = "verdict on crossings differs"; }
            double energy = double.NaN, removed = double.NaN; if (how == "arap" && !known) { (energy, removed) = RigidEnergy(m, r, free1, 40); var start = new DMesh3(m); foreach (var kv in hs) start.SetVertex(kv.Key, kv.Value); var bent = new DMesh3(r); foreach (int v in free1) bent.SetVertex(v, r.GetVertex(v) + 0.1 * (m.GetVertex(v) - r.GetVertex(v))); if (!(removed < 1e-3)) { right = false; w = "not a minimum"; } plantsOk = RigidEnergy(m, start, free1, 40).removed > 1e-3 && RigidEnergy(m, bent, free1, 40).removed > 1e-3; }
            DMesh3 P(int v, double z) { var x = new DMesh3(r); x.SetVertex(v, x.GetVertex(v) + new Vector3d(0, 0, z)); return x; } int free = free1[0]; DMesh3 N(int v) { var x = new DMesh3(r); x.SetVertex(v, new Vector3d(double.NaN, 0, 0)); return x; }
            // planted: a handle off by 1e-6 m, a free vertex 4 m off (biharmonic: 1e-5 m), not a number at a free vertex and at an outer handle, the rest pose, and the rest pose with only the handles placed (ARAP: in the energy check above)
            var placed = new DMesh3(m); foreach (var kv in hs) placed.SetVertex(kv.Key, kv.Value); bool seen = plantsOk && !Right(N(free), out _, out _) && !Right(N(stay[0]), out _, out _) && (motion == "none" || (how == "arap" && !known) || !Right(placed, out _, out _)) && (own == null || !Right(P(free, 1e-5), out _, out _)) && !Right(P(pushed[0], 1e-6), out _, out _) && !Right(P(free, 4), out _, out _) && !Right(P(free, -4), out _, out _) && (motion == "none" || !Right(m, out _, out _));
            Row(new { kind = "deform", verdict = Verdict("deform " + how, true, right, seen), why = w, g.Id, g.Class, ground = g.Kind, how, motion, status, reported = si, clean, worst = far, correction, energy, removed, free = near.Length - pushed.Length, ms = Math.Round(ms) });
        }
    }

    static void RoundOffsetCanaries()
    {
        // two boxes at a distance d in every face are not a round offset at the corners; a box inset is a box
        var box = BoxMesh(BoxPts(0, 0, 0, 10, 8, 6)); var dist = new DistanceOracle(box, 2); var ins = BoxMesh(BoxPts(1, 1, 1, 9, 7, 5)); var mitred = BoxMesh(BoxPts(-1, -1, -1, 11, 9, 7));
        var a = JudgeRound(box, dist, ins, -1, 0.02, 8000, 1); var b = JudgeRound(box, dist, mitred, 1, 0.02, 8000, 1); Expect("round-inset-of-a-box", a.Right && a.Decides && !JudgeRound(box, dist, ins, -1.05, 0.02, 8000, 1).Right && !JudgeRound(box, dist, ins, -0.95, 0.02, 8000, 1).Right, a.ToString()); Expect("mitred-box-is-not-round", b.ExtraOut > 0 && b.MissingIn == 0, b.ToString());
    }
}

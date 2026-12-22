// Reducer and guarded Remesher on real terrain with hollows (#3204): clean, closed, no hollow lost, and never far from the input in either direction.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    /// <summary> the largest distance both ways between two surfaces, over sample points at most 0.4 m apart </summary>
    static (double ab, double ba, Vector3d at) TwoWay(DMesh3 a, DistanceOracle da, DMesh3 b)
    {
        var x = new DistanceOracle(b, 2).Largest(a, 0.4); var y = da.Largest(b, 0.4); return (x.max, y.max, x.max > y.max ? x.at : y.at);
    }

    /// <summary> the wrong results that every input is also judged with: the input itself, one triangle missing, an extra box over the ground, one shell missing, one surface vertex moved far enough along its normal (straight up is too little on a wall) </summary>
    static IEnumerable<(string name, DMesh3 mesh)> SimplifyPlants(DMesh3 right, DMesh3 input, double move)
    {
        yield return ("input", new DMesh3(input)); yield return ("empty", new DMesh3());
        var hole = new DMesh3(right); hole.RemoveTriangle(hole.TriangleIndices().First()); yield return ("hole", hole);
        var b = input.GetBounds(); var extra = new DMesh3(right); MeshEditor.Append(extra, Moved(BoxMesh(BoxPts(0, 0, 0, 1, 1, 1)), new Vector3d(b.Center.x, b.Center.y, b.Max.z + 5))); yield return ("extra", extra);
        var cc = new MeshConnectedComponents(right); cc.FindConnectedT(); if (cc.Count > 1) { var less = new DMesh3(right); foreach (int t in cc.OrderBy(c => c.Indices.Length).First().Indices) less.RemoveTriangle(t); yield return ("shell lost", new DMesh3(less, true)); }
        if (move > 0) foreach (int s in new[] { 1, -1 }) { var m = new DMesh3(right); int v = m.VertexIndices().OrderBy(i => (m.GetVertex(i).xy - b.Center.xy).LengthSquared).ThenByDescending(i => m.GetVertex(i).z).First(); m.SetVertex(v, m.GetVertex(v) + s * move * MeshNormals.QuickCompute(m, v)); yield return (s > 0 ? "raised" : "lowered", m); }
    }

    static void ReduceGround(Ground g)
    {
        var da = new DistanceOracle(g.Mesh, 2); var shells = Shells(g.Mesh); int n = g.Mesh.TriangleCount;
        Row(new { kind = "ground", g.Id, g.Class, ground = g.Kind, tris = n, clean = Clean(g.Mesh), shells = shells.ToString() });
        foreach (string recipe in new[] { "count-10%", "count-2%", "dev-0.05", "dev-0.25" }) foreach (bool guard in recipe[0] == 'd' ? new[] { true } : new[] { false, true }) {
            bool dev = recipe[0] == 'd'; double bound = dev ? double.Parse(recipe.Substring(4), System.Globalization.CultureInfo.InvariantCulture) : double.PositiveInfinity; int target = recipe == "count-10%" ? n / 10 : n / 50;
            void Reduce(DMesh3 m, double k) { var r = new Reducer(m) { PreventSelfIntersections = guard }; if (dev) { r.MaxDeviation = k * bound; r.MaxDeviationTwoSided = true; r.ReduceToTriangleCount(4); } else r.ReduceToTriangleCount(target); }
            // right: clean, the same shells, the number of triangles reached (a deviation run: fewer than half), and with a bound no sample point farther away than it
            bool Right(DMesh3 m, bool plant, out string why, out (double ab, double ba, Vector3d at) d)
            {
                d = (double.PositiveInfinity, double.PositiveInfinity, Vector3d.Zero); why = m.TriangleCount == 0 ? "empty" : Clean(m); if (why == "" && Shells(m) != shells) why = "shells"; if (why == "" && m.TriangleCount > (dev ? n / 2 : target)) why = "too many triangles"; if (m.TriangleCount == 0 || (plant && why != "")) return false;      // (a plant that is already rejected needs no distance)
                d = TwoWay(g.Mesh, da, m); if (why == "" && Math.Max(d.ab, d.ba) > bound * (1 + 1e-9)) why = "too far"; return why == "";
            }
            var m = new DMesh3(g.Mesh); var sw = Stopwatch.StartNew(); Reduce(m, 1); double ms = sw.Elapsed.TotalMilliseconds;
            bool right = Right(m, false, out string why, out var d); var passed = SimplifyPlants(m, g.Mesh, dev ? 3 * bound : 0).Where(p => Right(p.mesh, true, out _, out _)).Select(p => p.name).ToArray(); var big = Scaled(g.Mesh, 8); Reduce(big, 8);
            Row(new { kind = "reduce", verdict = Verdict(guard ? "reduce guarded" : "reduce plain", true, right, passed.Length == 0), why, plantsPassed = string.Join(", ", passed), g.Id, g.Class, ground = g.Kind, recipe, guard, ms = Math.Round(ms), inTris = n, tris = m.TriangleCount, shells = m.TriangleCount > 0 ? Shells(m).ToString() : "", inToOut = d.ab, outToIn = d.ba,
                at = d.at.ToString(), volRel = Vol(m) / Vol(g.Mesh) - 1, scaleBits = SameBits(m, big, 8) });
        }
    }

    static GuardedRemeshStatus Remesh(DMesh3 m, double edge, out long work)
    {
        var input = new DMesh3(m);
        Remesher Make(DMesh3 q) { var r = new Remesher(q) { SmoothSpeedT = 0.5, EnableSmoothing = true, MinTriangleQuality = 0.2 }; r.SetProjectionTarget(MeshProjectionTarget.Auto(input)); MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30); MeshConstraintUtil.PinSharpVertices(r, 75); r.SetTargetEdgeLength(edge); return r; }
        return GuardedRemesh.Run(m, Make, r => { for (int k = 0; k < 10; ++k) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, out work);
    }

    static void RemeshGround(Ground g)
    {
        var da = new DistanceOracle(g.Mesh, 2); var shells = Shells(g.Mesh);
        foreach (double edge in new[] { 0.7, 1.5, 4.0 }) {
            // right: clean, the same shells, no sample point farther away than half the edge length, not the input itself, and most edges between 0.5 and 1.6 of the wanted length (pinned creases may keep short ones)
            double Fit(DMesh3 m) => m.EdgeIndices().Count(e => { var v = m.GetEdgeV(e); double l = (m.GetVertex(v.a) - m.GetVertex(v.b)).Length / edge; return l > 0.5 && l < 1.6; }) / (double)Math.Max(1, m.EdgeCount);
            bool Right(DMesh3 m, bool plant, out string why, out (double ab, double ba, Vector3d at) d)
            {
                d = (double.PositiveInfinity, double.PositiveInfinity, Vector3d.Zero); why = m.TriangleCount == 0 ? "empty" : Clean(m); if (m.TriangleCount == 0) return false; if (why == "" && Shells(m) != shells) why = "shells"; if (why == "" && SameBits(m, g.Mesh, 1)) why = "unchanged"; if (why == "" && Fit(m) < 0.8) why = "edge lengths"; if (plant && why != "") return false;
                d = TwoWay(g.Mesh, da, m); if (why == "" && Math.Max(d.ab, d.ba) > edge / 2) why = "too far"; return why == "";
            }
            var m = new DMesh3(g.Mesh); var sw = Stopwatch.StartNew(); var st = Remesh(m, edge, out long work); double ms = sw.Elapsed.TotalMilliseconds; bool right = Right(m, false, out string why, out var d); bool? bits = null;
            var passed = SimplifyPlants(m, g.Mesh, 1.5 * edge).Where(p => Right(p.mesh, true, out _, out _)).Select(p => p.name).ToArray();
            if (ms < 8000) { var big = Scaled(g.Mesh, 8); Remesh(big, 8 * edge, out _); bits = SameBits(m, big, 8); }
            Row(new { kind = "remesh", verdict = Verdict("remesh", st is GuardedRemeshStatus.Unguarded or GuardedRemeshStatus.GuardedRerun or GuardedRemeshStatus.GuardedRegionRerun, right, passed.Length == 0), why, plantsPassed = string.Join(", ", passed), g.Id, g.Class, ground = g.Kind, edge, status = st.ToString(), work, ms = Math.Round(ms), inTris = g.Mesh.TriangleCount, tris = m.TriangleCount, fit = Fit(m), shells = m.TriangleCount > 0 ? Shells(m).ToString() : "", inToOut = d.ab, outToIn = d.ba,
                at = d.at.ToString(), volRel = Vol(m) / Vol(g.Mesh) - 1, scaleBits = bits });
        }
    }

    static void SimplifyCanaries()
    {
        var g = MakeGrounds(-1, "canary", WavyHeight, 12, 1).First(x => x.Kind == "hollow"); var da = new DistanceOracle(g.Mesh, 2); var same = TwoWay(g.Mesh, da, new DMesh3(g.Mesh));
        Expect("distance-to-itself", same.ab < 1e-9 && same.ba < 1e-9, new { same.ab, same.ba });
        var up = Moved(g.Mesh, new Vector3d(0, 0, 0.37)); var u = TwoWay(g.Mesh, da, up); Expect("distance-moved", Math.Abs(Math.Max(u.ab, u.ba) - 0.37) < 1e-9, new { u.ab, u.ba });       // the flat bottom and its image are exactly this far apart
        // the hollow taken away: the count of shells and the distance both see it; from the result to the input nothing is wrong
        var cc = new MeshConnectedComponents(g.Mesh); cc.FindConnectedT(); var lost = new DMesh3(g.Mesh); foreach (int t in cc.OrderBy(c => c.Indices.Length).First().Indices) lost.RemoveTriangle(t);
        lost = new DMesh3(lost, true); var l = TwoWay(g.Mesh, da, lost); Expect("lost-hollow-is-seen", Shells(lost) != Shells(g.Mesh) && l.ab > 1 && l.ba < 1e-9, new { l.ab, l.ba, shells = Shells(lost).ToString() });
        // each direction on its own: something added is seen only from the result to the input; a bump inside a large face only by the points inside the faces, not by the corners; a coordinate that is not finite and an empty mesh are infinitely far
        var more = new DMesh3(g.Mesh); MeshEditor.Append(more, Moved(BoxMesh(BoxPts(0, 0, 0, 1, 1, 1)), new Vector3d(0, 0, 140))); var x = TwoWay(g.Mesh, da, more); Expect("added-piece-is-seen", x.ab < 1e-9 && x.ba > 20, new { x.ab, x.ba });
        var flat = BoxMesh(BoxPts(0, 0, 0, 8, 8, 8)); var dent = new DMesh3(flat); dent.PokeTriangle(dent.TriangleIndices().First(), out DMesh3.PokeTriangleInfo poke); dent.SetVertex(poke.new_vid, dent.GetVertex(poke.new_vid) + new Vector3d(0, 0, 1)); var y = TwoWay(dent, new DistanceOracle(dent, 2), flat); Expect("inside-of-faces-is-sampled", y.ab > 0.9 && y.ba > 0.5, new { y.ab, y.ba });
        var nan = new DMesh3(g.Mesh); nan.SetVertex(5, new Vector3d(double.NaN, 0, 0)); var z = TwoWay(g.Mesh, da, nan); var e = TwoWay(g.Mesh, da, new DMesh3()); Expect("not-finite-and-empty-are-far", double.IsInfinity(z.ab) && double.IsInfinity(z.ba) && double.IsInfinity(e.ab) && double.IsInfinity(e.ba) && Clean(nan) != "", new { nan = Clean(nan) });
        // the roof pushed up through its thin cover: a crossing the clean check must name
        var thru = new DMesh3(g.Mesh); int v = cc.OrderBy(c => c.Indices.Length).First().Indices.SelectMany(t => new[] { thru.GetTriangle(t).a, thru.GetTriangle(t).b, thru.GetTriangle(t).c }).Distinct().OrderBy(i => (thru.GetVertex(i).xy - new Vector2d(-5, 3)).LengthSquared).ThenByDescending(i => thru.GetVertex(i).z).First();
        thru.SetVertex(v, thru.GetVertex(v) + new Vector3d(0, 0, 3)); Expect("roof-through-cover-is-seen", Clean(thru) != "", new { clean = Clean(thru) });
        // a brute force check of the distance itself: the cells give the same answer as all triangles in one cell
        var one = new DistanceOracle(g.Mesh, 1000); var rng = new SplitMix(3); double diff = 0; for (int i = 0; i < 200; ++i) { var p = new Vector3d(40 * rng.Next() - 20, 40 * rng.Next() - 20, 60 + 60 * rng.Next()); diff = Math.Max(diff, Math.Abs(one.Distance(p) - da.Distance(p))); }
        Expect("distance-cells", diff < 1e-12, new { diff });
    }
}

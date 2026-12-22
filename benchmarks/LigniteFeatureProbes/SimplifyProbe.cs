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

    static void ReduceGround(Ground g)
    {
        var da = new DistanceOracle(g.Mesh, 2); var shells = Shells(g.Mesh); int n = g.Mesh.TriangleCount;
        Row(new { kind = "ground", g.Id, g.Class, ground = g.Kind, tris = n, clean = Clean(g.Mesh), shells = shells.ToString() });
        foreach (string recipe in new[] { "count-10%", "count-2%", "dev-0.05", "dev-0.25" }) foreach (bool guard in recipe[0] == 'd' ? new[] { true } : new[] { false, true }) {
            void Reduce(DMesh3 m, double k)
            {
                var r = new Reducer(m) { PreventSelfIntersections = guard };
                if (recipe[0] == 'd') { r.MaxDeviation = k * double.Parse(recipe.Substring(4), System.Globalization.CultureInfo.InvariantCulture); r.MaxDeviationTwoSided = true; r.ReduceToTriangleCount(4); }
                else r.ReduceToTriangleCount(recipe == "count-10%" ? n / 10 : n / 50);
            }
            var m = new DMesh3(g.Mesh); var sw = Stopwatch.StartNew(); Reduce(m, 1); double ms = sw.Elapsed.TotalMilliseconds;
            var d = TwoWay(g.Mesh, da, m); var big = Scaled(g.Mesh, 8); Reduce(big, 8); double bound = recipe[0] == 'd' ? double.Parse(recipe.Substring(4), System.Globalization.CultureInfo.InvariantCulture) : double.NaN;
            Row(new { kind = "reduce", g.Id, g.Class, ground = g.Kind, recipe, guard, ms = Math.Round(ms), inTris = n, tris = m.TriangleCount, clean = Clean(m), shells = Shells(m).ToString(), shellsKept = Shells(m) == shells, inToOut = d.ab, outToIn = d.ba, overBound = Math.Max(d.ab, d.ba) > bound * (1 + 1e-9),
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
            var m = new DMesh3(g.Mesh); var sw = Stopwatch.StartNew(); var st = Remesh(m, edge, out long work); double ms = sw.Elapsed.TotalMilliseconds; string clean = Clean(m); var d = TwoWay(g.Mesh, da, m); bool? bits = null;
            if (ms < 8000) { var big = Scaled(g.Mesh, 8); Remesh(big, 8 * edge, out _); bits = SameBits(m, big, 8); }
            Row(new { kind = "remesh", g.Id, g.Class, ground = g.Kind, edge, status = st.ToString(), work, ms = Math.Round(ms), inTris = g.Mesh.TriangleCount, tris = m.TriangleCount, clean, shells = Shells(m).ToString(), shellsKept = Shells(m) == shells, inToOut = d.ab, outToIn = d.ba, overHalfEdge = Math.Max(d.ab, d.ba) > edge / 2, at = d.at.ToString(), volRel = Vol(m) / Vol(g.Mesh) - 1, scaleBits = bits });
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
        // the roof pushed up through its thin cover: a crossing the clean check must name
        var thru = new DMesh3(g.Mesh); int v = cc.OrderBy(c => c.Indices.Length).First().Indices.SelectMany(t => new[] { thru.GetTriangle(t).a, thru.GetTriangle(t).b, thru.GetTriangle(t).c }).Distinct().OrderBy(i => (thru.GetVertex(i).xy - new Vector2d(-5, 3)).LengthSquared).ThenByDescending(i => thru.GetVertex(i).z).First();
        thru.SetVertex(v, thru.GetVertex(v) + new Vector3d(0, 0, 3)); Expect("roof-through-cover-is-seen", Clean(thru) != "", new { clean = Clean(thru) });
        // a brute force check of the distance itself: the cells give the same answer as all triangles in one cell
        var one = new DistanceOracle(g.Mesh, 1000); var rng = new SplitMix(3); double diff = 0; for (int i = 0; i < 200; ++i) { var p = new Vector3d(40 * rng.Next() - 20, 40 * rng.Next() - 20, 60 + 60 * rng.Next()); diff = Math.Max(diff, Math.Abs(one.Distance(p) - da.Distance(p))); }
        Expect("distance-cells", diff < 1e-12, new { diff });
    }
}

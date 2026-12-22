// Plane cut on real terrain (#3204): planes that lie on samples, on grid lines, on a face or almost in the surface, both halves, against lines clipped at the plane.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static IEnumerable<(string name, Vector3d o, Vector3d n)> CutPlanes(DMesh3 plain, ulong seed)
    {
        // the samples of the surface: vertices above the bottom; the bottom is one height
        var b = plain.GetBounds(); var top = plain.VertexIndices().Select(plain.GetVertex).Where(p => p.z > b.Min.z + 1).ToArray(); var rng = new SplitMix(seed);
        var z = top.Select(p => p.z).OrderBy(x => x).ToArray(); double med = z[z.Length / 2]; Vector3d half = b.Diagonal / 2;
        yield return ("level-at-sample", new Vector3d(0, 0, med), Vector3d.AxisZ);
        yield return ("level-off-1e-9", new Vector3d(0, 0, med + 1e-9), Vector3d.AxisZ);
        yield return ("level-off-1e-5", new Vector3d(0, 0, med + 1e-5), Vector3d.AxisZ);
        yield return ("grid-line", new Vector3d(0, 0, med), Vector3d.AxisX);
        yield return ("cell-diagonal", new Vector3d(0, 0, med), new Vector3d(1, -1, 0).Normalized);
        // the plane of a surface face near the middle, and the plane that fits all samples best (nearly in the surface everywhere)
        int face = plain.TriangleIndices().Where(t => plain.GetTriNormal(t).z > 0.2 && plain.GetTriCentroid(t).xy.Length < 8).OrderBy(t => (plain.GetTriCentroid(t).xy - new Vector2d(8 * rng.Next() - 4, 8 * rng.Next() - 4)).LengthSquared).First();
        yield return ("on-a-face", plain.GetVertex(plain.GetTriangle(face).a), plain.GetTriNormal(face));
        Vector3d m = Vector3d.Zero; foreach (var p in top) m += p; m /= top.Length; double xx = 0, xy = 0, yy = 0, xz = 0, yz = 0;
        foreach (var p in top) { var d = p - m; xx += d.x * d.x; xy += d.x * d.y; yy += d.y * d.y; xz += d.x * d.z; yz += d.y * d.z; }
        double det = xx * yy - xy * xy, sx = (xz * yy - yz * xy) / det, sy = (yz * xx - xz * xy) / det;
        yield return ("best-fit", m, new Vector3d(-sx, -sy, 1).Normalized);
        yield return ("side-wall", new Vector3d(b.Min.x, 0, med), Vector3d.AxisX);
        yield return ("oblique", new Vector3d(1.3, -2.7, med - 3), new Vector3d(0.6 + 0.1 * rng.Next(), 0.3 + 0.1 * rng.Next(), 0.5).Normalized);
    }

    static void CutGround(Ground g)
    {
        foreach (var (name, o, n0) in CutPlanes(g.Plain, 77 + (ulong)g.Id)) {
            double total = Vol(g.Mesh), sum = 0; bool both = true;
            foreach (int side in new[] { 1, -1 }) { var r = CutCase(g, name, side, o, side * n0); if (double.IsNaN(r)) both = false; else sum += r; }
            Row(new { kind = "cut-sum", g.Id, g.Class, ground = g.Kind, plane = name, both, missing = Math.Abs(sum - total), total });
        }
    }

    static DMesh3 PlainCut(DMesh3 mesh, Vector3d o, Vector3d n, out string note)
    {
        var m = new DMesh3(mesh); var c = new MeshPlaneCut(m, o, n);
        try { c.Cut(); note = (c.CutLoopsFailed ? "loops-failed " : "") + (c.FoundOpenSpans ? "open-spans " : "") + (c.FillHoles() ? "" : "fill-failed "); } catch (Exception e) { note = "throws " + e.GetType().Name; }
        return m;
    }

    /// <summary> right: clean, and every line as expected; an empty half must be empty </summary>
    static bool CutRight(DMesh3 m, DMesh3 ground, Vector3d o, Vector3d n, out ColumnOracle.Outcome c) { c = ColumnOracle.CheckCut(m, ground, o, n, 300, 9, 1e-3); return c.Bad == 0 && c.Unbalanced == 0 && (m.TriangleCount == 0 || Clean(m) == ""); }

    static double CutCase(Ground g, string plane, int side, Vector3d o, Vector3d n)
    {
        var sw = Stopwatch.StartNew(); var m = PlainCut(g.Mesh, o, n, out string note); double ms = sw.Elapsed.TotalMilliseconds;
        bool right = CutRight(m, g.Mesh, o, n, out var c); string clean = m.TriangleCount == 0 ? "" : Clean(m); double v = Vol(m);
        // planted: the result against the plane 1 cm further out and further in, an empty result, the uncut ground and the cut without its cap. Where the plane only touches the ground, one half is empty and the other is the
        // ground itself; there the wrong answers are the ground and the empty result
        double lo = double.MaxValue, hi = double.MinValue; foreach (int q in g.Mesh.VertexIndices()) { double d = (g.Mesh.GetVertex(q) - o).Dot(n); lo = Math.Min(lo, d); hi = Math.Max(hi, d); } bool whole = hi < 1e-9, none = lo > -1e-9;
        bool Rejected(DMesh3 r, double shift = 0) => !CutRight(r, g.Mesh, o + shift * n, n, out _); var open = new DMesh3(g.Mesh); new MeshPlaneCut(open, o, n).Cut(); bool uncapped = open.IsClosed() || Rejected(open);
        bool seen = (whole || Rejected(g.Mesh)) && (none || Rejected(new DMesh3())) && (whole || none || (Rejected(m, 0.01) && Rejected(m, -0.01) && uncapped));
        var big = PlainCut(Scaled(g.Mesh, 8), o * 8, n, out _); var bo = new ExactMeshBoolean(g.Mesh, HalfSpace(g.Mesh.GetBounds(), o, n), ExactMeshBoolean.Operations.Intersection) { SafeRounding = true }; sw.Restart(); bool exact = bo.Compute() && bo.Result != null; double exactMs = sw.Elapsed.TotalMilliseconds;
        Row(new { kind = "cut", verdict = Verdict("cut " + g.Kind, true, right, seen), g.Id, g.Class, ground = g.Kind, plane, side, note, clean, bad = c.Bad, worst = c.WorstM, unbalanced = c.Unbalanced, c.Columns, meanLen = c.ColumnVolume, at = c.Bad > 0 ? c.WorstAt : "", ms = Math.Round(ms), inTris = g.Mesh.TriangleCount, tris = m.TriangleCount,
            vol = v, exactVol = exact ? Vol(bo.Result) : double.NaN, exactStatus = bo.Status.ToString(), exactClean = exact && bo.Result.TriangleCount > 0 ? Clean(bo.Result) : "", exactMs = Math.Round(exactMs), scaleBits = SameBits(m, big, 8) });
        return v;
    }

    /// <summary> a box far larger than the bounds with one face in the plane, on the kept side (its corners are rounded: only a comparison, the judge is the lines) </summary>
    static DMesh3 HalfSpace(AxisAlignedBox3d b, Vector3d o, Vector3d n)
    {
        Vector3d u = Math.Abs(n.x) < 0.9 ? n.Cross(Vector3d.AxisX).Normalized : n.Cross(Vector3d.AxisY).Normalized, v = n.Cross(u); double r = 3 * b.DiagonalLength;
        return BoxMesh(BoxPts(-r, -r, -r, r, r, 0).Select(p => o + p.x * u + p.y * v + p.z * n).ToArray());
    }

    static void CutCanaries()
    {
        var gs = MakeGrounds(-1, "canary", WavyHeight, 12, 1); Expect("grounds", gs.Count == 3 && Shells(gs[1].Mesh) == (2, 1), gs.Select(g => new { g.Kind, g.Mesh.TriangleCount, clean = Clean(g.Mesh), shells = Shells(g.Mesh).ToString() }).ToArray());
        foreach (var g in gs) {
            Vector3d o = new Vector3d(0.31, 0.17, 95.3), n = new Vector3d(0.3, 0.2, 0.9).Normalized; var bo = new ExactMeshBoolean(g.Mesh, HalfSpace(g.Mesh.GetBounds(), o, n), ExactMeshBoolean.Operations.Intersection); bo.Compute();
            var c = ColumnOracle.CheckCut(bo.Result, g.Mesh, o, n, 400, 9, 1e-6); Expect("cut-oracle-" + g.Kind, c.Bad == 0 && c.Unbalanced == 0 && c.ColumnVolume > 0, new { c.Bad, c.WorstM });
            var bad = ColumnOracle.CheckCut(bo.Result, g.Mesh, o + 0.01 * n, n, 400, 9, 1e-3); Expect("cut-1cm-is-seen-" + g.Kind, bad.Bad > 50, new { bad.Bad, bad.WorstM });
            // without its cap the cut is open (lines that do not close), and a vertical plane is judged by the side of the lines along it
            var open = new DMesh3(g.Mesh); new MeshPlaneCut(open, o, n).Cut(); var oc = ColumnOracle.CheckCut(open, g.Mesh, o, n, 400, 9, 1e-3); Expect("cut-open-is-seen-" + g.Kind, oc.Unbalanced > 50 && Clean(open) != "", new { oc.Unbalanced });
            Vector3d ov = new Vector3d(0.31, 0, 0), nv = Vector3d.AxisX; var ve = PlainCut(g.Mesh, ov, nv, out _); var vr = ColumnOracle.CheckCut(ve, g.Mesh, ov, nv, 400, 9, 1e-3); int sideways = ColumnOracle.CheckCut(ve, g.Mesh, ov, nv, 400, 9, 1e-3, onlyAlong: true).Columns, wrongSide = ColumnOracle.CheckCut(ve, g.Mesh, ov, -nv, 400, 9, 1e-3, onlyAlong: true).Bad;
            Expect("cut-lines-along-the-plane-" + g.Kind, vr.Bad == 0 && vr.Unbalanced == 0 && sideways > 700 && wrongSide > 500, new { vr.Bad, sideways, wrongSide });
            if (g.Kind == "hollow") { var lost = ColumnOracle.CheckCut(bo.Result, g.Plain, o, n, 400, 9, 1e-3); Expect("cut-lost-hollow-is-seen", lost.Bad > 50, new { lost.Bad, lost.WorstM }); }
        }
        // two cubes' faces in the plane: a cut through a box at half its height has a known volume
        var box = PlainCut(BoxMesh(BoxPts(0, 0, 0, 4, 4, 4)), new Vector3d(0, 0, 1), Vector3d.AxisZ, out _); Expect("cut-box", Math.Abs(Vol(box) - 16) < 1e-12 && Clean(box) == "", new { vol = Vol(box) });
    }
}

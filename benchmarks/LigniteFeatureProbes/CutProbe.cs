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
            foreach (int side in new[] { 1, -1 }) { var r = CutCase(g, name, o, side * n0); if (double.IsNaN(r)) both = false; else sum += r; }
            Row(new { kind = "cut-sum", g.Id, g.Class, ground = g.Kind, plane = name, both, missing = Math.Abs(sum - total), total });
        }
    }

    static DMesh3 PlainCut(DMesh3 mesh, Vector3d o, Vector3d n, out string note)
    {
        var m = new DMesh3(mesh); var c = new MeshPlaneCut(m, o, n);
        try { c.Cut(); note = (c.CutLoopsFailed ? "loops-failed " : "") + (c.FoundOpenSpans ? "open-spans " : "") + (c.FillHoles() ? "" : "fill-failed "); } catch (Exception e) { note = "throws " + e.GetType().Name; }
        return m;
    }

    static double CutCase(Ground g, string plane, Vector3d o, Vector3d n)
    {
        var sw = Stopwatch.StartNew(); var m = PlainCut(g.Mesh, o, n, out string note); double ms = sw.Elapsed.TotalMilliseconds;
        string clean = m.TriangleCount == 0 ? "" : Clean(m); var c = ColumnOracle.CheckCut(m, g.Mesh, o, n, 300, 9, 1e-3); double v = m.TriangleCount == 0 ? 0 : Vol(m);
        var big = PlainCut(Scaled(g.Mesh, 8), o * 8, n, out _); var half = HalfSpace(g.Mesh.GetBounds(), o, n);
        var bo = new ExactMeshBoolean(g.Mesh, half, ExactMeshBoolean.Operations.Intersection) { SafeRounding = true }; sw.Restart(); bool exact = bo.Compute(); double exactMs = sw.Elapsed.TotalMilliseconds;
        Row(new { kind = "cut", g.Id, g.Class, ground = g.Kind, plane, up = n.z > 0 || n.x > 0, note, clean, bad = c.Bad, worst = c.WorstM, unbalanced = c.Unbalanced, c.Columns, at = c.Bad > 0 ? c.WorstAt : "", ms = Math.Round(ms), inTris = g.Mesh.TriangleCount, tris = m.TriangleCount,
            vol = v, exactVol = exact && bo.Result != null ? Vol(bo.Result) : double.NaN, exactStatus = bo.Status + (exact && bo.Result.TriangleCount > 0 ? " " + Clean(bo.Result) : ""), exactMs = Math.Round(exactMs), scaleBits = SameBits(m, big, 8) });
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
            if (g.Kind == "hollow") { var lost = ColumnOracle.CheckCut(bo.Result, g.Plain, o, n, 400, 9, 1e-3); Expect("cut-lost-hollow-is-seen", lost.Bad > 50, new { lost.Bad, lost.WorstM }); }
        }
        // two cubes' faces in the plane: a cut through a box at half its height has a known volume
        var box = PlainCut(BoxMesh(BoxPts(0, 0, 0, 4, 4, 4)), new Vector3d(0, 0, 1), Vector3d.AxisZ, out _); Expect("cut-box", Math.Abs(Vol(box) - 16) < 1e-12 && Clean(box) == "", new { vol = Vol(box) });
    }
}

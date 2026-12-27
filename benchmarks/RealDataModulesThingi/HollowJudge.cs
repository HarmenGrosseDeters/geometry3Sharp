// Run branch only: what the walls that MeshAutoRepair keeps as hollow spaces look like. Shape only: distances, sizes, equal parts and what lies inside, counted by ray parity; the direction of a wall is not asked
using System; using System.Collections.Generic; using System.Linq; using g3; using gs;
static class HollowJudge
{
    public sealed class Wall { public int tris, holds, holdsOther; public double void_share, thin10, thin50, thin90, touch, thick_abs50, vol_rel; public bool twin, twinIn; public int deep, beside; public double cx, cy, cz; }
    static double Vol(DMesh3 m) { double v = 0; Vector3d a = default, b = default, c = default, o = m.CachedBounds.Center; foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref a, ref b, ref c); v += (a - o).Dot((b - o).Cross(c - o)); } return v / 6; }
    static double Area(DMesh3 m) => m.TriangleIndices().Sum(t => m.GetTriArea(t));
    static bool Inside(DMeshAABBTree3 t, Vector3d p) {      // (three rays, the majority)
        int yes = 0;
        foreach (var d in new[] { new Vector3d(0.577, 0.211, 0.789), new Vector3d(-0.31, 0.83, 0.46), new Vector3d(0.12, -0.52, -0.84) }) { int hits = 0; var l = new List<int>(); hits = t.FindAllHitTriangles(new Ray3d(p, d.Normalized), l); if (hits % 2 == 1) yes++; }
        return yes >= 2; }
    static Vector3d Mid(DMesh3 m, int t) => m.GetTriCentroid(t);
    // the classes registered on #1786 before the run
    public static string Class(Wall w) =>
        w.void_share >= 0 && w.void_share < 1e-4 ? "dust" : w.twin ? "suspect-twin" : w.touch < 0.1 && w.thin50 < 0.004 ? "suspect-gap" : w.holdsOther > 0 ? "hollow-holds-a-part" : w.beside > 0 ? "open-parts-beside" :
        w.touch >= 0.1 ? "hollow-touching-wall" : w.thin90 < 2 * w.thin10 || w.thin90 < 0.03 ? "hollow-even-wall" : "open";
    // keep and fill are the same triangles; the kept walls are those that run the other way
    public static List<Wall> Judge(DMesh3 keep, DMesh3 fill, List<DMesh3> wallsOut = null)
    {
        var res = new List<Wall>(); var cc = new MeshConnectedComponents(keep); cc.FindConnectedT();
        var parts = new List<DMesh3>(); var kept = new List<bool>();
        foreach (var c in cc.Components) { int t = c.Indices[0]; Vector3d n = keep.GetTriNormal(t), o = fill.GetTriNormal(t); kept.Add(n.Dot(o) < 0); parts.Add(new DSubmesh3(keep, c.Indices).SubMesh); }
        var trees = parts.Select(p => new DMeshAABBTree3(p, true)).ToArray(); double[] vol = parts.Select(p => Math.Abs(Vol(p))).ToArray(), area = parts.Select(Area).ToArray();
        for (int i = 0; i < parts.Count; ++i) {
            if (!kept[i]) continue;
            DMesh3 w = parts[i]; var r = new Wall { tris = w.TriangleCount }; double size = w.CachedBounds.DiagonalLength;
            Vector3d ctr = w.CachedBounds.Center; r.cx = ctr.x; r.cy = ctr.y; r.cz = ctr.z;
            // 300 points, by area
            var ids = w.TriangleIndices().ToArray(); var rnd = new Random(7); var pts = new List<Vector3d>(); double at = 0, step = area[i] / 300, next = step * rnd.NextDouble();
            foreach (int t in ids) { at += w.GetTriArea(t); while (next < at) { double u = rnd.NextDouble(), v = rnd.NextDouble(); if (u + v > 1) { u = 1 - u; v = 1 - v; } Vector3d a = default, b = default, c = default; w.GetTriVertices(t, ref a, ref b, ref c); pts.Add(a + u * (b - a) + v * (c - a)); next += step; } }
            var d = pts.Select(p => { double best = double.MaxValue; for (int j = 0; j < parts.Count; ++j) if (j != i && parts[j].CachedBounds.Distance(p) < best) { int q = trees[j].FindNearestTriangle(p, best); if (q >= 0) best = Math.Min(best, Math.Sqrt(MeshQueries.TriDistanceSqr(parts[j], q, p))); } return best; }).OrderBy(x => x).ToArray();
            if (d.Length > 0) { r.thin10 = d[d.Length / 10] / size; r.thin50 = d[d.Length / 2] / size; r.thin90 = d[d.Length * 9 / 10] / size; r.touch = d.Count(x => x < 1e-4 * size) / (double)d.Length; r.thick_abs50 = d[d.Length / 2]; }
            int bodyAt = -1; double body = double.MaxValue; Vector3d probe = pts.Count > 0 ? pts[pts.Count / 2] : ctr;
            for (int j = 0; j < parts.Count; ++j) { if (j == i) continue;
                if (parts[j].CachedBounds.Contains(probe) && Inside(trees[j], probe)) { r.deep++; if (!kept[j] && vol[j] < body) { body = vol[j]; bodyAt = j; } }
                if (w.CachedBounds.Contains(parts[j].CachedBounds) && Inside(trees[i], Mid(parts[j], parts[j].TriangleIndices().First()))) { if (kept[j]) r.holds++; else r.holdsOther++; }
                if (vol[i] > 0 && Math.Abs(vol[j] / vol[i] - 1) < 1e-4 && Math.Abs(area[j] / area[i] - 1) < 1e-4) { if (kept[j]) r.twinIn = true; else r.twin = true; } }
            if (bodyAt >= 0)      // (other parts in the same body that run as it does and lie outside this wall)
                for (int j = 0; j < parts.Count; ++j)
                    if (j != i && j != bodyAt && !kept[j] && vol[j] < body && parts[bodyAt].CachedBounds.Contains(parts[j].CachedBounds.Center)) { Vector3d q = Mid(parts[j], parts[j].TriangleIndices().First()); if (Inside(trees[bodyAt], q) && !Inside(trees[i], q)) r.beside++; }
            r.void_share = body == double.MaxValue ? -1 : vol[i] / body; r.vol_rel = vol[i] / Math.Pow(size, 3); res.Add(r); wallsOut?.Add(w); }
        return res;
    }
}

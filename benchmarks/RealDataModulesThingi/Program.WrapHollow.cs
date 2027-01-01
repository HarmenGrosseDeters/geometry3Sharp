// Module wraphollow (#4708): does a finer alpha turn a wrap that is filled at the coarse alpha of the former default (1/20 of the diagonal, offset 1/600) into a hollow shell, and how wide is the opening it goes through?
// One case = one model. Wraps at 1/20 (the default until #4708 made it finer), 1/30, 1/50, 1/70 and 1/100 (offset 1/3000 for all but the first), and 1/100 with MeshAlphaWrap.SkipNearFacets.
// Judge: random points inside the wrap at 1/20 (HollowPoints of them) that the model surrounds (at least 90 % of 64 directions hit it). hollow_<n> = share of those points outside the wrap at 1/n.
// A wrap "turned hollow" has a share of at least 0.5, "partly" of at least 0.1. emptied_<n> is the same share over all points inside the wrap at 1/20;
// with few surrounded points (enclosed = 0) the model is open or flat, and a high emptied_<n> means that the wrap at 1/20 was a filled hull around sheets.
// The first alpha that is hollow bounds the opening: a ball of radius alpha fits through. Also per wrap: triangles, time, lost visible surface.
// Canary, first in every case: a closed box stays filled at 1/100, a box with a window 0.04 diagonals wide is filled at 1/30 (ball 0.067 wide) and hollow at 1/100 (ball 0.02 wide); else defect canary.
// Defects: status (a wrap failed), not_clean, near_differs (value: |hollow_100 - hollow_100r| > 0.1), near_lost (value: lost surface more than 0.003 above that without the option).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

static partial class Program
{
    const int HollowPoints = 2000;

    static DMesh3 HollowBox(bool window)
    {
        // an open box of single sheets, 6 x 6 x 6, its lid with a square window of width w (none: closed)
        double w = window ? 0.04 * 6 * Math.Sqrt(3) : 0, lo = 3 - w / 2, hi = 3 + w / 2;
        var m = new DMesh3();
        Action<Vector3d, Vector3d, Vector3d, Vector3d> quad = (a, b, c, d) => {
            int i = m.AppendVertex(a), j = m.AppendVertex(b), k = m.AppendVertex(c), l = m.AppendVertex(d);
            m.AppendTriangle(i, j, k); m.AppendTriangle(i, k, l);
        };
        quad(new Vector3d(0, 0, 0), new Vector3d(0, 6, 0), new Vector3d(6, 6, 0), new Vector3d(6, 0, 0));
        quad(new Vector3d(0, 0, 0), new Vector3d(6, 0, 0), new Vector3d(6, 0, 6), new Vector3d(0, 0, 6));
        quad(new Vector3d(6, 0, 0), new Vector3d(6, 6, 0), new Vector3d(6, 6, 6), new Vector3d(6, 0, 6));
        quad(new Vector3d(6, 6, 0), new Vector3d(0, 6, 0), new Vector3d(0, 6, 6), new Vector3d(6, 6, 6));
        quad(new Vector3d(0, 6, 0), new Vector3d(0, 0, 0), new Vector3d(0, 0, 6), new Vector3d(0, 6, 6));
        Action<double, double, double, double> lid = (x0, y0, x1, y1) => { if (x1 > x0 && y1 > y0) quad(new Vector3d(x0, y0, 6), new Vector3d(x1, y0, 6), new Vector3d(x1, y1, 6), new Vector3d(x0, y1, 6)); };
        lid(0, 0, 6, lo); lid(0, hi, 6, 6); lid(0, lo, lo, hi); lid(hi, lo, 6, hi);
        return m;
    }

    static MeshAlphaWrap HollowWrap(DMesh3 mesh, string n)
    {
        return new MeshAlphaWrap(mesh) { RelativeAlpha = double.Parse(n.TrimEnd('r'), ci), RelativeOffset = n == "20" ? 600 : 3000, SkipNearFacets = n == "100r", MeasureLostSurface = true };
    }

    // of the surrounded points inside wraps[0]: how many lie outside each wrap (null: not measured)
    static int[] HollowCounts(DMesh3 mesh, List<DMesh3> wraps, ulong seed, out int inside, out int enclosed, out int[] emptied)
    {
        var trees = wraps.ConvertAll(r => r == null ? null : new DMeshAABBTree3(r, true));
        var tree = new DMeshAABBTree3(mesh, true);
        var box = wraps[0].CachedBounds;
        var rng = new Rng(seed);
        inside = enclosed = 0;
        var gone = new int[wraps.Count];
        emptied = new int[wraps.Count];
        var outside = new bool[wraps.Count];
        for (int k = 0; k < 40 * HollowPoints && inside < HollowPoints; ++k) {
            var p = new Vector3d(box.Min.x + rng.Uniform() * box.Width, box.Min.y + rng.Uniform() * box.Height, box.Min.z + rng.Uniform() * box.Depth);
            if (Math.Abs(trees[0].FastWindingNumber(p)) < 0.5) continue;
            inside++;
            for (int n = 1; n < wraps.Count; ++n) if (outside[n] = trees[n] != null && Math.Abs(trees[n].FastWindingNumber(p)) < 0.5) emptied[n]++;
            int miss = 0;
            for (int i = 0; i < 64 && miss <= 6; ++i) {
                double z = 1 - (2 * i + 1) / 64.0, r = Math.Sqrt(1 - z * z), a = i * Math.PI * (3 - Math.Sqrt(5));
                if (tree.FindNearestHitTriangle(new Ray3d(p, new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z), true)) == DMesh3.InvalidID) miss++;
            }
            if (miss > 6) continue;
            enclosed++;
            for (int n = 1; n < wraps.Count; ++n) if (outside[n]) gone[n]++;
        }
        return gone;
    }

    static bool HollowCanary()
    {
        foreach (bool window in new[] { false, true }) {
            DMesh3 m = HollowBox(window);
            var wraps = new List<DMesh3>();
            foreach (string n in new[] { "20", "30", "100", "100r" }) { var w = HollowWrap(m, n); if (!w.Compute()) return false; wraps.Add(w.Result); }
            int[] gone = HollowCounts(m, wraps, 1, out _, out int enclosed, out _);
            if (enclosed < HollowPoints / 2 || gone[1] > 0.1 * enclosed) return false;
            for (int n = 2; n < 4; ++n) if (window ? gone[n] < 0.8 * enclosed : gone[n] > 0.1 * enclosed) return false;
        }
        return true;
    }

    static void WrapHollow(DMesh3 mesh, double diag, ulong seed)
    {
        if (!HollowCanary()) { defects["canary"] = 1; return; }
        int open = 0;
        foreach (int e in mesh.EdgeIndices()) if (mesh.IsBoundaryEdge(e)) open++;
        row["open_edges"] = open;
        var names = new[] { "20", "30", "50", "70", "100", "100r" };
        var wraps = new List<DMesh3>(); var lost = new List<double>();
        foreach (string n in names) {
            MeshAlphaWrap w = HollowWrap(mesh, n);
            var sw = Stopwatch.StartNew();
            bool ok = w.Compute();
            row["ms_" + n] = sw.ElapsedMilliseconds;     // (with the measure of the lost surface)
            if (!ok) { row["status_" + n] = w.Status.ToString(); defects["status"] = 1; wraps.Add(null); lost.Add(double.NaN); continue; }
            if (MeshRobustRepair.NotCleanReason(w.Result) != "") defects["not_clean"] = 1;
            row["tris_" + n] = w.Result.TriangleCount; row["lost_" + n] = w.LostSurfaceShare;
            wraps.Add(w.Result); lost.Add(w.LostSurfaceShare);
        }
        if (wraps[0] == null) return;
        int[] gone = HollowCounts(mesh, wraps, seed, out int inside, out int enclosed, out int[] emptied);
        row["points"] = inside;
        for (int n = 1; n < names.Length; ++n) if (wraps[n] != null && inside > 0) row["emptied_" + names[n]] = emptied[n] / (double)inside;
        if (enclosed < HollowPoints / 50) enclosed = 0;
        row["enclosed"] = enclosed;
        if (lost[5] > lost[4] + 0.003) defects["near_lost"] = lost[5] - lost[4];
        if (enclosed == 0) return;
        for (int n = 1; n < names.Length; ++n) if (wraps[n] != null) row["hollow_" + names[n]] = gone[n] / (double)enclosed;
        double d = Math.Abs(gone[4] - gone[5]) / (double)enclosed;
        if (wraps[4] != null && wraps[5] != null && d > 0.1) defects["near_differs"] = d;
    }
}

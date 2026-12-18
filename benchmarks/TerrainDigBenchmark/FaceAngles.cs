using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;

/// <summary>
/// Single-face angle statistics of a terrain, the same code for the real DGM and for the demo's cut faces (docs: reports/lignite-face-angle/pre-registration-single-faces.md):
/// from every steep cell the steepest descent is walked, and the steepest stretch of a given drop h on that descent is the face angle of the path.
/// </summary>
static class FaceAngles
{
    static double Q(List<double> s, double p) => s.Count == 0 ? double.NaN : s[Math.Min(s.Count - 1, (int)(p * s.Count))];

    public static string Describe(List<double> l) { l.Sort(); return l.Count == 0 ? "n=0" : FormattableString.Invariant($"n={l.Count} p10 {Q(l, .1):F1} p25 {Q(l, .25):F1} p50 {Q(l, .5):F1} p75 {Q(l, .75):F1} p90 {Q(l, .9):F1}"); }

    /// <summary> per-path steepest stretch angles for each height in <paramref name="heights"/>; <paramref name="include"/> selects the start cells </summary>
    public static List<double>[] Measure(DgmTileStore store, double[] heights, Func<double, double, bool> include, double stride = 4.0, List<(double x, double y, double a, double sEnd)> log = null)
    {
        var res = heights.Select(_ => new List<double>()).ToArray();
        double w = store.WidthMetres, hh = store.HeightMetres;
        var zs = new List<double>(); var ss = new List<double>();
        for (double x0 = 100; x0 < w - 100; x0 += stride)
            for (double y0 = 100; y0 < hh - 100; y0 += stride) {
                double gx0 = (store.SampleHeight(x0 + 4, y0) - store.SampleHeight(x0 - 4, y0)) / 8.0, gy0 = (store.SampleHeight(x0, y0 + 4) - store.SampleHeight(x0, y0 - 4)) / 8.0;
                if (Math.Atan(Math.Sqrt(gx0 * gx0 + gy0 * gy0)) * 180 / Math.PI <= 20) continue;
                if (include != null && !include(x0, y0)) continue;
                double x = x0, y = y0, s = 0; int flat = 0;
                zs.Clear(); ss.Clear(); zs.Add(store.SampleHeight(x, y)); ss.Add(0);
                for (int i = 0; i < 400; ++i) {
                    double gx = (store.SampleHeight(x + 1, y) - store.SampleHeight(x - 1, y)) / 2.0, gy = (store.SampleHeight(x, y + 1) - store.SampleHeight(x, y - 1)) / 2.0;
                    double g = Math.Sqrt(gx * gx + gy * gy); if (g < 1e-3) break;
                    if (Math.Atan(g) * 180 / Math.PI < 10) { if (++flat >= 20) break; } else flat = 0;
                    x -= gx / g; y -= gy / g; s += 1.0;
                    zs.Add(store.SampleHeight(x, y)); ss.Add(s);
                }
                if (zs[0] - zs[zs.Count - 1] < 20.0) continue;
                for (int k = 0; k < heights.Length; ++k) {
                    double h = heights[k], best = -1; int j = 0;
                    for (int i = 0; i < zs.Count; ++i) {
                        if (j < i) j = i;
                        while (j < zs.Count && zs[i] - zs[j] < h) ++j;
                        if (j >= zs.Count) break;
                        double a = Math.Atan(h / Math.Max(1.0, ss[j] - ss[i])) * 180 / Math.PI; if (a > best) best = a;
                    }
                    if (best >= 0) { res[k].Add(best); if (log != null && k == heights.Length - 1 && best > 60) log.Add((x0, y0, best, ss[ss.Count - 1])); }
                }
            }
        return res;
    }
}

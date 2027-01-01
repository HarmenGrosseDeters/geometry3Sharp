// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

/// <summary>
/// Five task-level UV quality measures shared across all atlas tools (benchmarks/UVAtlasBenchmark only, not library code):
///   1. Texture fidelity (main): bake a 3D RGB sinusoidal pattern (wavelength = diag / 100) into a 1024 x 1024 texture,
///      fill padding/empty texels identically via exact 2D squared-Euclidean distance transform, and sample back with
///      bilinear filtering at the same 100,000 area-weighted random surface points (fixed seed 20261230).
///   2. Visible seams: interior input edges (no open borders) cut by the atlas, 3D length / sqrt(area), split by
///      dihedral angle (> 30 deg hidden vs <= 30 deg visible).
///   3. Split flat faces: connected non-degenerate triangle regions across interior edges with dihedral <= 0.1 deg and
///      area > 0.1% of total surface area; count how many span > 1 atlas chart and average charts per region.
///   4. Worst distortion (p95 by surface area): per-triangle 2x2 Jacobian SVD singular values (sigma1/sigma2 and
///      symmetric area scale max(a/m, m/a) relative to the area-weighted median area scale m).
///   5. Sharpness: per-triangle texel density relative to a zero-waste uniform map (U_t * totalArea / A_t);
///      area-weighted median (p50) and worst 5% (p05, lower = blurrier).
/// </summary>
public static class UvQualityMeasures
{
    public const int DefaultResolution = 1024;
    public const int DefaultPaddingPx = 4;
    public const int DefaultSampleCount = 100000;
    public const int SampleSeed = 20261230;
    public const double HiddenSeamDeg = 30.0;
    public const double FlatDihedralDeg = 0.1;
    public const double FlatMinAreaShare = 0.001;

    static Vector3d PatternColor(Vector3d p, Vector3d origin, double k)
    {
        double x = p.x - origin.x;
        double y = p.y - origin.y;
        double z = p.z - origin.z;
        double r = 0.5 + 0.25 * Math.Sin(k * x) + 0.25 * Math.Sin(k * (0.6 * y + 0.8 * z));
        double g = 0.5 + 0.25 * Math.Sin(k * y) + 0.25 * Math.Sin(k * (0.6 * z + 0.8 * x));
        double b = 0.5 + 0.25 * Math.Sin(k * z) + 0.25 * Math.Sin(k * (0.6 * x + 0.8 * y));
        return new Vector3d(r, g, b);
    }

    // Felzenszwalb & Huttenlocher (2012) exact 1D squared Euclidean distance transform in O(n).
    static void Edt1D(double[] f, int n, int[] v, double[] z, double[] dOut, int[] argOut)
    {
        int k = 0;
        v[0] = 0;
        z[0] = double.NegativeInfinity;
        z[1] = double.PositiveInfinity;
        for (int q = 1; q < n; ++q) {
            if (double.IsPositiveInfinity(f[q]))
                continue;
            if (double.IsPositiveInfinity(f[v[k]])) {
                v[k] = q;
                continue;
            }
            double s;
            while (true) {
                int r = v[k];
                s = ((f[q] + (double)q * q) - (f[r] + (double)r * r)) / (2.0 * (q - r));
                if (s > z[k])
                    break;
                k--;
                if (k < 0) {
                    k = 0;
                    break;
                }
            }
            k++;
            v[k] = q;
            z[k] = s;
            z[k + 1] = double.PositiveInfinity;
        }
        k = 0;
        for (int q = 0; q < n; ++q) {
            while (z[k + 1] < q)
                k++;
            int r = v[k];
            if (double.IsPositiveInfinity(f[r])) {
                dOut[q] = double.PositiveInfinity;
                argOut[q] = -1;
            } else {
                double dx = q - r;
                dOut[q] = dx * dx + f[r];
                argOut[q] = r;
            }
        }
    }

    // Exact 2D nearest-filled-texel padding fill (Voronoi propagation using squared Euclidean distance).
    static void FillPaddingExactEDT(double[] texR, double[] texG, double[] texB, bool[] filled, int res)
    {
        int n2 = res * res;
        var rowDist = new double[n2];
        var rowArgX = new int[n2];
        var f = new double[res];
        var dOut = new double[res];
        var argOut = new int[res];
        var v = new int[res];
        var z = new double[res + 1];

        // Pass 1: horizontal 1D EDT per row
        for (int y = 0; y < res; ++y) {
            int rb = y * res;
            bool any = false;
            for (int x = 0; x < res; ++x) {
                if (filled[rb + x]) { f[x] = 0.0; any = true; }
                else f[x] = double.PositiveInfinity;
            }
            if (!any) {
                for (int x = 0; x < res; ++x) { rowDist[rb + x] = double.PositiveInfinity; rowArgX[rb + x] = -1; }
                continue;
            }
            Edt1D(f, res, v, z, dOut, argOut);
            for (int x = 0; x < res; ++x) {
                rowDist[rb + x] = dOut[x];
                rowArgX[rb + x] = argOut[x];
            }
        }

        // Pass 2: vertical 1D EDT per column -> copy color of nearest filled texel (rowArgX[y0, x], y0)
        var newR = new double[n2];
        var newG = new double[n2];
        var newB = new double[n2];
        for (int x = 0; x < res; ++x) {
            bool any = false;
            for (int y = 0; y < res; ++y) {
                double d = rowDist[y * res + x];
                f[y] = d;
                if (!double.IsPositiveInfinity(d)) any = true;
            }
            if (!any) continue;
            Edt1D(f, res, v, z, dOut, argOut);
            for (int y = 0; y < res; ++y) {
                int idx = y * res + x;
                if (filled[idx]) {
                    newR[idx] = texR[idx];
                    newG[idx] = texG[idx];
                    newB[idx] = texB[idx];
                } else {
                    int y0 = argOut[y];
                    if (y0 >= 0) {
                        int x0 = rowArgX[y0 * res + x];
                        if (x0 >= 0) {
                            int src = y0 * res + x0;
                            newR[idx] = texR[src];
                            newG[idx] = texG[src];
                            newB[idx] = texB[src];
                        }
                    }
                }
            }
        }
        Array.Copy(newR, texR, n2);
        Array.Copy(newG, texG, n2);
        Array.Copy(newB, texB, n2);
    }

    static double SampleBilinear(double[] tex, int res, double u, double v)
    {
        double fx = u * res - 0.5;
        double fy = v * res - 0.5;
        int x0 = (int)Math.Floor(fx);
        int y0 = (int)Math.Floor(fy);
        double tx = fx - x0;
        double ty = fy - y0;
        int ix0 = Math.Clamp(x0, 0, res - 1);
        int ix1 = Math.Clamp(x0 + 1, 0, res - 1);
        int iy0 = Math.Clamp(y0, 0, res - 1);
        int iy1 = Math.Clamp(y0 + 1, 0, res - 1);
        double c00 = tex[iy0 * res + ix0];
        double c10 = tex[iy0 * res + ix1];
        double c01 = tex[iy1 * res + ix0];
        double c11 = tex[iy1 * res + ix1];
        double c0 = c00 + tx * (c10 - c00);
        double c1 = c01 + tx * (c11 - c01);
        return c0 + ty * (c1 - c0);
    }

    static double WeightedPercentile(List<(double val, double w)> items, double p)
    {
        if (items.Count == 0) return double.NaN;
        items.Sort((a, b) => a.val.CompareTo(b.val));
        double total = 0;
        for (int i = 0; i < items.Count; ++i) total += items[i].w;
        if (!(total > 0)) return double.NaN;
        double target = p * total;
        double acc = 0;
        for (int i = 0; i < items.Count; ++i) {
            acc += items[i].w;
            if (acc >= target) return items[i].val;
        }
        return items[items.Count - 1].val;
    }

    static int[] AtlasChartsByFace(DMesh3 atlasMesh)
    {
        int n = atlasMesh.MaxTriangleID;
        var parent = new int[n];
        for (int i = 0; i < n; ++i) parent[i] = i;
        int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        foreach (int eid in atlasMesh.EdgeIndices()) {
            Index2i et = atlasMesh.GetEdgeT(eid);
            if (et.a >= 0 && et.b >= 0) {
                int ra = Find(et.a), rb = Find(et.b);
                if (ra != rb) parent[ra] = rb;
            }
        }
        var rootId = new Dictionary<int, int>();
        var res = new int[atlasMesh.TriangleCount];
        int k = 0;
        foreach (int tid in atlasMesh.TriangleIndices()) {
            int r = Find(tid);
            if (!rootId.TryGetValue(r, out int cid)) rootId[r] = cid = rootId.Count;
            res[k++] = cid;
        }
        return res;
    }

    static Vector3d TriNormal(DMesh3 m, int tid, out double area)
    {
        Index3i f = m.GetTriangle(tid);
        Vector3d a = m.GetVertex(f.a), b = m.GetVertex(f.b), c = m.GetVertex(f.c);
        Vector3d cr = (b - a).Cross(c - a);
        double len = cr.Length;
        area = 0.5 * len;
        return len > 0 ? cr / len : Vector3d.Zero;
    }

    /// <summary> Input geometry classification fields (independent of any UV map). </summary>
    public static Dictionary<string, object> InputGeometryStats(DMesh3 input)
    {
        double totalArea = 0;
        var nrm = new Vector3d[input.MaxTriangleID];
        var area = new double[input.MaxTriangleID];
        foreach (int t in input.TriangleIndices()) {
            nrm[t] = TriNormal(input, t, out area[t]);
            totalArea += area[t];
        }
        double cosFlat = Math.Cos(FlatDihedralDeg * Math.PI / 180.0);
        double cosSharp = Math.Cos(HiddenSeamDeg * Math.PI / 180.0);

        double sharpLen = 0;
        foreach (int eid in input.EdgeIndices()) {
            Index2i et = input.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID) continue;
            if (area[et.a] <= 0 || area[et.b] <= 0) continue;
            if (nrm[et.a].Dot(nrm[et.b]) < cosSharp) {
                Index2i ev = input.GetEdgeV(eid);
                sharpLen += input.GetVertex(ev.a).Distance(input.GetVertex(ev.b));
            }
        }
        var vis = new bool[input.MaxTriangleID];
        double flatAreaSum = 0;
        int flatRegionCount = 0;
        foreach (int seed in input.TriangleIndices()) {
            if (area[seed] <= 0 || vis[seed]) continue;
            var st = new Stack<int>();
            st.Push(seed); vis[seed] = true;
            double ra = 0;
            while (st.Count > 0) {
                int u = st.Pop();
                ra += area[u];
                Index3i te = input.GetTriEdges(u);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = input.GetEdgeT(te[j]);
                    if (et.b == DMesh3.InvalidID) continue;
                    int v = et.a == u ? et.b : et.a;
                    if (area[v] <= 0 || vis[v]) continue;
                    if (nrm[u].Dot(nrm[v]) >= cosFlat) { vis[v] = true; st.Push(v); }
                }
            }
            if (totalArea > 0 && ra > FlatMinAreaShare * totalArea) {
                flatAreaSum += ra;
                flatRegionCount++;
            }
        }
        double sqrtA = totalArea > 0 ? Math.Sqrt(totalArea) : 1.0;
        return new Dictionary<string, object> {
            ["geom_flat_regions"] = flatRegionCount,
            ["geom_flat_area_share"] = totalArea > 0 ? flatAreaSum / totalArea : 0.0,
            ["geom_sharp_rel"] = sharpLen / sqrtA,
            ["geom_class"] = ((totalArea > 0 && flatAreaSum / totalArea >= 0.30) || (sharpLen / sqrtA >= 3.0)) ? "technical" : "organic"
        };
    }

    public static Dictionary<string, object> Compute(DMesh3 input, UvEvaluation.Atlas atlas, int res = DefaultResolution, int samples = DefaultSampleCount)
    {
        var outD = new Dictionary<string, object>();
        DMesh3 am = atlas.Mesh;
        var inTids = input.TriangleIndices().ToArray();
        var amTids = am.TriangleIndices().ToArray();
        if (inTids.Length == 0 || inTids.Length != amTids.Length)
            return outD;

        AxisAlignedBox3d box = input.GetBounds();
        double diag = box.Diagonal.Length;
        if (!(diag > 0)) return outD;
        double lambda = diag / 100.0;
        double kWave = 2.0 * Math.PI / lambda;
        Vector3d origin = box.Min;

        var nrm = new Vector3d[input.MaxTriangleID];
        var triArea = new double[input.MaxTriangleID];
        var idxOfInTid = new Dictionary<int, int>(inTids.Length);
        double totalArea = 0;
        var cdf = new double[inTids.Length];
        for (int i = 0; i < inTids.Length; ++i) {
            int t = inTids[i];
            idxOfInTid[t] = i;
            nrm[t] = TriNormal(input, t, out triArea[t]);
            totalArea += triArea[t];
            cdf[i] = totalArea;
        }
        if (!(totalArea > 0)) return outD;
        double sqrtA = Math.Sqrt(totalArea);

        // Align atlas triangle corner UVs to input triangle corner order (handles cyclic shifts and winding swaps
        // produced by external drivers such as xatlas_driver).
        var faceU0 = new Vector2d[inTids.Length];
        var faceU1 = new Vector2d[inTids.Length];
        var faceU2 = new Vector2d[inTids.Length];
        int[][] perms = {
            new[] { 0, 1, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 },
            new[] { 0, 2, 1 }, new[] { 2, 1, 0 }, new[] { 1, 0, 2 }
        };
        for (int i = 0; i < inTids.Length; ++i) {
            Index3i fi = input.GetTriangle(inTids[i]);
            Index3i fa = am.GetTriangle(amTids[i]);
            Vector3d p0 = input.GetVertex(fi.a), p1 = input.GetVertex(fi.b), p2 = input.GetVertex(fi.c);
            Vector3d q0 = am.GetVertex(fa.a), q1 = am.GetVertex(fa.b), q2 = am.GetVertex(fa.c);
            Vector2d uv0 = atlas.UV[fa.a], uv1 = atlas.UV[fa.b], uv2 = atlas.UV[fa.c];
            Vector3d[] qs = { q0, q1, q2 };
            Vector2d[] uvs = { uv0, uv1, uv2 };
            double bestD2 = double.PositiveInfinity;
            int bestP = 0;
            for (int pi = 0; pi < 6; ++pi) {
                int[] pm = perms[pi];
                double d2 = p0.DistanceSquared(qs[pm[0]]) + p1.DistanceSquared(qs[pm[1]]) + p2.DistanceSquared(qs[pm[2]]);
                if (d2 < bestD2) { bestD2 = d2; bestP = pi; }
            }
            int[] bp = perms[bestP];
            faceU0[i] = uvs[bp[0]];
            faceU1[i] = uvs[bp[1]];
            faceU2[i] = uvs[bp[2]];
        }

        // --- 1. Texture fidelity ---
        int n2 = res * res;
        var texR = new double[n2];
        var texG = new double[n2];
        var texB = new double[n2];
        var filled = new bool[n2];
        int filledCount = 0;
        for (int i = 0; i < inTids.Length; ++i) {
            Index3i fi = input.GetTriangle(inTids[i]);
            Vector3d p0 = input.GetVertex(fi.a), p1 = input.GetVertex(fi.b), p2 = input.GetVertex(fi.c);
            Vector2d u0 = faceU0[i], u1 = faceU1[i], u2 = faceU2[i];
            double denom = (u1.x - u0.x) * (u2.y - u0.y) - (u1.y - u0.y) * (u2.x - u0.x);
            if (Math.Abs(denom) <= 1e-18) continue;
            double minU = Math.Min(u0.x, Math.Min(u1.x, u2.x));
            double maxU = Math.Max(u0.x, Math.Max(u1.x, u2.x));
            double minV = Math.Min(u0.y, Math.Min(u1.y, u2.y));
            double maxV = Math.Max(u0.y, Math.Max(u1.y, u2.y));
            int ix0 = Math.Max(0, (int)Math.Floor(minU * res - 0.5));
            int ix1 = Math.Min(res - 1, (int)Math.Ceiling(maxU * res - 0.5));
            int iy0 = Math.Max(0, (int)Math.Floor(minV * res - 0.5));
            int iy1 = Math.Min(res - 1, (int)Math.Ceiling(maxV * res - 0.5));
            double invD = 1.0 / denom;
            for (int iy = iy0; iy <= iy1; ++iy) {
                double py = (iy + 0.5) / res;
                int rb = iy * res;
                for (int ix = ix0; ix <= ix1; ++ix) {
                    double px = (ix + 0.5) / res;
                    double w1 = ((px - u0.x) * (u2.y - u0.y) - (py - u0.y) * (u2.x - u0.x)) * invD;
                    double w2 = ((u1.x - u0.x) * (py - u0.y) - (u1.y - u0.y) * (px - u0.x)) * invD;
                    double w0 = 1.0 - w1 - w2;
                    if (w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9) {
                        int idx = rb + ix;
                        if (!filled[idx]) {
                            Vector3d p = w0 * p0 + w1 * p1 + w2 * p2;
                            Vector3d col = PatternColor(p, origin, kWave);
                            texR[idx] = col.x; texG[idx] = col.y; texB[idx] = col.z;
                            filled[idx] = true;
                            filledCount++;
                        }
                    }
                }
            }
        }
        FillPaddingExactEDT(texR, texG, texB, filled, res);

        var rng = new Random(SampleSeed);
        var errs = new double[samples];
        double sumSq = 0;
        for (int s = 0; s < samples; ++s) {
            double rA = rng.NextDouble() * totalArea;
            int fi = Array.BinarySearch(cdf, rA);
            if (fi < 0) fi = ~fi;
            if (fi >= inTids.Length) fi = inTids.Length - 1;
            double r1 = Math.Sqrt(rng.NextDouble());
            double r2 = rng.NextDouble();
            double w0 = 1.0 - r1;
            double w1 = r1 * (1.0 - r2);
            double w2 = r1 * r2;
            Index3i ti = input.GetTriangle(inTids[fi]);
            Vector3d p = w0 * input.GetVertex(ti.a) + w1 * input.GetVertex(ti.b) + w2 * input.GetVertex(ti.c);
            Vector2d uv = w0 * faceU0[fi] + w1 * faceU1[fi] + w2 * faceU2[fi];
            Vector3d truth = PatternColor(p, origin, kWave);
            double sr = SampleBilinear(texR, res, uv.x, uv.y);
            double sg = SampleBilinear(texG, res, uv.x, uv.y);
            double sb = SampleBilinear(texB, res, uv.x, uv.y);
            double dr = sr - truth.x, dg = sg - truth.y, db = sb - truth.z;
            double e2 = (dr * dr + dg * dg + db * db) / 3.0;
            sumSq += e2;
            errs[s] = Math.Sqrt(e2);
        }
        Array.Sort(errs);
        outD["tex_res"] = res;
        outD["tex_filled_frac"] = (double)filledCount / n2;
        outD["tex_rms"] = Math.Sqrt(sumSq / samples);
        outD["tex_p95"] = errs[Math.Min(samples - 1, (int)(0.95 * samples))];

        // --- 2. Visible vs hidden seams (interior input edges only) ---
        double cosHidden = Math.Cos(HiddenSeamDeg * Math.PI / 180.0);
        double seamHidden = 0, seamVisible = 0;
        foreach (int eid in input.EdgeIndices()) {
            Index2i et = input.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID) continue; // skip open borders
            int i0 = idxOfInTid[et.a], i1 = idxOfInTid[et.b];
            Index3i fa = am.GetTriangle(amTids[i0]);
            Index3i fb = am.GetTriangle(amTids[i1]);
            int shared = 0;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b)
                    if (fa[a] == fb[b]) shared++;
            if (shared < 2) {
                Index2i ev = input.GetEdgeV(eid);
                double len = input.GetVertex(ev.a).Distance(input.GetVertex(ev.b));
                bool hidden = triArea[et.a] > 0 && triArea[et.b] > 0 && nrm[et.a].Dot(nrm[et.b]) < cosHidden;
                if (hidden) seamHidden += len;
                else seamVisible += len;
            }
        }
        outD["seam_hidden"] = seamHidden / sqrtA;
        outD["seam_visible"] = seamVisible / sqrtA;
        outD["seam_total_rel"] = (seamHidden + seamVisible) / sqrtA;

        // --- 3. Split flat faces ---
        int[] faceChart = AtlasChartsByFace(am);
        double cosFlat = Math.Cos(FlatDihedralDeg * Math.PI / 180.0);
        var vis = new bool[input.MaxTriangleID];
        int flatRegions = 0, flatSplit = 0, flatSumCharts = 0;
        var seenCharts = new HashSet<int>();
        foreach (int seed in input.TriangleIndices()) {
            if (triArea[seed] <= 0 || vis[seed]) continue;
            var st = new Stack<int>();
            var reg = new List<int>();
            st.Push(seed); vis[seed] = true;
            double ra = 0;
            while (st.Count > 0) {
                int u = st.Pop();
                reg.Add(u);
                ra += triArea[u];
                Index3i te = input.GetTriEdges(u);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = input.GetEdgeT(te[j]);
                    if (et.b == DMesh3.InvalidID) continue;
                    int v = et.a == u ? et.b : et.a;
                    if (triArea[v] <= 0 || vis[v]) continue;
                    if (nrm[u].Dot(nrm[v]) >= cosFlat) { vis[v] = true; st.Push(v); }
                }
            }
            if (ra > FlatMinAreaShare * totalArea) {
                flatRegions++;
                seenCharts.Clear();
                foreach (int t in reg) seenCharts.Add(faceChart[idxOfInTid[t]]);
                flatSumCharts += seenCharts.Count;
                if (seenCharts.Count > 1) flatSplit++;
            }
        }
        outD["flat_regions"] = flatRegions;
        outD["flat_split"] = flatSplit;
        outD["flat_avg_charts"] = flatRegions > 0 ? (double)flatSumCharts / flatRegions : 0.0;

        // --- 4. Worst distortion (p95 by surface area) & 5. Sharpness (p50, p05 by surface area) ---
        var confList = new List<(double val, double w)>(inTids.Length);
        var areaScaleRaw = new List<(double val, double w)>(inTids.Length);
        var sharpList = new List<(double val, double w)>(inTids.Length);
        for (int i = 0; i < inTids.Length; ++i) {
            double a3 = triArea[inTids[i]];
            if (!(a3 > 0)) continue;
            Index3i ti = input.GetTriangle(inTids[i]);
            Vector3d p0 = input.GetVertex(ti.a), p1 = input.GetVertex(ti.b), p2 = input.GetVertex(ti.c);
            Vector2d u0 = faceU0[i], u1 = faceU1[i], u2 = faceU2[i];
            Vector3d d1 = p1 - p0, d2 = p2 - p0;
            double x1 = d1.Length;
            if (!(x1 > 0)) continue;
            Vector3d e1 = d1 / x1;
            Vector3d n = e1.Cross(d2);
            double nLen = n.Length;
            if (!(nLen > 0)) continue;
            Vector3d e2 = (n / nLen).Cross(e1);
            double x2 = d2.Dot(e1);
            double y2 = d2.Dot(e2);
            if (!(Math.Abs(y2) > 0)) continue;
            Vector2d q1 = u1 - u0, q2 = u2 - u0;
            double ja = q1.x / x1;
            double jc = q1.y / x1;
            double jb = (q2.x - ja * x2) / y2;
            double jd = (q2.y - jc * x2) / y2;
            double E = 0.5 * (ja * ja + jc * jc + jb * jb + jd * jd);
            double det = Math.Abs(ja * jd - jb * jc);
            double disc = Math.Sqrt(Math.Max(0.0, E * E - det * det));
            double s1 = Math.Sqrt(Math.Max(0.0, E + disc));
            double s2 = Math.Sqrt(Math.Max(0.0, E - disc));
            double conf = s2 > 0 ? s1 / s2 : 1e12;
            double aScale = det; // == s1 * s2 == U_t / A_t
            double sharp = aScale * totalArea; // relative to perfect 1.0 / totalArea
            confList.Add((conf, a3));
            areaScaleRaw.Add((aScale, a3));
            sharpList.Add((sharp, a3));
        }
        double medAreaScale = WeightedPercentile(areaScaleRaw, 0.5);
        var relAreaList = new List<(double val, double w)>(areaScaleRaw.Count);
        foreach (var item in areaScaleRaw) {
            double r;
            if (!(medAreaScale > 0) || !(item.val > 0)) r = 1e12;
            else r = Math.Max(item.val / medAreaScale, medAreaScale / item.val);
            relAreaList.Add((r, item.w));
        }
        outD["dist_conf_p95"] = WeightedPercentile(confList, 0.95);
        outD["dist_area_p95"] = WeightedPercentile(relAreaList, 0.95);
        outD["sharp_p50"] = WeightedPercentile(sharpList, 0.50);
        outD["sharp_p05"] = WeightedPercentile(sharpList, 0.05);
        return outD;
    }

    /// <summary>
    /// Sanity check for the bake + EDT + bilinear sampler: a single flat unit square mapped to full padded square
    /// [4/1024, 1020/1024]^2 vs half linear scale [4/1024, 512/1024]^2.
    /// </summary>
    public static Dictionary<string, object> RunBakeSanity(int res = DefaultResolution, int padPx = DefaultPaddingPx)
    {
        var sq = new DMesh3(MeshComponents.None);
        int v0 = sq.AppendVertex(new Vector3d(0, 0, 0));
        int v1 = sq.AppendVertex(new Vector3d(1, 0, 0));
        int v2 = sq.AppendVertex(new Vector3d(1, 1, 0));
        int v3 = sq.AppendVertex(new Vector3d(0, 1, 0));
        sq.AppendTriangle(v0, v1, v2);
        sq.AppendTriangle(v0, v2, v3);

        double lo = (double)padPx / res;
        double hiFull = 1.0 - lo;
        double hiHalf = lo + 0.5 * (hiFull - lo);

        var uvFull = new[] { new Vector2d(lo, lo), new Vector2d(hiFull, lo), new Vector2d(hiFull, hiFull), new Vector2d(lo, hiFull) };
        var uvHalf = new[] { new Vector2d(lo, lo), new Vector2d(hiHalf, lo), new Vector2d(hiHalf, hiHalf), new Vector2d(lo, hiHalf) };

        var mFull = Compute(sq, new UvEvaluation.Atlas { Mesh = new DMesh3(sq), UV = uvFull }, res);
        var mHalf = Compute(sq, new UvEvaluation.Atlas { Mesh = new DMesh3(sq), UV = uvHalf }, res);

        // Verify cyclic shift and winding swap on atlas triangles produce identical metrics.
        var sqSwap = new DMesh3(MeshComponents.None);
        sqSwap.AppendVertex(new Vector3d(0, 0, 0));
        sqSwap.AppendVertex(new Vector3d(1, 0, 0));
        sqSwap.AppendVertex(new Vector3d(1, 1, 0));
        sqSwap.AppendVertex(new Vector3d(0, 1, 0));
        sqSwap.AppendTriangle(v1, v2, v0);
        sqSwap.AppendTriangle(v0, v3, v2);
        var mSwap = Compute(sq, new UvEvaluation.Atlas { Mesh = sqSwap, UV = uvFull }, res);

        double rmsFull = (double)mFull["tex_rms"];
        double rmsHalf = (double)mHalf["tex_rms"];
        double rmsSwap = (double)mSwap["tex_rms"];
        double confSwap = (double)mSwap["dist_conf_p95"];
        return new Dictionary<string, object> {
            ["full_tex_rms"] = rmsFull,
            ["full_tex_p95"] = mFull["tex_p95"],
            ["full_sharp_p50"] = mFull["sharp_p50"],
            ["swapped_tex_rms"] = rmsSwap,
            ["swapped_dist_conf_p95"] = confSwap,
            ["half_tex_rms"] = rmsHalf,
            ["half_tex_p95"] = mHalf["tex_p95"],
            ["half_sharp_p50"] = mHalf["sharp_p50"],
            ["rms_ratio_half_over_full"] = rmsFull > 0 ? rmsHalf / rmsFull : double.PositiveInfinity,
            ["pass"] = rmsFull < 0.02 && rmsHalf > 2.5 * rmsFull && Math.Abs(rmsSwap - rmsFull) < 1e-12 && Math.Abs(confSwap - 1.0) < 1e-6
        };
    }
}

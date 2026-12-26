// Benchmark for issue #2973: TerrainScatteredTIN vs TerrainGreedyTIN (cell-mean & local-plane grids),
// TerrainGridTin, and TerrainDualContouring on procedural benched-pit scans (up to 1M points) and
// optional runtime-supplied NRW laser-scan *.xyz.f64 files (no mesh/scan files committed).
//
// Usage:
//   dotnet run --project benchmarks/TerrainScatteredTinBench -c Release
//   dotnet run --project benchmarks/TerrainScatteredTinBench -c Release -- --xyz tile1.xyz.f64 --cell 1.0 --eps 0.2
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using g3;
using gs;

class Program
{
    const double E0 = 324300.0, N0 = 5642300.0;

    static Func<double, double, double> BenchedPit(double x0, double y0, double size)
    {
        double cx = x0 + size / 2, cy = y0 + size / 2;
        return (x, y) => {
            double s = 0.45 * size - Math.Sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy));
            if (s <= 0) return 100;
            double f = s % 27, depth = Math.Floor(s / 27) * 15 + (f > 20 ? (f - 20) / 7.0 * 15 : 0);
            return 100 - Math.Min(150, depth);
        };
    }

    static Func<double, double, double> SmoothTerrain(double x0, double y0)
    {
        return (x, y) => 60 + 12 * Math.Sin((x - x0) / 23.0) * Math.Cos((y - y0) / 31.0) + 0.08 * (x - x0);
    }

    static List<Vector3d> SimulateScan(Func<double, double, double> height, double x0, double y0, double size, double cell, double noiseM, int seed)
    {
        var rnd = new Random(seed);
        int n = (int)Math.Round(size / cell);
        var pts = new List<Vector3d>(n * n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
                double x = x0 + (i + rnd.NextDouble()) * cell;
                double y = y0 + (j + rnd.NextDouble()) * cell;
                pts.Add(new Vector3d(x, y, height(x, y) + noiseM * (rnd.NextDouble() - 0.5)));
            }
        return pts;
    }

    static List<Vector3d> ReadXyzF64(string path)
    {
        byte[] b = File.ReadAllBytes(path);
        int m = b.Length / 24;
        var pts = new List<Vector3d>(m);
        for (int k = 0; k < m; ++k)
            pts.Add(new Vector3d(BitConverter.ToDouble(b, k * 24), BitConverter.ToDouble(b, k * 24 + 8), BitConverter.ToDouble(b, k * 24 + 16)));
        return pts;
    }

    static HeightGrid CellMeanGrid(IReadOnlyList<Vector3d> pts, double x0, double y0, int nx, int ny, double cell)
    {
        var sum = new double[nx * ny];
        var cnt = new int[nx * ny];
        foreach (var p in pts) {
            int i = (int)Math.Floor((p.x - x0) / cell), j = (int)Math.Floor((p.y - y0) / cell);
            if (i < 0 || j < 0 || i >= nx || j >= ny) continue;
            int k = i + nx * j;
            sum[k] += p.z;
            cnt[k]++;
        }
        var z = new double[nx * ny];
        for (int k = 0; k < z.Length; ++k) z[k] = cnt[k] > 0 ? sum[k] / cnt[k] : double.NaN;
        FillEmpty(z, nx, ny);
        return new HeightGrid(z, nx, ny, x0 + 0.5 * cell, y0 + 0.5 * cell, cell);
    }

    static HeightGrid LocalPlaneGrid(IReadOnlyList<Vector3d> pts, double x0, double y0, int nx, int ny, double cell, double radiusFactor)
    {
        var counts = new int[nx * ny + 1];
        var cellOf = new int[pts.Count];
        for (int k = 0; k < pts.Count; ++k) {
            int i = (int)Math.Floor((pts[k].x - x0) / cell), j = (int)Math.Floor((pts[k].y - y0) / cell);
            if (i < 0 || j < 0 || i >= nx || j >= ny) { cellOf[k] = -1; continue; }
            int b = i + nx * j;
            cellOf[k] = b;
            counts[b + 1]++;
        }
        var start = new int[nx * ny + 1];
        for (int b = 0; b < nx * ny; ++b) start[b + 1] = start[b] + counts[b + 1];
        var fill = new int[nx * ny];
        var binPts = new int[start[nx * ny]];
        for (int k = 0; k < pts.Count; ++k) { int b = cellOf[k]; if (b >= 0) binPts[start[b] + fill[b]++] = k; }

        double R = radiusFactor * cell, R2 = R * R;
        int reach = (int)Math.Ceiling(radiusFactor + 0.5);
        var zOut = new double[nx * ny];
        double zRef = pts[0].z;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                double cx = x0 + (i + 0.5) * cell, cy = y0 + (j + 0.5) * cell;
                double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0, r0 = 0, r1 = 0, r2 = 0;
                int cnt = 0;
                double fallbackSum = 0;
                int fallbackCnt = 0;
                for (int jj = Math.Max(0, j - reach); jj <= Math.Min(ny - 1, j + reach); ++jj)
                    for (int ii = Math.Max(0, i - reach); ii <= Math.Min(nx - 1, i + reach); ++ii) {
                        int b = ii + nx * jj;
                        for (int q = start[b]; q < start[b + 1]; ++q) {
                            Vector3d p = pts[binPts[q]];
                            double dx = p.x - cx, dy = p.y - cy, d2 = dx * dx + dy * dy;
                            if (ii == i && jj == j) { fallbackSum += p.z; fallbackCnt++; }
                            if (d2 >= R2) continue;
                            double t = 1 - d2 / R2, w = t * t;
                            double dz = p.z - zRef;
                            s00 += w; s01 += w * dx; s02 += w * dy; s11 += w * dx * dx; s12 += w * dx * dy; s22 += w * dy * dy;
                            r0 += w * dz; r1 += w * dx * dz; r2 += w * dy * dz;
                            cnt++;
                        }
                    }
                double val = double.NaN;
                if (cnt >= 4) {
                    double det = s00 * (s11 * s22 - s12 * s12) - s01 * (s01 * s22 - s12 * s02) + s02 * (s01 * s12 - s11 * s02);
                    if (Math.Abs(det) >= 1e-12 * s00 * s00 * s00 * R2 * R2) {
                        double a = (r0 * (s11 * s22 - s12 * s12) - s01 * (r1 * s22 - s12 * r2) + s02 * (r1 * s12 - s11 * r2)) / det;
                        val = zRef + a;
                    }
                }
                if (double.IsNaN(val) && fallbackCnt > 0) val = fallbackSum / fallbackCnt;
                zOut[i + nx * j] = val;
            }
        FillEmpty(zOut, nx, ny);
        return new HeightGrid(zOut, nx, ny, x0 + 0.5 * cell, y0 + 0.5 * cell, cell);
    }

    static void FillEmpty(double[] z, int nx, int ny)
    {
        var src = (double[])z.Clone();
        int maxR = Math.Max(nx, ny);
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                if (!double.IsNaN(src[i + nx * j])) continue;
                for (int r = 1; r < maxR; ++r) {
                    double s = 0; int c = 0;
                    for (int di = -r; di <= r; ++di)
                        for (int dj = -r; dj <= r; ++dj) {
                            if (Math.Max(Math.Abs(di), Math.Abs(dj)) != r) continue;
                            int ii = i + di, jj = j + dj;
                            if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                            double v = src[ii + nx * jj];
                            if (!double.IsNaN(v)) { s += v; c++; }
                        }
                    if (c > 0) { z[i + nx * j] = s / c; break; }
                }
            }
    }

    // Independent exact Orient2d point-in-triangle check on the output DMesh3.
    static (double p99, double max, double rmse, int miss, int flipped, int violations) EvalIndependent(
        DMesh3 mesh, IReadOnlyList<Vector3d> pts, double eps, double x0, double y0, double cell, bool exactCheckOnNear)
    {
        int flipped = 0;
        foreach (int t in mesh.TriangleIndices()) {
            Index3i tri = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
            if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) <= 0)
                flipped++;
        }

        double maxX = x0, maxY = y0;
        foreach (int v in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(v);
            if (p.x > maxX) maxX = p.x;
            if (p.y > maxY) maxY = p.y;
        }
        double bs = Math.Max(cell * 2.0, Math.Max(maxX - x0, maxY - y0) / 256.0);
        var bins = new Dictionary<(int, int), List<int>>();
        foreach (int t in mesh.TriangleIndices()) {
            Index3i tri = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
            int i0 = (int)Math.Floor((Math.Min(a.x, Math.Min(b.x, c.x)) - x0) / bs);
            int i1 = (int)Math.Floor((Math.Max(a.x, Math.Max(b.x, c.x)) - x0) / bs);
            int j0 = (int)Math.Floor((Math.Min(a.y, Math.Min(b.y, c.y)) - y0) / bs);
            int j1 = (int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - y0) / bs);
            for (int i = i0; i <= i1; ++i)
                for (int j = j0; j <= j1; ++j) {
                    var key = (i, j);
                    if (!bins.TryGetValue(key, out var l)) bins[key] = l = new List<int>(4);
                    l.Add(t);
                }
        }

        var errs = new List<double>(pts.Count);
        double max = 0, sumsq = 0;
        int miss = 0, violations = 0;
        foreach (var p in pts) {
            int bi = (int)Math.Floor((p.x - x0) / bs), bj = (int)Math.Floor((p.y - y0) / bs);
            int found = -1;
            var p2 = new Vector2d(p.x, p.y);
            if (bins.TryGetValue((bi, bj), out var l)) {
                foreach (int t in l) {
                    Index3i tri = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                    if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(b.x, b.y), new Vector2d(c.x, c.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(c.x, c.y), new Vector2d(a.x, a.y), p2) >= 0) {
                        found = t;
                        break;
                    }
                }
            }
            if (found < 0) {
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tri = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                    if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(b.x, b.y), new Vector2d(c.x, c.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(c.x, c.y), new Vector2d(a.x, a.y), p2) >= 0) {
                        found = t;
                        break;
                    }
                }
            }
            if (found < 0) { miss++; continue; }
            Index3i ft = mesh.GetTriangle(found);
            Vector3d va = mesh.GetVertex(ft.a), vb = mesh.GetVertex(ft.b), vc = mesh.GetVertex(ft.c);
            double det = (vb.x - va.x) * (vc.y - va.y) - (vb.y - va.y) * (vc.x - va.x);
            double w1 = (vc.x - p.x) * (va.y - p.y) - (vc.y - p.y) * (va.x - p.x);
            double w0 = (vb.x - p.x) * (vc.y - p.y) - (vb.y - p.y) * (vc.x - p.x);
            double w2 = det - w0 - w1;
            double z = va.z + (w1 * (vb.z - va.z) + w2 * (vc.z - va.z)) / det;
            double e = Math.Abs(z - p.z);
            bool viol = e > eps;
            if (exactCheckOnNear && e > eps - 1e-5 && e < eps + 1e-5) {
                viol = ExactExceedsNormal(va, vb, vc, p, eps);
                e = ExactVerticalError(va, vb, vc, p);
            }
            errs.Add(e);
            if (e > max) max = e;
            if (viol) violations++;
            sumsq += e * e;
        }
        errs.Sort();
        double p99 = errs.Count > 0 ? errs[Math.Min(errs.Count - 1, (int)(errs.Count * 0.99))] : double.NaN;
        double rmse = errs.Count > 0 ? Math.Sqrt(sumsq / errs.Count) : double.NaN;
        return (p99, max, rmse, miss, flipped, violations);
    }

    static bool ExactExceedsNormal(Vector3d a, Vector3d b, Vector3d c, Vector3d p, double eps)
    {
        static (BigInteger m, int e) Dec(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            bool neg = bits < 0;
            int re = (int)((bits >> 52) & 0x7FFL);
            long f = bits & ((1L << 52) - 1);
            if (re == 0) return f == 0 ? (BigInteger.Zero, 0) : (new BigInteger(neg ? -f : f), -1074);
            long m = (1L << 52) | f;
            return (new BigInteger(neg ? -m : m), re - 1023 - 52);
        }
        var (ax, eax) = Dec(a.x); var (ay, eay) = Dec(a.y); var (az, eaz) = Dec(a.z);
        var (bx, ebx) = Dec(b.x); var (by, eby) = Dec(b.y); var (bz, ebz) = Dec(b.z);
        var (cx, ecx) = Dec(c.x); var (cy, ecy) = Dec(c.y); var (cz, ecz) = Dec(c.z);
        var (px, epx) = Dec(p.x); var (py, epy) = Dec(p.y); var (pz, epz) = Dec(p.z);
        int ex = new[] { (ax, eax), (ay, eay), (bx, ebx), (by, eby), (cx, ecx), (cy, ecy), (px, epx), (py, epy) }
            .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
        int ez = new[] { (az, eaz), (bz, ebz), (cz, ecz), (pz, epz) }
            .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
        BigInteger S(BigInteger m, int e, int t) => m.IsZero ? BigInteger.Zero : (m << (e - t));
        BigInteger ux = S(bx, ebx, ex) - S(ax, eax, ex), uy = S(by, eby, ex) - S(ay, eay, ex), uz = S(bz, ebz, ez) - S(az, eaz, ez);
        BigInteger vx = S(cx, ecx, ex) - S(ax, eax, ex), vy = S(cy, ecy, ex) - S(ay, eay, ex), vz = S(cz, ecz, ez) - S(az, eaz, ez);
        BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        BigInteger dx = S(px, epx, ex) - S(ax, eax, ex), dy = S(py, epy, ex) - S(ay, eay, ex), dz = S(pz, epz, ez) - S(az, eaz, ez);
        BigInteger lhs = BigInteger.Abs(dx * nx + dy * ny + dz * nz);
        if (lhs.IsZero) return false;
        var (em, ee) = Dec(eps);
        BigInteger rhs = em * BigInteger.Abs(nz);
        if (rhs.IsZero) return true;
        int eL = 2 * ex + ez, eR = ee + 2 * ex;
        if (eL > eR) lhs <<= (eL - eR); else if (eR > eL) rhs <<= (eR - eL);
        return lhs > rhs;
    }

    static double ExactVerticalError(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
    {
        static (BigInteger m, int e) Dec(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            bool neg = bits < 0;
            int re = (int)((bits >> 52) & 0x7FFL);
            long f = bits & ((1L << 52) - 1);
            if (re == 0) return f == 0 ? (BigInteger.Zero, 0) : (new BigInteger(neg ? -f : f), -1074);
            long m = (1L << 52) | f;
            return (new BigInteger(neg ? -m : m), re - 1023 - 52);
        }
        var (ax, eax) = Dec(a.x); var (ay, eay) = Dec(a.y); var (az, eaz) = Dec(a.z);
        var (bx, ebx) = Dec(b.x); var (by, eby) = Dec(b.y); var (bz, ebz) = Dec(b.z);
        var (cx, ecx) = Dec(c.x); var (cy, ecy) = Dec(c.y); var (cz, ecz) = Dec(c.z);
        var (px, epx) = Dec(p.x); var (py, epy) = Dec(p.y); var (pz, epz) = Dec(p.z);
        int ex = new[] { (ax, eax), (ay, eay), (bx, ebx), (by, eby), (cx, ecx), (cy, ecy), (px, epx), (py, epy) }
            .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
        int ez = new[] { (az, eaz), (bz, ebz), (cz, ecz), (pz, epz) }
            .Where(t => !t.Item1.IsZero).Select(t => t.Item2).DefaultIfEmpty(0).Min();
        BigInteger S(BigInteger m, int e, int t) => m.IsZero ? BigInteger.Zero : (m << (e - t));
        BigInteger ux = S(bx, ebx, ex) - S(ax, eax, ex), uy = S(by, eby, ex) - S(ay, eay, ex), uz = S(bz, ebz, ez) - S(az, eaz, ez);
        BigInteger vx = S(cx, ecx, ex) - S(ax, eax, ex), vy = S(cy, ecy, ex) - S(ay, eay, ex), vz = S(cz, ecz, ez) - S(az, eaz, ez);
        BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        BigInteger dx = S(px, epx, ex) - S(ax, eax, ex), dy = S(py, epy, ex) - S(ay, eay, ex), dz = S(pz, epz, ez) - S(az, eaz, ez);
        BigInteger num = BigInteger.Abs(dx * nx + dy * ny + dz * nz), ad = BigInteger.Abs(nz);
        if (num.IsZero || ad.IsZero) return 0;
        int shift = ez;
        int extra = 52 - ((int)num.GetBitLength() - (int)ad.GetBitLength());
        if (shift - extra < -1074)
            extra = shift + 1074;
        BigInteger q;
        if (extra >= 0) { q = BigInteger.DivRem(num << extra, ad, out BigInteger r); if (!r.IsZero) q += 1; }
        else { q = BigInteger.DivRem(num, ad << -extra, out BigInteger r); if (!r.IsZero) q += 1; }
        shift -= extra;
        if (q.GetBitLength() > 53) {
            bool odd = !q.IsEven;
            q >>= 1;
            if (odd) q += 1;
            shift += 1;
        }
        return ExactPoint3.ScaleB((double)q, shift);
    }

    static List<Vector3d> SampleTrueSurface(Func<double, double, double> height, double x0, double y0, double size, int count, int seed)
    {
        var rnd = new Random(seed);
        var pts = new List<Vector3d>(count);
        for (int i = 0; i < count; ++i) {
            double x = x0 + (0.02 + 0.96 * rnd.NextDouble()) * size;
            double y = y0 + (0.02 + 0.96 * rnd.NextDouble()) * size;
            pts.Add(new Vector3d(x, y, height(x, y)));
        }
        return pts;
    }

    static (double p50, double p99, double max, int miss) EvalTrueSurface(DMesh3 mesh, IReadOnlyList<Vector3d> truthPts, double x0, double y0, double cell)
    {
        double maxX = x0, maxY = y0;
        foreach (int v in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(v);
            if (p.x > maxX) maxX = p.x;
            if (p.y > maxY) maxY = p.y;
        }
        double bs = Math.Max(cell * 2.0, Math.Max(maxX - x0, maxY - y0) / 256.0);
        var bins = new Dictionary<(int, int), List<int>>();
        foreach (int t in mesh.TriangleIndices()) {
            Index3i tri = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
            int i0 = (int)Math.Floor((Math.Min(a.x, Math.Min(b.x, c.x)) - x0) / bs);
            int i1 = (int)Math.Floor((Math.Max(a.x, Math.Max(b.x, c.x)) - x0) / bs);
            int j0 = (int)Math.Floor((Math.Min(a.y, Math.Min(b.y, c.y)) - y0) / bs);
            int j1 = (int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - y0) / bs);
            for (int i = i0; i <= i1; ++i)
                for (int j = j0; j <= j1; ++j) {
                    var key = (i, j);
                    if (!bins.TryGetValue(key, out var l)) bins[key] = l = new List<int>(4);
                    l.Add(t);
                }
        }
        var errs = new List<double>(truthPts.Count);
        double max = 0;
        int miss = 0;
        foreach (var p in truthPts) {
            int bi = (int)Math.Floor((p.x - x0) / bs), bj = (int)Math.Floor((p.y - y0) / bs);
            int found = -1;
            var p2 = new Vector2d(p.x, p.y);
            if (bins.TryGetValue((bi, bj), out var l)) {
                foreach (int t in l) {
                    Index3i tri = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                    if (ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(b.x, b.y), new Vector2d(c.x, c.y), p2) >= 0
                        && ExactPredicates.Orient2d(new Vector2d(c.x, c.y), new Vector2d(a.x, a.y), p2) >= 0) {
                        found = t;
                        break;
                    }
                }
            }
            if (found < 0) { miss++; continue; }
            Index3i ft = mesh.GetTriangle(found);
            Vector3d va = mesh.GetVertex(ft.a), vb = mesh.GetVertex(ft.b), vc = mesh.GetVertex(ft.c);
            double det = (vb.x - va.x) * (vc.y - va.y) - (vb.y - va.y) * (vc.x - va.x);
            double w1 = (vc.x - p.x) * (va.y - p.y) - (vc.y - p.y) * (va.x - p.x);
            double w0 = (vb.x - p.x) * (vc.y - p.y) - (vb.y - p.y) * (vc.x - p.x);
            double w2 = det - w0 - w1;
            double z = va.z + (w1 * (vb.z - va.z) + w2 * (vc.z - va.z)) / det;
            double e = Math.Abs(z - p.z);
            errs.Add(e);
            if (e > max) max = e;
        }
        errs.Sort();
        double p50 = errs.Count > 0 ? errs[errs.Count / 2] : double.NaN;
        double p99 = errs.Count > 0 ? errs[Math.Min(errs.Count - 1, (int)(errs.Count * 0.99))] : double.NaN;
        return (p50, p99, max, miss);
    }

    static void ReportRow(string label, DMesh3 mesh, double secs, IReadOnlyList<Vector3d> scan, double eps, double x0, double y0, double cell, bool exactNear, IReadOnlyList<Vector3d> truthPts = null, string note = "")
    {
        var (p99, max, rmse, miss, flipped, viol) = EvalIndependent(mesh, scan, eps, x0, y0, cell, exactNear);
        string trueStr = "";
        if (truthPts != null) {
            var (tp50, tp99, tmax, tmiss) = EvalTrueSurface(mesh, truthPts, x0, y0, cell);
            trueStr = $"  true[p50={tp50:F3} p99={tp99:F3} max={tmax:F3} miss={tmiss}]";
        }
        Console.WriteLine($"  {label,-32} tris={mesh.TriangleCount,8:N0}  t={secs,5:F2}s  p99={p99,6:F3}m  max={max,6:F3}m  rmse={rmse,6:F3}m  miss={miss,5:N0}  flip={flipped}  viol={viol,6:N0}{trueStr}{(note.Length > 0 ? "  " + note : "")}");
    }

    static void RunSuite(string name, IReadOnlyList<Vector3d> scan, double x0, double y0, int nx, int ny, double cell, double eps, bool runGridTin, IReadOnlyList<Vector3d> truthPts = null, int maxVertices = int.MaxValue, bool runDcAll = true, bool skipGrids = false)
    {
        Console.WriteLine($"\n=== {name}: {nx}x{ny} grid, {scan.Count:N0} pts, cell={cell}m, eps={eps}m ===");

        if (!skipGrids) {
            var sw = Stopwatch.StartNew();
            var gMean = CellMeanGrid(scan, x0, y0, nx, ny, cell);
            double tMean = sw.Elapsed.TotalSeconds;

            sw.Restart();
            var grMean = new TerrainGreedyTIN(gMean.Z, nx, ny, gMean.X0, gMean.Y0, cell) { MaxError = eps, RemoveVertices = true };
            grMean.Compute();
            ReportRow($"mean+greedy({eps})", grMean.Result, tMean + sw.Elapsed.TotalSeconds, scan, eps, x0, y0, cell, true, truthPts);

            if (runGridTin) {
                sw.Restart();
                var gtMean = new TerrainGridTin { Grid = gMean, Epsilon = eps };
                gtMean.Compute();
                ReportRow($"mean+gridtin({eps})", gtMean.Result, tMean + sw.Elapsed.TotalSeconds, scan, eps, x0, y0, cell, true, truthPts);
            }

            sw.Restart();
            var gPl = LocalPlaneGrid(scan, x0, y0, nx, ny, cell, 1.5);
            double tPl = sw.Elapsed.TotalSeconds;

            sw.Restart();
            var grPl = new TerrainGreedyTIN(gPl.Z, nx, ny, gPl.X0, gPl.Y0, cell) { MaxError = eps, RemoveVertices = true };
            grPl.Compute();
            ReportRow($"plane(1.5)+greedy({eps})", grPl.Result, tPl + sw.Elapsed.TotalSeconds, scan, eps, x0, y0, cell, true, truthPts);

            if (runGridTin) {
                sw.Restart();
                var gtPl = new TerrainGridTin { Grid = gPl, Epsilon = eps };
                gtPl.Compute();
                ReportRow($"plane(1.5)+gridtin({eps})", gtPl.Result, tPl + sw.Elapsed.TotalSeconds, scan, eps, x0, y0, cell, true, truthPts);
            }
        }

        double[] dcTols = runDcAll ? new[] { 0.15, 0.2, 0.4, 0.8 } : new[] { 0.15 };
        var dcInput = scan as IList<Vector3d> ?? scan.ToList();
        foreach (double tol in dcTols) {
            var swDc = Stopwatch.StartNew();
            var dc = new TerrainDualContouring(dcInput) { CellSize = cell, Tolerance = tol };
            dc.Compute();
            ReportRow($"dualcontour(rms={tol})", dc.Result, swDc.Elapsed.TotalSeconds, scan, eps, x0, y0, cell, true, truthPts);
        }

        var swSt = Stopwatch.StartNew();
        var st = new TerrainScatteredTIN(scan) { MaxError = eps, MaxVertices = maxVertices };
        bool ok = st.Compute();
        double tSt = swSt.Elapsed.TotalSeconds;
        ReportRow($"scattered({eps})", st.Result, tSt, scan, eps, x0, y0, cell, true, truthPts,
            $"ok={ok} rawOk={st.RawMaxErrorMet} hull={st.HullVertexCount} ins={st.InsertedInteriorCount} ach={st.AchievedError:F4} rawAch={st.RawAchievedError:F4} dup={st.DuplicateCount} spread={st.MaxDuplicateSpread:F4} skip={st.SkippedNonFiniteCount}");

        if (eps == 0.2 && maxVertices == int.MaxValue) {
            swSt.Restart();
            var st04 = new TerrainScatteredTIN(scan) { MaxError = 0.4 };
            st04.Compute();
            ReportRow("scattered(0.4)", st04.Result, swSt.Elapsed.TotalSeconds, scan, 0.4, x0, y0, cell, true, truthPts,
                $"rawOk={st04.RawMaxErrorMet} hull={st04.HullVertexCount} ins={st04.InsertedInteriorCount} ach={st04.AchievedError:F4}");
        }
    }

    /// <summary> The crests and toes of <see cref="BenchedPit"/> as closed lines with a vertex about every <paramref name="step"/> metres. </summary>
    static List<TerrainBreakline> PitLines(double x0, double y0, double size, double step)
    {
        double cx = x0 + size / 2, cy = y0 + size / 2;
        var lines = new List<TerrainBreakline>();
        for (int bench = 0; bench < 10; ++bench)
            foreach ((double s, double depth) in new[] { (27.0 * bench + 20, 15.0 * bench), (27.0 * (bench + 1), 15.0 * (bench + 1)) }) {
                double r = 0.45 * size - s;
                if (r <= step) continue;
                int n = (int)Math.Ceiling(2 * Math.PI * r / step);
                lines.Add(new TerrainBreakline(Enumerable.Range(0, n + 1).Select(i => {
                    double t = 2 * Math.PI * (i % n) / n;
                    return new Vector3d(cx + r * Math.Cos(t), cy + r * Math.Sin(t), 100 - depth);
                }), TerrainBreaklineHeights.FromInput));
            }
        return lines;
    }

    // --lines: the cost and the gain of breaklines on the pit (#3844)
    static void RunLines(double size, double eps)
    {
        Func<double, double, double> pit = BenchedPit(E0, N0, size);
        List<Vector3d> scan = SimulateScan(pit, E0, N0, size, 1, 0.06, 7), truth = SampleTrueSurface(pit, E0, N0, size, 60000, 99);
        Console.WriteLine($"\n### Breaklines on the benched pit {size} m, {scan.Count} points, MaxError {eps} m (best of 3)\n");
        Console.WriteLine("| Run | Line vertices | Time | Factor | Triangles | true p50 | true p99 | true max | LinesAgree |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");
        double first = 0;
        void Row(string name, List<TerrainBreakline> lines, bool check, bool rings)
        {
            TerrainScatteredTIN tin = null;
            double best = double.MaxValue;
            for (int i = 0; i < 3; ++i) {
                var watch = Stopwatch.StartNew();
                tin = new TerrainScatteredTIN(scan) { MaxError = eps, Breaklines = lines, CheckLineHeights = check };
                if (rings) {
                    Vector2d At(double x, double y) => new Vector2d(E0 + x * size, N0 + y * size);
                    tin.Outline = new[] { At(0.1, 0.1), At(0.9, 0.15), At(0.85, 0.9), At(0.05, 0.8) };
                    tin.Holes = new[] { new[] { At(0.4, 0.4), At(0.6, 0.45), At(0.5, 0.6) } };
                }
                if (!tin.Compute()) throw new Exception(tin.Status + " " + tin.Message);
                best = Math.Min(best, watch.Elapsed.TotalSeconds);
            }
            if (first == 0) first = best;
            var (p50, p99, max, _) = EvalTrueSurface(tin.Result, truth, E0, N0, 1);
            Console.WriteLine($"| {name} | {(lines == null ? 0 : lines.Sum(l => l.Points.Count)):N0} | {best:F2} s | {best / first:F2} | {tin.Result.TriangleCount:N0} | {p50:F3} m | {p99:F3} m | {max:F3} m | {tin.LinesAgree?.ToString() ?? "not checked"} |");
        }
        new TerrainScatteredTIN(scan) { MaxError = eps, Breaklines = PitLines(E0, N0, size, 5) }.Compute();   // warm-up
        Row("no lines", null, true, false);
        Row("lines, 5 m, not compared", PitLines(E0, N0, size, 5), false, false);
        Row("lines, 5 m", PitLines(E0, N0, size, 5), true, false);
        Row("lines, 5 m, outline and hole", PitLines(E0, N0, size, 5), true, true);
        Row("lines, 0.2 m, not compared", PitLines(E0, N0, size, 0.2), false, false);
    }

    static void Main(string[] args)
    {
        Console.WriteLine($"TerrainScatteredTinBench (#2973) — Runtime: {Environment.Version}, OS: {Environment.OSVersion}, Cores: {Environment.ProcessorCount}");
        Console.WriteLine("Note: miss counts points outside mesh footprint (excluded from p99/max/rmse). DC Tolerance is RMS plane distance, not L_inf.");

        string xyzPath = null;
        double cell = 1.0, eps = 0.2;
        int maxVertices = int.MaxValue;
        bool skipGrids = false;
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--xyz" && i + 1 < args.Length) xyzPath = args[++i];
            else if (args[i] == "--cell" && i + 1 < args.Length) cell = double.Parse(args[++i]);
            else if (args[i] == "--eps" && i + 1 < args.Length) eps = double.Parse(args[++i]);
            else if (args[i] == "--maxverts" && i + 1 < args.Length) maxVertices = int.Parse(args[++i]);
            else if (args[i] == "--skip-grids") skipGrids = true;
            else if (args[i] == "--lines") { RunLines(1000, eps); return; }
        }

        if (xyzPath != null) {
            var pts = ReadXyzF64(xyzPath);
            double minX = pts.Min(p => p.x), maxX = pts.Max(p => p.x), minY = pts.Min(p => p.y), maxY = pts.Max(p => p.y);
            int nx = (int)Math.Ceiling((maxX - minX) / cell) + 1;
            int ny = (int)Math.Ceiling((maxY - minY) / cell) + 1;
            RunSuite(Path.GetFileName(xyzPath), pts, minX, minY, nx, ny, cell, eps, (long)nx * ny <= 250000, null, maxVertices, runDcAll: false, skipGrids: skipGrids);
            return;
        }

        var smoothFn = SmoothTerrain(E0, N0);
        RunSuite("Smooth rolling (UTM)", SimulateScan(smoothFn, E0, N0, 256, 2, 0.06, 7), E0, N0, 128, 128, 2, 0.2, true,
            SampleTrueSurface(smoothFn, E0, N0, 256, 30000, 99));

        var pit256 = BenchedPit(E0, N0, 256);
        RunSuite("Benched pit 256m/4m (UTM)", SimulateScan(pit256, E0, N0, 256, 4, 0.06, 7), E0, N0, 64, 64, 4, 0.2, true,
            SampleTrueSurface(pit256, E0, N0, 256, 30000, 99));

        var pit500 = BenchedPit(E0, N0, 500);
        RunSuite("Benched pit 500m/2m (UTM)", SimulateScan(pit500, E0, N0, 500, 2, 0.06, 7), E0, N0, 250, 250, 2, 0.2, true,
            SampleTrueSurface(pit500, E0, N0, 500, 60000, 99));

        RunSuite("Benched pit 1000m/1m (1M, UTM)", SimulateScan(BenchedPit(E0, N0, 1000), E0, N0, 1000, 1, 0.06, 7), E0, N0, 1000, 1000, 1, 0.2, false,
            null, int.MaxValue, runDcAll: false);
    }
}

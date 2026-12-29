using System;
using System.Collections.Generic;
using g3;

namespace PcHarness
{
    public class SampleCloud
    {
        public Vector3d[] Points;
        public Vector3d[] TrueNormals;
        public double[] WallThickness;
        public Vector3d[] ScannerPositions; // null unless scan-line
        public double NominalSpacing;
        public double NoiseSigma;
        public double ThickFrac;
        public double MinWallOverSpacing;
    }

    public static class Samplers
    {
        public static SampleCloud Sample(RawMesh mesh, int targetCount, string pattern, double noiseFactor, int seed)
        {
            var rng = new Random(seed);
            double nomSpacing = Math.Sqrt(mesh.TotalArea / Math.Max(1, targetCount));
            double sigma = noiseFactor * nomSpacing;

            var pts = new List<Vector3d>(targetCount);
            var nrms = new List<Vector3d>(targetCount);
            var walls = new List<double>(targetCount);
            List<Vector3d> scanners = pattern == "scan-line" ? new List<Vector3d>(targetCount) : null;

            double[] cdf = new double[mesh.TriData.Length];
            double acc = 0;
            for (int i = 0; i < mesh.TriData.Length; i++) { acc += mesh.TriData[i].Area; cdf[i] = acc; }

            if (pattern == "random" || pattern == "even") {
                int candidates = pattern == "even" ? targetCount * 3 : targetCount;
                var candPts = new List<(Vector3d p, Vector3d n, int ti)>(candidates);
                for (int i = 0; i < candidates; i++) {
                    double u = pattern == "even" ? ((i + rng.NextDouble()) / candidates) * acc : rng.NextDouble() * acc;
                    int ti = Array.BinarySearch(cdf, u);
                    if (ti < 0) ti = ~ti;
                    if (ti >= cdf.Length) ti = cdf.Length - 1;
                    double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
                    var td = mesh.TriData[ti];
                    Vector3d p = (1 - r1) * td.A + r1 * (1 - r2) * td.B + r1 * r2 * td.C;
                    candPts.Add((p, td.N, ti));
                }
                if (pattern == "even") {
                    // Shuffle stratified candidates so thinning covers the whole mesh, not only early triangles.
                    for (int i = candPts.Count - 1; i > 0; i--) {
                        int j = rng.Next(i + 1);
                        var tmp = candPts[i]; candPts[i] = candPts[j]; candPts[j] = tmp;
                    }
                    // Grid Poisson-like thinning for even spacing (separate grid cell scale per pass)
                    double cell = nomSpacing * 0.72;
                    var used = new HashSet<(int, int, int)>();
                    for (int i = 0; i < candPts.Count && pts.Count < targetCount; i++) {
                        var cp = candPts[i];
                        var key = ((int)Math.Floor(cp.p.x / cell), (int)Math.Floor(cp.p.y / cell), (int)Math.Floor(cp.p.z / cell));
                        if (!used.Add(key)) continue;
                        AddPoint(mesh, cp.p, cp.n, sigma, rng, pts, nrms, walls);
                    }
                    if (pts.Count < targetCount) {
                        var used2 = new HashSet<(int, int, int)>();
                        double c2 = cell * 0.5;
                        foreach (var p in pts)
                            used2.Add(((int)Math.Floor(p.x / c2), (int)Math.Floor(p.y / c2), (int)Math.Floor(p.z / c2)));
                        for (int i = 0; i < candPts.Count && pts.Count < targetCount; i++) {
                            var cp = candPts[i];
                            var key = ((int)Math.Floor(cp.p.x / c2), (int)Math.Floor(cp.p.y / c2), (int)Math.Floor(cp.p.z / c2));
                            if (!used2.Add(key)) continue;
                            AddPoint(mesh, cp.p, cp.n, sigma, rng, pts, nrms, walls);
                        }
                    }
                } else {
                    for (int i = 0; i < candPts.Count; i++)
                        AddPoint(mesh, candPts[i].p, candPts[i].n, sigma, rng, pts, nrms, walls);
                }
            } else if (pattern == "scan-line") {
                // 6 orthographic-ish viewpoints surrounding bbox
                Vector3d center = 0.5 * (mesh.Min + mesh.Max);
                Vector3d[] dirs = {
                    new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                    new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                    new Vector3d(0, 0, 1), new Vector3d(0, 0, -1)
                };
                int perViewTarget = Math.Max(1, targetCount / 6);
                Vector3d ext = mesh.Max - mesh.Min;
                double maxExt = Math.Max(1e-9, Math.Max(ext.x, Math.Max(ext.y, ext.z)));
                double span = maxExt * 0.55;
                int side = Math.Max(10, (int)Math.Ceiling(Math.Sqrt(perViewTarget * 1.6)));
                double camDist = mesh.Diag * 2.5;
                foreach (var view in dirs) {
                    Vector3d cam = center + view * camDist;
                    Vector3d up = Math.Abs(view.z) < 0.9 ? new Vector3d(0, 0, 1) : new Vector3d(0, 1, 0);
                    Vector3d right = up.Cross(view).Normalized;
                    up = view.Cross(right).Normalized;
                    Vector3d rayDir = -view;
                    for (int r = 0; r < side; r++) {
                        double v = ((r + 0.5) / side - 0.5) * 2.0 * span;
                        for (int c = 0; c < side; c++) {
                            double u = ((c + 0.5) / side - 0.5) * 2.0 * span;
                            Vector3d o = cam + right * u + up * v;
                            if (mesh.RayCast(o, rayDir, 1e-6, out double tHit, out int ti)) {
                                Vector3d p = o + rayDir * tHit;
                                Vector3d n = mesh.TriData[ti].N;
                                if (n.Dot(rayDir) < 0) {
                                    AddPoint(mesh, p, n, sigma, rng, pts, nrms, walls, noiseAlongDir: -rayDir);
                                    scanners.Add(o);
                                }
                            }
                        }
                    }
                }
            } else if (pattern == "voxel-filtered") {
                int oversample = targetCount * 8;
                var rawPts = new Vector3d[oversample];
                for (int i = 0; i < oversample; i++) {
                    double u = rng.NextDouble() * acc;
                    int ti = Array.BinarySearch(cdf, u);
                    if (ti < 0) ti = ~ti;
                    if (ti >= cdf.Length) ti = cdf.Length - 1;
                    double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
                    var td = mesh.TriData[ti];
                    rawPts[i] = (1 - r1) * td.A + r1 * (1 - r2) * td.B + r1 * r2 * td.C;
                }
                Dictionary<(int, int, int), (Vector3d sum, int cnt)> BinPoints(double cell)
                {
                    var map = new Dictionary<(int, int, int), (Vector3d sum, int cnt)>(targetCount * 2);
                    double inv = 1.0 / cell;
                    for (int i = 0; i < rawPts.Length; i++) {
                        Vector3d p = rawPts[i];
                        var key = ((int)Math.Floor(p.x * inv), (int)Math.Floor(p.y * inv), (int)Math.Floor(p.z * inv));
                        if (map.TryGetValue(key, out var e)) map[key] = (e.sum + p, e.cnt + 1);
                        else map[key] = (p, 1);
                    }
                    return map;
                }
                double lo = Math.Max(1e-9, nomSpacing * 0.1), hi = Math.Max(lo * 2, nomSpacing * 5.0);
                var best = BinPoints(nomSpacing);
                for (int it = 0; it < 18; it++) {
                    double mid = 0.5 * (lo + hi);
                    var binned = BinPoints(mid);
                    if (Math.Abs(binned.Count - targetCount) < Math.Abs(best.Count - targetCount)) best = binned;
                    if (Math.Abs(binned.Count - targetCount) <= Math.Max(10, targetCount * 0.03)) { best = binned; break; }
                    if (binned.Count > targetCount) lo = mid; else hi = mid;
                }
                foreach (var kv in best) {
                    Vector3d cent = kv.Value.sum * (1.0 / kv.Value.cnt);
                    mesh.DistanceToPoint(cent, out int ti);
                    if (ti < 0 || ti >= mesh.TriData.Length) continue;
                    Vector3d n = mesh.TriData[ti].N;
                    // Snap to nearest point on triangle? Keep voxel centroid (matches real voxel downsampling), true normal from nearest tri
                    AddPoint(mesh, cent, n, sigma, rng, pts, nrms, walls);
                }
            } else {
                throw new ArgumentException("unknown pattern: " + pattern);
            }

            double minW = double.PositiveInfinity;
            int thick = 0;
            for (int i = 0; i < walls.Count; i++) {
                double wo = nomSpacing > 0 ? walls[i] / nomSpacing : double.PositiveInfinity;
                if (wo < minW) minW = wo;
                if (wo > 3.0) thick++;
            }
            return new SampleCloud {
                Points = pts.ToArray(),
                TrueNormals = nrms.ToArray(),
                WallThickness = walls.ToArray(),
                ScannerPositions = scanners?.ToArray(),
                NominalSpacing = nomSpacing,
                NoiseSigma = sigma,
                ThickFrac = walls.Count > 0 ? (double)thick / walls.Count : 0,
                MinWallOverSpacing = minW
            };
        }

        static void AddPoint(RawMesh mesh, Vector3d p, Vector3d n, double sigma, Random rng, List<Vector3d> pts, List<Vector3d> nrms, List<double> walls, Vector3d? noiseAlongDir = null)
        {
            double w = double.PositiveInfinity;
            if (mesh.RayCast(p - n * (1e-6 * mesh.Diag), -n, 1e-6 * mesh.Diag, out double tHit, out _)) {
                w = tHit + 1e-6 * mesh.Diag;
            }
            Vector3d q = p;
            if (sigma > 0) {
                double g = Gauss(rng) * sigma;
                Vector3d dir = noiseAlongDir ?? n;
                q = p + dir * g;
            }
            pts.Add(q);
            nrms.Add(n);
            walls.Add(w);
        }

        static double Gauss(Random rng)
        {
            double u1 = Math.Max(1e-12, rng.NextDouble());
            double u2 = rng.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }
    }
}

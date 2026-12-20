using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using gs;
using g3;

namespace LigniteDesktop
{
    /// <summary>
    /// Point cloud to solid for survey volumes (docs/design/LIGNITE_POINT_CLOUD_SURFACE.md): scanned ground points (a drone scan, or NRW laser scanning
    /// ground points) become a closed block over a flat datum with <see cref="MeshAlphaWrap"/>, and the volume above the datum is read from the wrapped mesh.
    /// The block is the library's problem statement, not a survey method: top = the scan points, base = a datum lattice, four walls sampled at the scan
    /// spacing. Coordinates stay in the caller's frame (UTM 32N metres in the real runs); the library gives no translation invariance, only 2^k scale
    /// invariance, so <see cref="Result.Volume"/> is summed about the block centre to keep the cancellation of E 3e5 / N 5.6e6 out of the sum.
    /// </summary>
    public static class ScanVolume
    {
        /// <summary> square window of the block: south-west corner, edge length (m) and the lattice spacing (m) that the grid reference and the walls use </summary>
        public readonly struct Window
        {
            public readonly double X0, Y0, Size, Cell;
            public Window(double x0, double y0, double size, double cell)
            {
                if (!(cell > 0) || !(size >= cell) || Math.Abs(size / cell - Math.Round(size / cell)) > 1e-9) throw new ArgumentException("the window edge must be a whole number of cells");
                X0 = x0; Y0 = y0; Size = size; Cell = cell;
            }
            public int N => (int)Math.Round(Size / Cell);
        }

        public sealed class Result
        {
            public MeshAlphaWrap.WrapStatus Status;
            public DMesh3 Mesh;
            /// <summary> m3 above the datum plane (all of the wrapped solid, which stands on the datum) </summary>
            public double Volume;
            /// <summary> volume of the cell-mean height grid of the same points above the datum (independent of the wrap) </summary>
            public double GridVolume;
            public double Seconds;
            public int InputPoints;
            /// <summary> area (m2) of the cells without a scan point: filled from the nearest cells for the wrap, reported so that a caller sees how much of the surface is not measured </summary>
            public double GapAreaM2;
            /// <summary> empty when closed, manifold and free of self-intersections (MeshRobustRepair.NotCleanReason) </summary>
            public string NotClean;
            public bool Ok => Status == MeshAlphaWrap.WrapStatus.Success && Mesh != null && string.IsNullOrEmpty(NotClean);
            public double RelativeError => (Volume - GridVolume) / GridVolume;
        }

        /// <summary> Cell-mean heights of the points on the window's grid; an empty cell takes the mean of the nearest ring that has points (water, removed buildings). Returns the number of empty cells. </summary>
        public static int CellHeights(IReadOnlyList<Vector3d> points, Window w, out double[,] cellZ)
        {
            int n = w.N;
            var sum = new double[n, n]; var cnt = new int[n, n];
            foreach (Vector3d p in points) {
                int i = (int)Math.Floor((p.x - w.X0) / w.Cell), j = (int)Math.Floor((p.y - w.Y0) / w.Cell);
                if (i < 0 || j < 0 || i >= n || j >= n) continue;
                sum[i, j] += p.z; cnt[i, j]++;
            }
            cellZ = new double[n, n];
            int empty = 0;
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) {
                if (cnt[i, j] > 0) { cellZ[i, j] = sum[i, j] / cnt[i, j]; continue; }
                empty++;
                for (int r = 1; r < n; r++) {
                    double s = 0; int c = 0;
                    for (int di = -r; di <= r; di++) for (int dj = -r; dj <= r; dj++) {
                        if (Math.Max(Math.Abs(di), Math.Abs(dj)) != r) continue;
                        int ii = i + di, jj = j + dj;
                        if (ii < 0 || jj < 0 || ii >= n || jj >= n || cnt[ii, jj] == 0) continue;
                        s += sum[ii, jj] / cnt[ii, jj]; c++;
                    }
                    if (c > 0) { cellZ[i, j] = s / c; break; }
                }
            }
            return empty;
        }

        /// <summary> Input of the wrap: the scan points, one point at the filled height in every empty cell, the datum lattice, and the four walls (a point at every spacing from the datum up to the cell height at the rim). </summary>
        public static List<Vector3d> BlockPoints(IReadOnlyList<Vector3d> scan, Window w, double[,] cellZ, double datumZ)
        {
            int n = w.N;
            var cellHasPoint = new bool[n, n];
            foreach (Vector3d p in scan) {
                int i = (int)Math.Floor((p.x - w.X0) / w.Cell), j = (int)Math.Floor((p.y - w.Y0) / w.Cell);
                if (i >= 0 && j >= 0 && i < n && j < n) cellHasPoint[i, j] = true;
            }
            var pts = new List<Vector3d>(scan);
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++)
                if (!cellHasPoint[i, j]) pts.Add(new Vector3d(w.X0 + (i + 0.5) * w.Cell, w.Y0 + (j + 0.5) * w.Cell, cellZ[i, j]));
            for (int i = 0; i <= n; i++) for (int j = 0; j <= n; j++) pts.Add(new Vector3d(w.X0 + i * w.Cell, w.Y0 + j * w.Cell, datumZ));
            Func<double, double, double> topAt = (x, y) => cellZ[Math.Clamp((int)((x - w.X0) / w.Cell), 0, n - 1), Math.Clamp((int)((y - w.Y0) / w.Cell), 0, n - 1)];
            for (int i = 0; i <= n; i++) for (int side = 0; side < 4; side++) {
                double t = i * w.Cell;
                double x = side == 0 ? w.X0 : side == 1 ? w.X0 + w.Size : w.X0 + t, y = side == 2 ? w.Y0 : side == 3 ? w.Y0 + w.Size : w.Y0 + t;
                double zt = topAt(x, y);
                pts.Add(new Vector3d(x, y, zt));
                for (double z = datumZ + w.Cell; z < zt - 0.5 * w.Cell; z += w.Cell) pts.Add(new Vector3d(x, y, z));
            }
            return pts;
        }

        /// <summary>
        /// Wraps the block of <paramref name="scan"/> and measures it. <paramref name="alphaFactor"/> x the spacing is the wrap's Alpha (bridges gaps up to that size),
        /// <paramref name="offsetFactor"/> x the spacing its Offset: the offset surface lies that far outside the points, so the volume is high by about
        /// offset x surface area (0.001 x 4 m = 4 mm over a 250 m block: 0.1 % of a 30 m high block).
        /// </summary>
        public static Result WrapVolume(IReadOnlyList<Vector3d> scan, Window w, double datumZ, double alphaFactor = 2.5, double offsetFactor = 0.001, Func<bool> cancel = null)
        {
            int empty = CellHeights(scan, w, out double[,] cellZ);
            int n = w.N;
            double grid = 0;
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) grid += (cellZ[i, j] - datumZ) * w.Cell * w.Cell;
            List<Vector3d> input = BlockPoints(scan, w, cellZ, datumZ);
            var wrap = new MeshAlphaWrap(input) { Alpha = alphaFactor * w.Cell, Offset = offsetFactor * w.Cell };
            if (cancel != null) wrap.CancelF = cancel;
            var sw = Stopwatch.StartNew();
            wrap.Compute();
            sw.Stop();
            var res = new Result { GapAreaM2 = empty * w.Cell * w.Cell, Status = wrap.Status, Mesh = wrap.Result, GridVolume = grid, Seconds = sw.Elapsed.TotalSeconds, InputPoints = input.Count };
            if (wrap.Result != null) {
                res.NotClean = MeshRobustRepair.NotCleanReason(wrap.Result) ?? "";
                res.Volume = VolumeAbout(wrap.Result, new Vector3d(w.X0 + w.Size / 2, w.Y0 + w.Size / 2, datumZ));
            }
            return res;
        }

        /// <summary> Volume of a closed mesh as the sum of signed tetrahedra about <paramref name="origin"/> (cancellation of a far-away frame stays out of the sum). </summary>
        public static double VolumeAbout(DMesh3 mesh, Vector3d origin)
        {
            double v6 = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                v6 += (mesh.GetVertex(tri.a) - origin).Dot((mesh.GetVertex(tri.b) - origin).Cross(mesh.GetVertex(tri.c) - origin));
            }
            return v6 / 6.0;
        }

        /// <summary>
        /// A simulated drone scan of a height field: one point per cell at a random place inside the cell (a thinned scan is scattered, not a lattice),
        /// with the height from <paramref name="height"/> plus uniform noise of +/- <paramref name="noiseM"/>/2 (a few cm for laser scanning).
        /// </summary>
        public static List<Vector3d> SimulateScan(Func<double, double, double> height, Window w, double noiseM, int seed)
        {
            var rnd = new Random(seed);
            int n = w.N;
            var pts = new List<Vector3d>(n * n);
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) {
                double x = w.X0 + (i + rnd.NextDouble()) * w.Cell, y = w.Y0 + (j + rnd.NextDouble()) * w.Cell;
                pts.Add(new Vector3d(x, y, height(x, y) + noiseM * (rnd.NextDouble() - 0.5)));
            }
            return pts;
        }

        /// <summary> Reads the little-endian float64 x,y,z triples that tools/lidar_ground_points.py writes (UTM 32N metres). </summary>
        public static List<Vector3d> ReadXyzF64(string path)
        {
            byte[] b = File.ReadAllBytes(path);
            int m = b.Length / 24;
            var pts = new List<Vector3d>(m);
            for (int k = 0; k < m; k++) pts.Add(new Vector3d(BitConverter.ToDouble(b, k * 24), BitConverter.ToDouble(b, k * 24 + 8), BitConverter.ToDouble(b, k * 24 + 16)));
            return pts;
        }
        // ---- height-field paths on the same scan (docs/design/LIGNITE_POINT_CLOUD_SURFACE.md, #2969): no solid, the top surface only ----

        /// <summary> Height grid of the cell-mean heights: node (i, j) at the cell centre, so the grid paths snap every point to its cell centre. </summary>
        public static HeightGrid CellGrid(double[,] cellZ, Window w)
        {
            int n = w.N;
            var z = new double[n * n];
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) z[i + n * j] = cellZ[i, j];
            return new HeightGrid(z, n, n, w.X0 + 0.5 * w.Cell, w.Y0 + 0.5 * w.Cell, w.Cell);
        }

        /// <summary> Greedy insertion TIN (Garland and Heckbert) with vertex removal: every grid node within <paramref name="maxError"/> of the TIN. Null if it fails. </summary>
        public static DMesh3 GreedyTin(HeightGrid g, double maxError, Func<bool> cancel = null)
        {
            var t = new TerrainGreedyTIN(g.Z, g.NX, g.NY, g.X0, g.Y0, g.CellSize) { MaxError = maxError, RemoveVertices = true };
            if (cancel != null) t.CancelF = cancel;
            return t.Compute() ? t.Result : null;
        }

        /// <summary> Error-driven constrained Delaunay TIN (<see cref="TerrainGridTin"/>): surface error at most <paramref name="epsilon"/>. Null unless the status is Ok. </summary>
        public static DMesh3 GridTin(HeightGrid g, double epsilon, Func<bool> cancel = null)
        {
            var t = new TerrainGridTin { Grid = g, Epsilon = epsilon };
            if (cancel != null) t.CancelF = cancel;
            return t.Compute() && t.Status == TerrainGridTinStatus.Ok ? t.Result : null;
        }

        /// <summary> The scan plus one point at the filled height in every cell without a point (the same fill as the wrap's block); <paramref name="gapAreaM2"/> is the area of those cells. </summary>
        public static List<Vector3d> FillGaps(IReadOnlyList<Vector3d> scan, Window w, out double gapAreaM2)
        {
            int empty = CellHeights(scan, w, out double[,] cz);
            var has = new bool[w.N, w.N];
            foreach (Vector3d p in scan) {
                int i = (int)Math.Floor((p.x - w.X0) / w.Cell), j = (int)Math.Floor((p.y - w.Y0) / w.Cell);
                if (i >= 0 && j >= 0 && i < w.N && j < w.N) has[i, j] = true;
            }
            var pts = new List<Vector3d>(scan);
            for (int i = 0; i < w.N; i++) for (int j = 0; j < w.N; j++)
                if (!has[i, j]) pts.Add(new Vector3d(w.X0 + (i + 0.5) * w.Cell, w.Y0 + (j + 0.5) * w.Cell, cz[i, j]));
            gapAreaM2 = empty * w.Cell * w.Cell;
            return pts;
        }

        /// <summary>
        /// 2.5D dual contouring straight from the points (no grid snapping): sharp crests and toes, quadtree merge by <paramref name="tolerance"/> (RMS distance). The dual
        /// contouring covers only where there are points; with <paramref name="fillGaps"/> (default) the empty cells are filled as for the wrap, and <paramref name="gapAreaM2"/>
        /// says how much area that was (interim until the library reports uncovered area, #2974). Null if it fails.
        /// </summary>
        public static DMesh3 DualContour(List<Vector3d> scan, Window w, double tolerance, out double gapAreaM2, bool fillGaps = true, Func<bool> cancel = null)
        {
            List<Vector3d> input = scan;
            if (fillGaps) input = FillGaps(scan, w, out gapAreaM2);
            else { int e = CellHeights(scan, w, out _); gapAreaM2 = e * w.Cell * w.Cell; }
            var d = new TerrainDualContouring(input) { CellSize = w.Cell, Tolerance = tolerance };
            if (cancel != null) d.CancelF = cancel;
            return d.Compute() ? d.Result : null;
        }

        public static DMesh3 DualContour(List<Vector3d> scan, Window w, double tolerance) { return DualContour(scan, w, tolerance, out _); }

        /// <summary> Volume of a height-field mesh above the datum (sum of the prisms under its triangles) and its footprint; flipped = triangles that are not counter-clockwise seen from above. </summary>
        public static double HeightFieldVolume(DMesh3 mesh, double datumZ, out double footprint, out int flipped)
        {
            double vol = 0; footprint = 0; flipped = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                double ar = 0.5 * ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
                if (ar <= 0) flipped++;
                ar = Math.Abs(ar);
                footprint += ar; vol += ar * ((a.z + b.z + c.z) / 3 - datumZ);
            }
            return vol;
        }

        /// <summary> Height of a height-field mesh at (x, y) (null outside its footprint), by a bin lookup of its triangles. </summary>
        public static Func<double, double, double?> HeightLookup(DMesh3 mesh, Window w)
        {
            double bs = 2 * w.Cell;
            var bins = new Dictionary<(int, int), List<int>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                int i0 = (int)Math.Floor((Math.Min(a.x, Math.Min(b.x, c.x)) - w.X0) / bs), i1 = (int)Math.Floor((Math.Max(a.x, Math.Max(b.x, c.x)) - w.X0) / bs);
                int j0 = (int)Math.Floor((Math.Min(a.y, Math.Min(b.y, c.y)) - w.Y0) / bs), j1 = (int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - w.Y0) / bs);
                for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) {
                    if (!bins.TryGetValue((i, j), out List<int> l)) bins[(i, j)] = l = new List<int>();
                    l.Add(t);
                }
            }
            return (x, y) => {
                if (!bins.TryGetValue(((int)Math.Floor((x - w.X0) / bs), (int)Math.Floor((y - w.Y0) / bs)), out List<int> l)) return null;
                foreach (int t in l) {
                    Index3i tri = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                    double d = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
                    if (d == 0) continue;
                    double u = ((x - a.x) * (c.y - a.y) - (c.x - a.x) * (y - a.y)) / d, v = ((b.x - a.x) * (y - a.y) - (x - a.x) * (b.y - a.y)) / d;
                    if (u < -1e-9 || v < -1e-9 || u + v > 1 + 1e-9) continue;
                    return a.z + u * (b.z - a.z) + v * (c.z - a.z);
                }
                return null;
            };
        }

        /// <summary> Vertical distance of a height-field mesh from the scan points (the 99th percentile): the honest accuracy, as the points are the data. Points outside the footprint are skipped. </summary>
        public static double RawP99(DMesh3 mesh, IReadOnlyList<Vector3d> scan, Window w)
        {
            var look = HeightLookup(mesh, w);
            var err = new List<double>(scan.Count);
            foreach (Vector3d p in scan) { double? z = look(p.x, p.y); if (z.HasValue) err.Add(Math.Abs(z.Value - p.z)); }
            if (err.Count == 0) return double.NaN;
            err.Sort();
            return err[Math.Min(err.Count - 1, (int)(err.Count * 0.99))];
        }

        /// <summary> Largest vertical distance of the mesh from the nodes of the grid it was built from (what the grid paths guarantee); nodes outside the footprint are skipped. </summary>
        public static double NodeError(DMesh3 mesh, HeightGrid g, Window w)
        {
            var look = HeightLookup(mesh, w);
            double max = 0;
            for (int i = 0; i < g.NX; i++) for (int j = 0; j < g.NY; j++) { double? z = look(g.X(i), g.Y(j)); if (z.HasValue) max = Math.Max(max, Math.Abs(z.Value - g[i, j])); }
            return max;
        }
    }

    /// <summary>
    /// The scan-to-surface check of the demo (button and MCP tool <c>scan_surface</c>): a drone scan of the current ground is simulated in real UTM coordinates
    /// (the demo's store frame plus its UTM origin), or a thinned real laser scan (tools/lidar_ground_points.py) is read, and the surface paths of
    /// <see cref="ScanVolume"/> are run on it and compared with an independent volume of the ground. Every row is a measurement, a failed path is a row with its status.
    /// </summary>
    public static class ScanSurvey
    {
        public sealed class Row
        {
            public string Path = "";
            public string Status = "";
            public int Triangles;
            public double Seconds, VolumeM3, VolumeVsReference, RawP99M;
            public string Note = "";
            public DMesh3 Mesh;
        }

        public sealed class Report
        {
            public double EastingOfWindow, NorthingOfWindow, SizeM, CellM, DatumZ, ReferenceVolumeM3, GridVolumeM3, GapAreaM2;
            /// <summary> true when the reference is the grid volume of the scan points themselves (a file has no independent ground): the volume ratios are then consistency checks of the surface paths, not a validation against the ground </summary>
            public bool ReferenceIsGrid;
            public bool Cancelled;
            public int Points;
            public string Source = "";
            public List<Row> Rows = new List<Row>();
        }

        /// <summary> the largest window in cells: the wrap takes about 30 s for 660,000 points (docs/design/LIGNITE_POINT_CLOUD_SURFACE.md) </summary>
        public const int MaxCells = 250000;

        /// <summary>
        /// Simulated scan of <paramref name="ground"/> (height function in the store frame) in a window of the store, put into UTM by adding the origin; or, with
        /// <paramref name="scan"/>, the given points (UTM) in the window (x0, y0 in UTM). <paramref name="reference"/> is the independent volume of the ground above the datum.
        /// </summary>
        public static Report Run(Func<double, double, double> ground, double originE, double originN, double x0, double y0, double size, double cell,
            double noiseM, int seed, List<Vector3d> scan, string[] paths, Func<bool> cancel = null)
        {
            var w = new ScanVolume.Window(scan == null ? x0 + originE : x0, scan == null ? y0 + originN : y0, size, cell);
            if (w.N * (long)w.N > MaxCells) throw new ArgumentException("the window has more than " + MaxCells + " cells: use a larger cell or a smaller window");
            var rep = new Report { EastingOfWindow = w.X0, NorthingOfWindow = w.Y0, SizeM = size, CellM = cell, Source = scan == null ? "simulated drone scan" : "laser scan file" };
            List<Vector3d> pts = scan;
            double reference = double.NaN;
            if (pts == null) {
                Func<double, double, double> utm = (x, y) => ground(x - originE, y - originN);
                pts = ScanVolume.SimulateScan(utm, w, noiseM, seed);
            }
            rep.Points = pts.Count;
            double zmin = double.MaxValue;
            foreach (Vector3d p in pts) zmin = Math.Min(zmin, p.z);
            if (ground != null && scan == null) { double zm2 = double.MaxValue; for (double x = 0; x < size; x += cell) for (double y = 0; y < size; y += cell) zm2 = Math.Min(zm2, ground(w.X0 + x - originE, w.Y0 + y - originN)); zmin = Math.Min(zmin, zm2); }
            rep.DatumZ = Math.Floor(zmin) - 10;
            if (ground != null && scan == null) {
                // independent reference: the ground function itself on a 1 m lattice (the scan sees it only at one point per cell)
                double sum = 0; long cnt = 0;
                for (double x = 0.5; x < size; x += 1.0) for (double y = 0.5; y < size; y += 1.0) { sum += ground(w.X0 + x - originE, w.Y0 + y - originN) - rep.DatumZ; cnt++; }
                reference = sum / cnt * size * size;
            }
            ScanVolume.CellHeights(pts, w, out double[,] cz);
            double grid = 0;
            for (int i = 0; i < w.N; i++) for (int j = 0; j < w.N; j++) grid += (cz[i, j] - rep.DatumZ) * cell * cell;
            rep.GridVolumeM3 = grid;
            rep.ReferenceIsGrid = double.IsNaN(reference);
            rep.ReferenceVolumeM3 = double.IsNaN(reference) ? grid : reference;
            foreach (string path in paths) {
                if (cancel != null && cancel()) { rep.Cancelled = true; break; }
                var row = new Row { Path = path };
                try {
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    DMesh3 mesh = null;
                    if (path == "wrap") {
                        var r = ScanVolume.WrapVolume(pts, w, rep.DatumZ, cancel: cancel);
                        row.Status = r.Ok ? "ok" : r.Status + (string.IsNullOrEmpty(r.NotClean) ? "" : ": " + r.NotClean);
                        row.Triangles = r.Mesh?.TriangleCount ?? 0; row.VolumeM3 = r.Volume; rep.GapAreaM2 = r.GapAreaM2;
                        row.Mesh = r.Mesh;
                        row.Note = "solid with datum base and walls; the offset makes it slightly high";
                    } else {
                        HeightGrid g = ScanVolume.CellGrid(cz, w);
                        if (path == "greedy") mesh = ScanVolume.GreedyTin(g, 0.2, cancel);
                        else if (path == "gridtin") mesh = ScanVolume.GridTin(g, 0.2, cancel);
                        else if (path == "dual") { mesh = ScanVolume.DualContour(pts, w, 0.15, out double gap, true, cancel); rep.GapAreaM2 = gap; }
                        else { row.Status = "unknown path"; rep.Rows.Add(row); continue; }
                        row.Status = mesh == null ? "failed" : "ok";
                        row.Mesh = mesh;
                        if (mesh != null) {
                            row.Triangles = mesh.TriangleCount;
                            row.VolumeM3 = ScanVolume.HeightFieldVolume(mesh, rep.DatumZ, out double foot, out int flipped);
                            if (flipped > 0) row.Status = "flipped triangles: " + flipped;
                            row.VolumeM3 *= (size * size) / foot;      // the TINs end half a cell inside the window: the mean height over the covered area times the window area
                            row.RawP99M = ScanVolume.RawP99(mesh, pts, w);
                            row.Note = path == "dual" ? "straight from the points; gaps filled" : "on the cell-mean grid, error bound 0.2 m against the grid nodes";
                        }
                    }
                    sw.Stop(); row.Seconds = sw.Elapsed.TotalSeconds;
                    if (cancel != null && cancel()) { rep.Cancelled = true; row.Status = "cancelled"; rep.Rows.Add(row); break; }
                    row.VolumeVsReference = row.VolumeM3 / rep.ReferenceVolumeM3 - 1.0;
                } catch (Exception ex) { row.Status = "exception: " + ex.Message; }
                rep.Rows.Add(row);
            }
            return rep;
        }
    }
}

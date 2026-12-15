using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> how the excavator cut edits the terrain </summary>
    public enum DigMode
    {
        /// <summary> the cut is an exact Boolean difference (terrain chunk solid minus the swept bucket-wheel volume); 3D cuts and overhangs are kept (default) </summary>
        ExactBoolean = 0,
        /// <summary> the cut lowers the 1 m height grid column by column (<see cref="DgmTileStore.CarveSector"/>) </summary>
        HeightGrid = 1
    }

    /// <summary> one logged cut of <see cref="DgmTileStore.Carve"/> </summary>
    public sealed class DigCutRecord
    {
        public int Seq;
        public DigMode RequestedMode, UsedMode;
        /// <summary> true if the Boolean was refused or not clean and the cut was made on the height grid instead (nothing of the Boolean was committed) </summary>
        public bool FellBack;
        /// <summary> why the Boolean was not used: "", a status, or the NotCleanReason of a result </summary>
        public string Reason = "";
        public int ChunksCut;
        public double Ms;
        public long TrisBefore, TrisAfter;
        /// <summary> volume removed per the Boolean (sum of chunk solid volumes before minus after) </summary>
        public double ExactRemovedM3;
        /// <summary> polar quadrature of the cut envelope over the bilinear terrain: what the sweep takes out of the ground </summary>
        public double AnalyticSweepM3;
        /// <summary> sum of the column height drops written to the grid (what the mass balance consumes) </summary>
        public double GridRemovedM3;
        /// <summary> cells whose ground has a cavity below the top surface after this cut (3D result the grid cannot show) </summary>
        public int OverhangCells;
        /// <summary> shared seam planes between two cut chunks whose vertex sets differ after the cut (must be 0: a mismatch is a crack) </summary>
        public int SeamMismatches;
        /// <summary> largest difference (m) between the two chunks' top heights at a shared border cell </summary>
        public double SeamMaxHeightDelta;
        /// <summary> times the cutter was translated by 8 micrometres to keep its vertices off the chunk seam planes </summary>
        public int CutterShifts;
        public bool Clean => !FellBack && Reason.Length == 0;
        public override string ToString() =>
            $"cut #{Seq} {UsedMode}{(FellBack ? " (fell back: " + Reason + ")" : "")} chunks={ChunksCut} {Ms:F0} ms tris {TrisBefore}->{TrisAfter} exact={ExactRemovedM3:F1} analytic={AnalyticSweepM3:F1} grid={GridRemovedM3:F1} m3 overhang={OverhangCells}";
    }

    static class SeamListExt
    {
        public static bool SequenceEqualTo(this List<(double, double)> a, List<(double, double)> b)
        {
            if (a.Count != b.Count) return false;
            for (int i = 0; i < a.Count; ++i) if (a[i] != b[i]) return false;
            return true;
        }
    }

    /// <summary>
    /// Exact Boolean digging on the 1 m height grid of a <see cref="DgmTileStore"/>. The ground is a uniform 2D grid of chunk columns of
    /// <see cref="ChunkCells"/> x <see cref="ChunkCells"/> cells; each chunk is a closed solid (the terrain top surface, side walls, flat bottom at ZMin) built lazily from the grid.
    /// Adjacent chunks share their border sample column. A cut is the exact difference chunk solid minus the cutter solid
    /// (<see cref="ExactMeshBoolean"/> with SafeRounding: the inputs are closed by construction, so the verification and repair stages of the
    /// SolidBooleanPipeline would only add time) for every chunk the cutter's bounding box meets, in parallel; the cut is atomic: if one chunk
    /// is refused or not clean, none is committed and the caller falls back to the height grid. The grid is updated from the result (highest surface
    /// above every cell), so renderer, planner, flow and volumes keep consuming it. A chunk whose cells were changed by something else (dumps, grid cuts)
    /// is rebuilt from the grid (hash check), which drops its 3D detail.
    /// </summary>
    public sealed class ExactDigWorld
    {
        public static int ChunkCells = 64;   // tunable for experiments only

        sealed class Chunk
        {
            public DMesh3 Mesh;
            public DMeshAABBTree3 Tree;
            public ulong Hash;
            public int OverhangCells;
        }

        DgmTileStore _store;
        Dictionary<long, Chunk> _chunks = new Dictionary<long, Chunk>();

        public ExactDigWorld(DgmTileStore store) { _store = store; }

        public int ChunkCount => _chunks.Count;
        public int TotalTriangles { get { long n = 0; foreach (var c in _chunks.Values) n += c.Mesh.TriangleCount; return (int)Math.Min(int.MaxValue, n); } }

        /// <summary> a copy for a cloned store; chunk solids are never modified in place, so they are shared </summary>
        internal ExactDigWorld CloneFor(DgmTileStore store)
            => new ExactDigWorld(store) { _chunks = new Dictionary<long, Chunk>(_chunks) };

        static long Key(int cx, int cy) => ((long)cy << 32) | (uint)cx;

        int MaxSampleX => _store.TilesX * DgmTileStore.TileSize - 1;
        int MaxSampleY => _store.TilesY * DgmTileStore.TileSize - 1;

        // sample column range of a chunk (inclusive; neighbours share the border column)
        void Range(int cx, int cy, out int x0, out int x1, out int y0, out int y1)
        {
            x0 = cx * ChunkCells; x1 = Math.Min(x0 + ChunkCells, MaxSampleX);
            y0 = cy * ChunkCells; y1 = Math.Min(y0 + ChunkCells, MaxSampleY);
        }

        ulong HashCells(int x0, int x1, int y0, int y1)
        {
            ulong h = 14695981039346656037UL;
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    h ^= _store.RawCell(x, y);
                    h *= 1099511628211UL;
                }
            return h;
        }

        Chunk Build(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            int nx = x1 - x0, ny = y1 - y0;
            double zb = _store.ZMin;
            var m = new DMesh3();
            var top = new int[nx + 1, ny + 1];
            var bot = new int[nx + 1, ny + 1];
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    double x = x0 + i + 0.5, y = y0 + j + 0.5;
                    double zt = Math.Max(zb + 0.5, _store.CellHeight(x0 + i, y0 + j));
                    top[i, j] = m.AppendVertex(new Vector3d(x, y, zt));
                    bot[i, j] = m.AppendVertex(new Vector3d(x, y, zb));
                }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            for (int i = 0; i < nx; ++i) {
                m.AppendTriangle(top[i, 0], bot[i, 0], bot[i + 1, 0]);
                m.AppendTriangle(top[i, 0], bot[i + 1, 0], top[i + 1, 0]);
                m.AppendTriangle(top[i, ny], top[i + 1, ny], bot[i + 1, ny]);
                m.AppendTriangle(top[i, ny], bot[i + 1, ny], bot[i, ny]);
            }
            for (int j = 0; j < ny; ++j) {
                m.AppendTriangle(top[0, j], top[0, j + 1], bot[0, j + 1]);
                m.AppendTriangle(top[0, j], bot[0, j + 1], bot[0, j]);
                m.AppendTriangle(top[nx, j], bot[nx, j], bot[nx, j + 1]);
                m.AppendTriangle(top[nx, j], bot[nx, j + 1], top[nx, j + 1]);
            }
            return new Chunk { Mesh = m, Hash = HashCells(x0, x1, y0, y1) };
        }

        /// <summary> the chunk for (cx, cy), rebuilt from the grid if the grid changed under it </summary>
        Chunk Get(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            long k = Key(cx, cy);
            if (_chunks.TryGetValue(k, out var c) && c.Hash == HashCells(x0, x1, y0, y1)) return c;
            c = Build(cx, cy);
            _chunks[k] = c;
            return c;
        }

        // ------------------------------------------------------------------ cutter

        /// <summary>
        /// The reach envelope of the wheel as a closed solid: the sector [axis - lo, axis + hi] of the ring rIn..rOut from floorZ up to floorZ + window, with the face leaning
        /// back at the batter beyond rOut (same envelope as the height-grid cut). rIn is raised to 0.5 m (no axis singularity). Null if empty.
        /// </summary>
        public static DMesh3 BuildCutter(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter, double zMin)
        {
            double floor = Math.Max(floorZ, zMin + 1.0);
            double top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5);
            if (!(rOut - r0 > 0.01) || lo + hi <= 1e-9) return null;
            var prof = new List<(double r, double z)> { (r0, floor), (rOut, floor) };
            if (tanBatter > 0.05) {
                double rB = rOut + Math.Min((top - floor) / tanBatter, 80.0);
                double zB = Math.Min(top, floor + (rB - rOut) * tanBatter);
                prof.Add((rB, zB));
                if (zB < top - 1e-9) prof.Add((rB, top));
            } else prof.Add((rOut, top));
            prof.Add((r0, top));
            int m = prof.Count;

            double total = lo + hi;
            bool full = total >= 2 * Math.PI - 1e-9;
            if (full) total = 2 * Math.PI;
            int segs = Math.Max(1, (int)Math.Ceiling(total / (2.0 * Math.PI / 180.0)));
            double a0 = axis - lo;
            var mesh = new DMesh3();
            int slices = full ? segs : segs + 1;
            var v = new int[slices, m];
            for (int k = 0; k < slices; ++k) {
                double th = a0 + total * k / segs, c = Math.Cos(th), s = Math.Sin(th);
                for (int i = 0; i < m; ++i) v[k, i] = mesh.AppendVertex(new Vector3d(px + prof[i].r * c, py + prof[i].r * s, prof[i].z));
            }
            Vector3d Ref(int k0, int k1)
            {
                double cr = 0, cz = 0;
                for (int i = 0; i < m; ++i) { cr += prof[i].r; cz += prof[i].z; }
                cr /= m; cz /= m;
                double th = a0 + total * 0.5 * (k0 + k1) / segs;
                return new Vector3d(px + cr * Math.Cos(th), py + cr * Math.Sin(th), cz);
            }
            void Add(int a, int b, int c, Vector3d reference)
            {
                Vector3d pa = mesh.GetVertex(a), pb = mesh.GetVertex(b), pc = mesh.GetVertex(c);
                Vector3d n = (pb - pa).Cross(pc - pa);
                Vector3d ctr = (pa + pb + pc) / 3.0;
                if (n.Dot(ctr - reference) >= 0) mesh.AppendTriangle(a, b, c); else mesh.AppendTriangle(a, c, b);
            }
            for (int k = 0; k < segs; ++k) {
                int ka = k, kb = full ? (k + 1) % segs : k + 1;
                Vector3d rf = Ref(k, k + 1);
                for (int i = 0; i < m; ++i) {
                    int j = (i + 1) % m;
                    Add(v[ka, i], v[kb, i], v[kb, j], rf);
                    Add(v[ka, i], v[kb, j], v[ka, j], rf);
                }
            }
            if (!full) {
                Vector3d rs = Ref(0, 1), re = Ref(segs - 1, segs);
                for (int i = 1; i < m - 1; ++i) {
                    Add(v[0, 0], v[0, i], v[0, i + 1], rs);
                    Add(v[segs, 0], v[segs, i], v[segs, i + 1], re);
                }
            }
            return mesh;
        }

        const double SeamTol = 1e-7;

        static bool OnSeamPlane(DMesh3 m)
        {
            double c = ChunkCells;
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                double fx = (p.x - 0.5) / c, fy = (p.y - 0.5) / c;
                if (Math.Abs(fx - Math.Round(fx)) * c < SeamTol || Math.Abs(fy - Math.Round(fy)) * c < SeamTol) return true;
            }
            return false;
        }

        /// <summary>
        /// Two chunks are cut by two independent Booleans, so a cutter vertex or face exactly on a seam plane (x or y = k * ChunkCells + 0.5, which a 1 m grid and
        /// round machine positions hit all the time) would be imprinted by one chunk and only touched by the other. Simulation of simplicity: the cutter is translated by a
        /// few 2^-17 m (8 micrometres) steps until no vertex lies within 1e-7 m of a seam plane; the cut volume changes by far less than the grid quantum.
        /// Returns the number of shifts (0 in the generic case).
        /// </summary>
        static int AvoidSeamPlanes(DMesh3 cutter)
        {
            int n = 0;
            while (n < 8 && OnSeamPlane(cutter)) {
                ++n;
                double d = n * Math.Pow(2, -17);
                MeshTransforms.Translate(cutter, new Vector3d(d, d * 0.618, 0));
            }
            return n;
        }

        public static double SignedVolume(DMesh3 mesh)
        {
            double vol = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                vol += mesh.GetVertex(t.a).Cross(mesh.GetVertex(t.b)).Dot(mesh.GetVertex(t.c)) / 6.0;
            }
            return vol;
        }

        // ------------------------------------------------------------------ cut

        /// <summary>
        /// One Boolean cut. Returns false (and changes nothing) if the cutter is empty, a chunk Boolean fails or a result is not clean
        /// (<paramref name="rec"/>.Reason tells why); otherwise the grid is updated, <paramref name="touchedTiles"/> lists the tiles written and true is returned.
        /// </summary>
        internal bool TryCut(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter,
            DigCutRecord rec, HashSet<int> touchedTiles, out double gridRemovedM3, bool fullCheck = false)
        {
            gridRemovedM3 = 0;
            var sw = Stopwatch.StartNew();
            DMesh3 cutter = BuildCutter(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter, _store.ZMin);
            if (cutter == null) { rec.Reason = "empty cutter"; return false; }
            double sv = SignedVolume(cutter);
            if (sv < 0) { cutter.ReverseOrientation(); }
            rec.CutterShifts = AvoidSeamPlanes(cutter);
            AxisAlignedBox3d cb = cutter.GetBounds();
            double floor = Math.Max(floorZ, _store.ZMin + 1.0);

            int ix0 = Math.Max(0, (int)Math.Floor(cb.Min.x - 1)), ix1 = Math.Min(MaxSampleX, (int)Math.Ceiling(cb.Max.x));
            int iy0 = Math.Max(0, (int)Math.Floor(cb.Min.y - 1)), iy1 = Math.Min(MaxSampleY, (int)Math.Ceiling(cb.Max.y));
            if (ix1 < ix0 || iy1 < iy0) { rec.Reason = "outside terrain"; return false; }

            // chunks the cutter meets whose ground reaches above the cutter floor
            var work = new List<(int cx, int cy)>();
            for (int cy = iy0 / ChunkCells; cy <= iy1 / ChunkCells; ++cy)
                for (int cx = ix0 / ChunkCells; cx <= ix1 / ChunkCells; ++cx) {
                    Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                    double maxH = double.MinValue;
                    for (int y = Math.Max(y0, iy0); y <= Math.Min(y1, iy1); ++y)
                        for (int x = Math.Max(x0, ix0); x <= Math.Min(x1, ix1); ++x)
                            maxH = Math.Max(maxH, _store.CellHeight(x, y));
                    if (maxH > floor + 0.02) work.Add((cx, cy));
                }
            if (work.Count == 0) { rec.UsedMode = DigMode.ExactBoolean; rec.Ms = sw.Elapsed.TotalMilliseconds; return true; }

            var chunks = new Chunk[work.Count];
            for (int i = 0; i < work.Count; ++i) chunks[i] = Get(work[i].cx, work[i].cy);

            var results = new DMesh3[work.Count];
            var errors = new string[work.Count];
            var before = new double[work.Count];
            var after = new double[work.Count];
            Parallel.For(0, work.Count, i => {
                try {
                    before[i] = SignedVolume(chunks[i].Mesh);
                    var op = new ExactMeshBoolean(chunks[i].Mesh, cutter, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
                    bool ok = op.Compute();
                    if (!ok || op.Result == null) { errors[i] = $"boolean {op.Status}: {op.Error}"; return; }
                    if (!op.RoundingClean) { errors[i] = "rounding not clean"; return; }
                    string nc = MeshRobustRepair.NotCleanReason(op.Result, fullCheck);
                    if (nc.Length > 0) { errors[i] = nc; return; }
                    results[i] = op.Result;
                    after[i] = SignedVolume(op.Result);
                } catch (Exception e) { errors[i] = "exception " + e.GetType().Name + ": " + e.Message; }
            });
            for (int i = 0; i < work.Count; ++i)
                if (errors[i] != null) { rec.Reason = $"chunk ({work[i].cx},{work[i].cy}): {errors[i]}"; rec.Ms = sw.Elapsed.TotalMilliseconds; return false; }

            // commit: new immutable chunk objects, then the grid from the highest surface above each cell
            int nx = ix1 - ix0 + 1, ny = iy1 - iy0 + 1;
            var best = new double[nx * ny];
            Array.Fill(best, double.NaN);
            var overhang = new bool[nx * ny];
            var newChunks = new Chunk[work.Count];
            var cellZ = new double[work.Count][];
            Parallel.For(0, work.Count, i => {
                var mesh = results[i];
                var tree = new DMeshAABBTree3(mesh, true);
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                int ax0 = Math.Max(x0, ix0), ax1 = Math.Min(x1, ix1), ay0 = Math.Max(y0, iy0), ay1 = Math.Min(y1, iy1);
                var zs = new double[(ax1 - ax0 + 1) * (ay1 - ay0 + 1)];
                double zTopRay = _store.ZMax + 10.0, zBot = _store.ZMin;
                int idx = 0;
                for (int y = ay0; y <= ay1; ++y)
                    for (int x = ax0; x <= ax1; ++x, ++idx) {
                        // border cells: step 1 micrometre into this chunk so the ray does not run along a wall
                        double ex = (x == x0 ? 1e-6 : (x == x1 ? -1e-6 : 0.0)), ey = (y == y0 ? 1e-6 : (y == y1 ? -1e-6 : 0.0));
                        double fx = x + 0.5 + ex, fy = y + 0.5 + ey;
                        int t = tree.FindNearestHitTriangle(new Ray3d(new Vector3d(fx, fy, zTopRay), new Vector3d(0, 0, -1)));
                        if (t == DMesh3.InvalidID) { zs[idx] = double.NaN; continue; }
                        IntrRay3Triangle3 q = MeshQueries.TriangleIntersection(mesh, t, new Ray3d(new Vector3d(fx, fy, zTopRay), new Vector3d(0, 0, -1)));
                        zs[idx] = zTopRay - q.RayParameter;
                    }
                cellZ[i] = zs;
                newChunks[i] = new Chunk { Mesh = mesh, Tree = tree };
            });

            double seamDelta = 0;
            for (int i = 0; i < work.Count; ++i) {
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                int ax0 = Math.Max(x0, ix0), ax1 = Math.Min(x1, ix1), ay0 = Math.Max(y0, iy0), ay1 = Math.Min(y1, iy1);
                int idx = 0;
                for (int y = ay0; y <= ay1; ++y)
                    for (int x = ax0; x <= ax1; ++x, ++idx) {
                        double z = cellZ[i][idx];
                        if (double.IsNaN(z)) continue;
                        int c = (y - iy0) * nx + (x - ix0);
                        if (double.IsNaN(best[c])) best[c] = z;
                        else { seamDelta = Math.Max(seamDelta, Math.Abs(z - best[c])); if (z > best[c]) best[c] = z; }
                    }
            }

            rec.SeamMaxHeightDelta = seamDelta;
            rec.SeamMismatches = CountSeamMismatches(work, results);

            // overhang detection: a ray from just above the bottom must hit the top surface first
            for (int i = 0; i < work.Count; ++i) {
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                int ax0 = Math.Max(x0, ix0), ax1 = Math.Min(x1, ix1), ay0 = Math.Max(y0, iy0), ay1 = Math.Min(y1, iy1);
                int cnt = 0;
                for (int y = ay0; y <= ay1; ++y)
                    for (int x = ax0; x <= ax1; ++x) {
                        double ex = (x == x0 ? 1e-6 : (x == x1 ? -1e-6 : 0.0)), ey = (y == y0 ? 1e-6 : (y == y1 ? -1e-6 : 0.0));
                        var ray = new Ray3d(new Vector3d(x + 0.5 + ex, y + 0.5 + ey, _store.ZMin + 1e-3), new Vector3d(0, 0, 1));
                        int t = newChunks[i].Tree.FindNearestHitTriangle(ray);
                        if (t == DMesh3.InvalidID) continue;
                        double zHit = _store.ZMin + 1e-3 + MeshQueries.TriangleIntersection(newChunks[i].Mesh, t, ray).RayParameter;
                        double zTop = best[(y - iy0) * nx + (x - ix0)];
                        if (!double.IsNaN(zTop) && zHit < zTop - 0.02) { ++cnt; overhang[(y - iy0) * nx + (x - ix0)] = true; }
                    }
                newChunks[i].OverhangCells = cnt;
            }

            // grid update (same column accounting as the height-grid cut)
            double span = Math.Max(1.0, _store.ZMax - _store.ZMin);
            double removed = 0;
            for (int y = iy0; y <= iy1; ++y)
                for (int x = ix0; x <= ix1; ++x) {
                    double z = best[(y - iy0) * nx + (x - ix0)];
                    if (double.IsNaN(z)) continue;
                    if (_store.ApplyCutHeight(x, y, z, span, touchedTiles, out double drop)) removed += drop;
                }
            gridRemovedM3 = removed;
            _store.AddExcavated(removed);

            double exact = 0, tris0 = 0, tris1 = 0;
            for (int i = 0; i < work.Count; ++i) {
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                newChunks[i].Hash = HashCells(x0, x1, y0, y1);
                tris0 += chunks[i].Mesh.TriangleCount; tris1 += results[i].TriangleCount;
                exact += before[i] - after[i];
                _chunks[Key(work[i].cx, work[i].cy)] = newChunks[i];
            }
            int ov = 0; foreach (bool b in overhang) if (b) ++ov;
            rec.UsedMode = DigMode.ExactBoolean;
            rec.ChunksCut = work.Count;
            rec.TrisBefore = (long)tris0; rec.TrisAfter = (long)tris1;
            rec.ExactRemovedM3 = exact;
            rec.OverhangCells = ov;
            rec.Ms = sw.Elapsed.TotalMilliseconds;
            return true;
        }

        static List<(double, double)> Plane(DMesh3 m, bool xAxis, double v)
        {
            var l = new List<(double, double)>();
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                if ((xAxis ? p.x : p.y) == v) l.Add(xAxis ? (p.y, p.z) : (p.x, p.z));
            }
            l.Sort();
            return l;
        }

        // 2D segments (in plane coordinates) of the mesh edges that lie in the plane
        static List<((double, double) a, (double, double) b)> PlaneEdges(DMesh3 m, bool xAxis, double v)
        {
            var l = new List<((double, double), (double, double))>();
            foreach (int eid in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(eid);
                Vector3d p = m.GetVertex(ev.a), q = m.GetVertex(ev.b);
                if ((xAxis ? p.x : p.y) == v && (xAxis ? q.x : q.y) == v)
                    l.Add((xAxis ? (p.y, p.z) : (p.x, p.z), xAxis ? (q.y, q.z) : (q.x, q.z)));
            }
            return l;
        }

        static bool OnSegments(List<((double, double) a, (double, double) b)> segs, (double, double) q)
        {
            foreach (var (a, b) in segs) {
                double dx = b.Item1 - a.Item1, dy = b.Item2 - a.Item2, len2 = dx * dx + dy * dy;
                if (len2 == 0) continue;
                double t = ((q.Item1 - a.Item1) * dx + (q.Item2 - a.Item2) * dy) / len2;
                if (t < -1e-12 || t > 1 + 1e-12) continue;
                double ex = a.Item1 + t * dx - q.Item1, ey = a.Item2 + t * dy - q.Item2;
                if (ex * ex + ey * ey < 1e-18) return true;
            }
            return false;
        }

        /// <summary>
        /// Check of the shared seam planes of the cut chunks: both sides must have the same vertices bit for bit, except vertices of one side that lie on a seam edge of the
        /// other (a cutter vertex exactly on the seam plane is imprinted by one chunk and only touched by the other; the surface is the same, no crack).
        /// Counts the planes where a vertex of one side is neither a vertex of the other side nor on one of its seam edges.
        /// </summary>
        int CountSeamMismatches(List<(int cx, int cy)> work, DMesh3[] results)
        {
            var idx = new Dictionary<long, int>();
            for (int i = 0; i < work.Count; ++i) idx[Key(work[i].cx, work[i].cy)] = i;
            int bad = 0;
            bool Compare(DMesh3 ma, DMesh3 mb, bool xAxis, double v)
            {
                var pa = Plane(ma, xAxis, v); var pb = Plane(mb, xAxis, v);
                if (pa.SequenceEqualTo(pb)) return true;
                var sa = new HashSet<(double, double)>(pa); var sb = new HashSet<(double, double)>(pb);
                List<((double, double) a, (double, double) b)> ea = null, eb = null;
                bool dbg = Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null;
                foreach (var q in pa) if (!sb.Contains(q)) { eb ??= PlaneEdges(mb, xAxis, v); if (!OnSegments(eb, q)) { if (dbg) Console.WriteLine($"plane {(xAxis?'x':'y')}={v} only A {q} ({pa.Count} vs {pb.Count})"); return false; } }
                foreach (var q in pb) if (!sa.Contains(q)) { ea ??= PlaneEdges(ma, xAxis, v); if (!OnSegments(ea, q)) { if (dbg) Console.WriteLine($"plane {(xAxis?'x':'y')}={v} only B {q} ({pa.Count} vs {pb.Count})"); return false; } }
                return true;
            }
            for (int i = 0; i < work.Count; ++i) {
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                if (idx.TryGetValue(Key(work[i].cx + 1, work[i].cy), out int j) && x1 < MaxSampleX && !Compare(results[i], results[j], true, x1 + 0.5)) ++bad;
                if (idx.TryGetValue(Key(work[i].cx, work[i].cy + 1), out int k) && y1 < MaxSampleY && !Compare(results[i], results[k], false, y1 + 0.5)) ++bad;
            }
            return bad;
        }

        /// <summary>
        /// Volume the cut envelope takes out of the bilinear terrain: polar midpoint quadrature of max(0, min(top, H) - allowed(r)) over the sector.
        /// </summary>
        public static double AnalyticSweep(DgmTileStore store, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
        {
            double floor = Math.Max(floorZ, store.ZMin + 1.0), top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5);
            if (!(rOut - r0 > 0.01) || lo + hi <= 1e-9) return 0;
            double rB = tanBatter > 0.05 ? rOut + Math.Min((top - floor) / tanBatter, 80.0) : rOut;
            double total = Math.Min(lo + hi, 2 * Math.PI), a0 = axis - lo;
            int nr = Math.Max(24, (int)Math.Ceiling((rB - r0) / 1.0)), na = Math.Max(8, (int)Math.Ceiling(total * rB / 1.0));
            na = Math.Min(na, 720); nr = Math.Min(nr, 400);
            double dr = (rB - r0) / nr, da = total / na, sum = 0;
            for (int i = 0; i < nr; ++i) {
                double r = r0 + (i + 0.5) * dr;
                double allowed = r <= rOut ? floor : floor + (r - rOut) * tanBatter;
                for (int k = 0; k < na; ++k) {
                    double th = a0 + (k + 0.5) * da;
                    double h = store.SampleHeight(px + r * Math.Cos(th), py + r * Math.Sin(th));
                    double d = Math.Min(top, h) - allowed;
                    if (d > 0) sum += d * r * dr * da;
                }
            }
            return sum;
        }
    }
}

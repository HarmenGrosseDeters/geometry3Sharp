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
        /// <summary> phase times (ms): until all chunk Booleans and checks are done; the slowest single chunk Boolean; the slowest check </summary>
        public double BooleanMs, BooleanMsMax, CheckMsMax;
        /// <summary> chunks whose result has triangles below 1e-12 of the squared chunk diagonal (exact slivers; not a defect, counted) </summary>
        public int ChunksWithTinyTriangles;
        /// <summary> edits of the rounding repair over all cut chunks, and the crossing pairs the rounding made before it </summary>
        public long RepairEdits, RoundingCrossings;
        /// <summary> chunks rebuilt from the height grid before this cut because something else (a grid cut, a dump) changed the grid under them, cascades included </summary>
        public int ChunksResynced;
        public bool Clean => !FellBack && Reason.Length == 0;
        public override string ToString() =>
            $"cut #{Seq} {UsedMode}{(FellBack ? " (fell back: " + Reason + ")" : "")} chunks={ChunksCut} {Ms:F0} ms tris {TrisBefore}->{TrisAfter} exact={ExactRemovedM3:F1} analytic={AnalyticSweepM3:F1} grid={GridRemovedM3:F1} m3 overhang={OverhangCells}";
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
        /// <summary> exact self-intersection check of every cut chunk (the rounding of the exact points to doubles could in principle make one) </summary>
        public static bool CheckSelfIntersections = true;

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

        /// <summary> the current solid of chunk (cx, cy), built from the grid if needed (tests and diagnostics) </summary>
        internal DMesh3 ChunkMesh(int cx, int cy) => Get(cx, cy).Mesh;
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

        /// <summary> chunks rebuilt from the grid because the grid changed under them or under a neighbour (see <see cref="Get"/>), since the world was made </summary>
        public long ResyncedChunks { get; private set; }

        /// <summary>
        /// The chunk for (cx, cy). If the grid changed under a chunk that exists (a grid cut, a fall-back, a dump), the chunk is rebuilt from the grid, which
        /// drops its 3D detail. Its seams then follow the grid, while a neighbour that was cut keeps its exact seam: every existing neighbour whose shared seam
        /// no longer agrees (<see cref="SeamsAgree"/>) is rebuilt from the grid as well, and so on, so the chunks never disagree on a seam. Counted in
        /// <see cref="ResyncedChunks"/>.
        /// </summary>
        Chunk Get(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            long k = Key(cx, cy);
            if (_chunks.TryGetValue(k, out var c) && c.Hash == HashCells(x0, x1, y0, y1)) return c;
            if (c == null) { c = Build(cx, cy); _chunks[k] = c; return c; }
            var queue = new Queue<(int, int)>();
            queue.Enqueue((cx, cy));
            var done = new HashSet<long>();
            while (queue.Count > 0) {
                var (ax, ay) = queue.Dequeue();
                if (!done.Add(Key(ax, ay))) continue;
                Chunk nc = Build(ax, ay);
                _chunks[Key(ax, ay)] = nc;
                ++ResyncedChunks;
                if (Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null) Console.WriteLine($"resync chunk ({ax},{ay}) from the grid");
                Range(ax, ay, out _, out int ax1, out _, out int ay1);
                Range(ax, ay, out int ax0, out _, out int ay0, out _);
                foreach (var (bx, by, xAxis, v, mineFirst) in new[] {
                    (ax + 1, ay, true, ax1 + 0.5, true), (ax - 1, ay, true, ax0 + 0.5, false),
                    (ax, ay + 1, false, ay1 + 0.5, true), (ax, ay - 1, false, ay0 + 0.5, false) }) {
                    if (done.Contains(Key(bx, by)) || !_chunks.TryGetValue(Key(bx, by), out var nb)) continue;
                    bool agree = mineFirst ? SeamsAgree(nc.Mesh, nb.Mesh, xAxis, v, out _) : SeamsAgree(nb.Mesh, nc.Mesh, xAxis, v, out _);
                    if (!agree) queue.Enqueue((bx, by));
                }
            }
            return _chunks[k];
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
            DigCutRecord rec, HashSet<int> touchedTiles, out double gridRemovedM3)
        {
            gridRemovedM3 = 0;
            var sw = Stopwatch.StartNew();
            DMesh3 cutter = BuildCutter(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter, _store.ZMin);
            if (cutter == null) { rec.Reason = "empty cutter"; return false; }
            double sv = SignedVolume(cutter);
            if (sv < 0) { cutter.ReverseOrientation(); }
            AxisAlignedBox3d cb = cutter.GetBounds();
            double floor = Math.Max(floorZ, _store.ZMin + 1.0);

            int ix0 = Math.Max(0, (int)Math.Floor(cb.Min.x - 1)), ix1 = Math.Min(MaxSampleX, (int)Math.Ceiling(cb.Max.x));
            int iy0 = Math.Max(0, (int)Math.Floor(cb.Min.y - 1)), iy1 = Math.Min(MaxSampleY, (int)Math.Ceiling(cb.Max.y));
            if (ix1 < ix0 || iy1 < iy0) { rec.Reason = "outside terrain"; return false; }

            // chunks the cutter meets whose ground reaches above the cutter floor
            double quantum = Math.Max(1.0, _store.ZMax - _store.ZMin) / 32767.0;
            var work = new List<(int cx, int cy)>();
            for (int cy = iy0 / ChunkCells; cy <= iy1 / ChunkCells; ++cy)
                for (int cx = ix0 / ChunkCells; cx <= ix1 / ChunkCells; ++cx) {
                    Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                    double maxH = double.MinValue;
                    for (int y = Math.Max(y0, iy0); y <= Math.Min(y1, iy1); ++y)
                        for (int x = Math.Max(x0, ix0); x <= Math.Min(x1, ix1); ++x)
                            maxH = Math.Max(maxH, _store.CellHeight(x, y));
                    // the grid is the rounded view of the chunk top (half a quantum below at most): a chunk is skipped only if no material can reach above the floor,
                    // else a cutter crossing a seam would cut one side and not the other
                    if (maxH + quantum > floor) work.Add((cx, cy));
                }
            if (work.Count == 0) { rec.UsedMode = DigMode.ExactBoolean; rec.Ms = sw.Elapsed.TotalMilliseconds; return true; }

            long resyncBefore = ResyncedChunks;
            var chunks = new Chunk[work.Count];
            for (int i = 0; i < work.Count; ++i) Get(work[i].cx, work[i].cy);
            for (int i = 0; i < work.Count; ++i) chunks[i] = _chunks[Key(work[i].cx, work[i].cy)];   // (a later Get can have resynced an earlier one)
            rec.ChunksResynced = (int)(ResyncedChunks - resyncBefore);

            if (Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null) {
                Console.WriteLine($"cut #{rec.Seq}: chunks " + string.Join(" ", work));
                int pre = CountSeamMismatches(work, Array.ConvertAll(chunks, c => c.Mesh));
                if (pre > 0) Console.WriteLine($"  input already has {pre} seam mismatches");
            }
            var results = new DMesh3[work.Count];
            var errors = new string[work.Count];
            var before = new double[work.Count];
            var after = new double[work.Count];
            var msBool = new double[work.Count];
            var msCheck = new double[work.Count];
            var tiny = new bool[work.Count];
            var repairCounts = new long[2];
            Parallel.For(0, work.Count, i => {
                try {
                    var t0 = Stopwatch.StartNew();
                    before[i] = SignedVolume(chunks[i].Mesh);
                    // Rounding: ExactMeshBoolean's SafeRounding repairs each chunk on its own (it contracts edges of up to 1e-5 of the diagonal), so two
                    // chunks could keep different vertices on their shared seam plane (seen on real terrain: one seam vertex moved 0.5 mm in one chunk).
                    // Instead the result is the nearest double of every exact point, and the same repair runs with the chunk's seam-plane vertices
                    // fixed hard: a seam vertex is an exact point of features both chunks share (their seam faces, their top edge on the seam, the
                    // cutter), so both round it to the same double, and no edit moves or removes it.
                    var op = new ExactMeshBoolean(chunks[i].Mesh, cutter, ExactMeshBoolean.Operations.Difference) { SafeRounding = false };
                    bool ok = op.Compute();
                    msBool[i] = t0.Elapsed.TotalMilliseconds;
                    if (!ok || op.Result == null) { errors[i] = $"boolean {op.Status}: {op.Error}"; return; }
                    Range(work[i].cx, work[i].cy, out int sx0, out int sx1, out int sy0, out int sy1);
                    DMesh3 res = op.Result;
                    double px0 = sx0 + 0.5, px1 = sx1 + 0.5, py0 = sy0 + 0.5, py1 = sy1 + 0.5;
                    var repair = new MeshRoundingRepair(res) {
                        SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                        FixedVertexF = v => { Vector3d q = res.GetVertex(v); return q.x == px0 || q.x == px1 || q.y == py0 || q.y == py1; }
                    };
                    repair.Apply();
                    // clean = closed, no bowties, consistently oriented, no inside-out shells, and no crossing left by the rounding (exact; touching at shared
                    // positions, which the exact result has where the cutter grazes the ground, is no crossing). Degenerate slivers the fixed seam vertices keep
                    // (area below 1e-12 of the squared diagonal) are exact pieces of the solid, not defects: counted only.
                    var defects = MeshRobustRepair.FindDefects(res, false);
                    tiny[i] = repair.RemainingDegenerate > 0;
                    defects &= ~MeshRobustRepair.Defects.DegenerateTriangles;
                    msCheck[i] = t0.Elapsed.TotalMilliseconds - msBool[i];
                    string why = defects != MeshRobustRepair.Defects.None ? MeshRobustRepair.DescribeDefects(defects)
                        : repair.RemainingIntersections > 0 ? $"{repair.RemainingIntersections} crossing pairs after the rounding"
                        : repair.ScaleNotFinite || repair.OutsideRange ? "coordinates out of range" : "";
                    if (why.Length > 0) {
                        errors[i] = why;
                        if (Environment.GetEnvironmentVariable("G3_DIG_DUMP_SI") is string dd && !System.IO.Directory.Exists(dd)) {
                            System.IO.Directory.CreateDirectory(dd);
                            StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dd, "cutter.obj"), cutter, WriteOptions.Defaults);
                            StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dd, "chunk.obj"), chunks[i].Mesh, WriteOptions.Defaults);
                        }
                        return;
                    }
                    lock (repairCounts) { repairCounts[0] += repair.Collapses + repair.Flips + repair.Moves + repair.Zips; repairCounts[1] += repair.InitialIntersections; }
                    results[i] = res;
                    after[i] = SignedVolume(res);
                } catch (Exception e) { errors[i] = "exception " + e.GetType().Name + ": " + e.Message; }
            });
            for (int i = 0; i < work.Count; ++i) {
                rec.BooleanMsMax = Math.Max(rec.BooleanMsMax, msBool[i]);
                rec.CheckMsMax = Math.Max(rec.CheckMsMax, msCheck[i]);
                if (tiny[i]) ++rec.ChunksWithTinyTriangles;
            }
            rec.BooleanMs = sw.Elapsed.TotalMilliseconds;
            rec.RepairEdits = repairCounts[0]; rec.RoundingCrossings = repairCounts[1];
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
            if (rec.SeamMismatches > 0 && Environment.GetEnvironmentVariable("G3_DIG_DUMP") is string dumpDir && !System.IO.File.Exists(System.IO.Path.Combine(dumpDir, "cutter.obj"))) {
                System.IO.Directory.CreateDirectory(dumpDir);
                StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dumpDir, "cutter.obj"), cutter, WriteOptions.Defaults);
                for (int i = 0; i < work.Count; ++i)
                    StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dumpDir, $"chunk_{work[i].cx}_{work[i].cy}.obj"), chunks[i].Mesh, WriteOptions.Defaults);
            }
            if (rec.SeamMismatches > 0) {
                // never commit a crack: the cut is rejected (and logged) like a refused Boolean
                rec.Reason = $"seam mismatch on {rec.SeamMismatches} shared plane(s)";
                rec.Ms = sw.Elapsed.TotalMilliseconds;
                return false;
            }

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

        /// <summary>
        /// The seam faces of a chunk solid on the plane x = <paramref name="v"/> (<paramref name="xAxis"/>) or y = v: the triangles whose three vertices lie exactly on the plane.
        /// Returns the sorted in-plane coordinates of their vertices and their total area (twice the area, summed exactly per triangle in double).
        /// </summary>
        public static (List<(double, double)> verts, double area2) SeamFace(DMesh3 m, bool xAxis, double v)
        {
            var set = new HashSet<(double, double)>();
            double area2 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                double ca = xAxis ? a.x : a.y, cb = xAxis ? b.x : b.y, cc = xAxis ? c.x : c.y;
                if (ca != v || cb != v || cc != v) continue;
                (double, double) P(Vector3d p) => xAxis ? (p.y, p.z) : (p.x, p.z);
                var pa = P(a); var pb = P(b); var pc = P(c);
                set.Add(pa); set.Add(pb); set.Add(pc);
                area2 += Math.Abs((pb.Item1 - pa.Item1) * (pc.Item2 - pa.Item2) - (pb.Item2 - pa.Item2) * (pc.Item1 - pa.Item1));
            }
            var l = new List<(double, double)>(set);
            l.Sort();
            return (l, area2);
        }

        /// <summary>
        /// True if two chunk solids agree on their shared seam plane: their seam faces (<see cref="SeamFace"/>) have the same vertices bit for bit and the same area.
        /// Both chunks are cut by the same cutter and their seam faces were the same polygon before, so the exact results must give the same polygon again; a
        /// difference is a crack or an overlap in the ground. A vertex of a non-seam face that only touches the plane (a cutter edge lying on it whose solid side is
        /// in one chunk only) is no seam vertex: the other chunk has no material there.
        /// </summary>
        public static bool SeamsAgree(DMesh3 a, DMesh3 b, bool xAxis, double v, out string detail)
        {
            var (va, aa) = SeamFace(a, xAxis, v);
            var (vb, ab) = SeamFace(b, xAxis, v);
            detail = "";
            if (Math.Abs(aa - ab) > 1e-9 * Math.Max(1.0, Math.Max(aa, ab))) detail = $"seam area {0.5 * aa} vs {0.5 * ab} m2";
            var sb = new HashSet<(double, double)>(vb);
            foreach (var q in va) if (!sb.Contains(q)) { detail += $" vertex {q} only on the first side"; break; }
            var sa = new HashSet<(double, double)>(va);
            foreach (var q in vb) if (!sa.Contains(q)) { detail += $" vertex {q} only on the second side"; break; }
            detail = detail.Trim();
            return detail.Length == 0;
        }

        /// <summary> counts the shared seam planes between two cut chunks where <see cref="SeamsAgree"/> fails </summary>
        int CountSeamMismatches(List<(int cx, int cy)> work, DMesh3[] results)
        {
            var idx = new Dictionary<long, int>();
            for (int i = 0; i < work.Count; ++i) idx[Key(work[i].cx, work[i].cy)] = i;
            bool dbg = Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null;
            int bad = 0;
            for (int i = 0; i < work.Count; ++i) {
                Range(work[i].cx, work[i].cy, out _, out int x1, out _, out int y1);
                if (x1 < MaxSampleX && idx.TryGetValue(Key(work[i].cx + 1, work[i].cy), out int j) && !SeamsAgree(results[i], results[j], true, x1 + 0.5, out string d1)) {
                    ++bad; if (dbg) Console.WriteLine($"seam x={x1 + 0.5}: {d1}");
                }
                if (y1 < MaxSampleY && idx.TryGetValue(Key(work[i].cx, work[i].cy + 1), out int k) && !SeamsAgree(results[i], results[k], false, y1 + 0.5, out string d2)) {
                    ++bad; if (dbg) Console.WriteLine($"seam y={y1 + 0.5}: {d2}");
                }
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

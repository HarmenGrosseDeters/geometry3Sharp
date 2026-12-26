using System.Linq;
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
        /// <summary> footprint columns that have a cavity below their top after this cut (must be 0: a cut that would leave one is refused, see <see cref="Refused"/>) </summary>
        public int OverhangCells;
        /// <summary>
        /// true if the cut was refused because its result would be physically impossible (ground left overhanging the cut: the cutter's top runs below the
        /// ground, so a roof of material would float over the cut). Nothing was applied, and there is no grid fall-back for a refused cut.
        /// </summary>
        public bool Refused;
        /// <summary> downward-facing area (m2, plan projection) the result would have had, without the flat bottom: the size of the roof a refused cut would leave </summary>
        public double OverhangAreaM2;
        /// <summary> downward-facing area the rounding repair folded into the committed result (slivers within the repair's drift, millimetres wide; not a roof) </summary>
        public double RepairFoldAreaM2;
        /// <summary>
        /// downward-facing area that the cut's chunks already held and the Boolean copied unchanged (folds earlier repairs committed): not counted in
        /// <see cref="OverhangAreaM2"/>, logged so the defects stay visible (<see cref="ExactDigWorld.WorldFolds"/> gives the world total)
        /// </summary>
        public double OldFoldAreaM2;
        /// <summary> shared seam planes between two cut chunks whose vertex sets differ after the cut (must be 0: a mismatch is a crack) </summary>
        public int SeamMismatches;
        /// <summary> seam pairs this cut accepted as a one-sided wall (cutter face in the seam plane); a statistic, no decision reads it </summary>
        public int OneSidedWalls;
        /// <summary> chunks whose result has triangles below 1e-12 of the squared chunk diagonal (exact slivers; not a defect, counted) </summary>
        public int ChunksWithTinyTriangles;
        /// <summary> volume booked to the material classes (and so to the belts): the exact volume of every changed chunk, split over the classes along sample columns (#3415); includes undercuts below the top </summary>
        public double BookedM3;
        /// <summary> cut parameters (as passed to <see cref="DgmTileStore.Carve"/>), so a log can be replayed </summary>
        public double Px, Py, Axis, Lo, Hi, RIn, ROut, FloorZ, Window, TanBatter;
        /// <summary> triangles of the cutter; sample columns in its footprint; chunks whose solid the cut changed; candidate and intersecting triangle pairs (all chunks) </summary>
        public int CutterTriangles, FootprintColumns, ChunksChanged;
        public long CandidatePairs, IntersectingPairs;
        /// <summary>
        /// time per phase (ms): "dig.*" are wall times of this cut's stages (cutter, footprint, chunks = build or resync, boolean = all chunk Booleans with repair and
        /// check in parallel, seams, view = grid view and booking rays, commit), "dig.*_cpu" and "lib.*" are summed over the chunks (CPU time; lib.* are
        /// ExactMeshBoolean.PhaseMilliseconds)
        /// </summary>
        public Dictionary<string, double> Phases = new Dictionary<string, double>();
        /// <summary> edits of the rounding repair over all cut chunks, and the crossing pairs the rounding made before it </summary>
        public long RepairEdits, RoundingCrossings;
        /// <summary> seam edges split so that both sides of a seam have the same vertices (a vertex one side imprinted where the cutter only touched the other) </summary>
        public int SeamSplits;
        /// <summary> seam vertices snapped onto a twin a few ulps away (<see cref="ExactDigWorld.SeamTwinDistance"/>), the same on both sides of the seam </summary>
        public int SeamSnaps;
        /// <summary> closed shells without material (flat slivers the Boolean left touching the solid) removed from the chunk results (<see cref="ExactDigWorld.DropEmptyShells"/>) </summary>
        public int EmptyShells;
        /// <summary> chunks rebuilt from the height grid before this cut because something else (a grid cut, a dump) changed the grid under them, cascades included </summary>
        public int ChunksResynced;
        public bool Clean => !FellBack && !Refused && Reason.Length == 0;
        public override string ToString() =>
            $"cut #{Seq} {UsedMode}{(Refused ? " REFUSED: " + Reason : "")}{(FellBack ? " (fell back: " + Reason + ")" : "")} chunks={ChunksCut} {Ms:F0} ms tris {TrisBefore}->{TrisAfter} exact={ExactRemovedM3:F1} booked={BookedM3:F1} analytic={AnalyticSweepM3:F1} grid={GridRemovedM3:F1} m3 overhang={OverhangCells}";
    }

    /// <summary>
    /// Exact Boolean digging on the 1 m height grid of a <see cref="DgmTileStore"/>. The ground is a uniform 2D grid of chunk columns of
    /// <see cref="ChunkCells"/> x <see cref="ChunkCells"/> cells; each chunk is a closed solid (the terrain top surface, side walls, flat bottom at ZMin) built lazily from the grid.
    /// Adjacent chunks share their border sample column, and their seam faces stay identical vertex for vertex. A cut is the exact difference chunk solid
    /// minus the cutter solid (<see cref="ExactMeshBoolean"/> with SafeRounding off: the nearest double of every exact point, then the seams made identical
    /// and the rounding repaired with the seam vertices fixed; docs/internal/design/LIGNITE_EXACT_DIG.md) for every chunk that can hold ground above the cut floor, in
    /// parallel. The cut is atomic: a cut that would leave ground overhanging it is refused (nothing changes, no grid fall-back); a cut whose result is not
    /// clean or whose seams disagree commits nothing here and the caller falls back to the height grid (counted). The grid is updated from the result
    /// (highest surface at every sample), so renderer, planner, flow and volumes keep consuming it. A chunk whose cells were changed by something else
    /// (dumps, grid cuts) is rebuilt from the grid (hash check), which drops its 3D detail.
    /// </summary>
    public sealed class ExactDigWorld
    {
        public static int ChunkCells = 16;

        /// <summary>
        /// MEASUREMENT ONLY (benchmarks/TerrainDigBenchmark `--certify-chunks`, issue 2751, step 1a): hand the chunk operand of every cut to the Boolean as certified free of self-intersections,
        /// so that the arrangement skips the self-pair search of that operand (`ExactMeshBoolean.CertifiedInputs`, internal, set by reflection). A chunk is the result of the earlier cuts
        /// and is not certified by the library; the run compares the cut log with the default arm bit for bit, and counts the skipped self-joins. Off by default; never set by the demo
        /// </summary>
        public static bool MeasureCertifiedChunks;
        static long selfJoinsSkipped;
        /// <summary> the self-joins the arrangements skipped since the start (`Counts[self_join_skipped]`), for the benchmark's report </summary>
        public static long SelfJoinsSkipped { get { return System.Threading.Interlocked.Read(ref selfJoinsSkipped); } }

        static void CertifyFirstInput(ExactMeshBoolean op)
        {
            var field = typeof(ExactMeshBoolean).GetField("CertifiedInputs", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
            if (field == null) throw new InvalidOperationException("ExactMeshBoolean.CertifiedInputs not found");
            field.SetValue(op, new[] { true, false });
        }
        /// <summary> tests only: called with ("result", cx, cy, mesh) for every changed chunk right after the Booleans, and ("extra", cx, cy, mesh) for a
        /// neighbour outside the cut before its repair, so a test can break one and see the cut fall back </summary>
        internal Action<string, int, int, DMesh3> TestHook;   // measured on the Hambach replay (benchmarks/TerrainDigBenchmark): 64 m 125 ms, 32 m 65 ms, 16 m 42 ms, 8 m 38 ms mean per cut

        internal sealed class Chunk
        {
            public DMesh3 Mesh;
            public DMeshAABBTree3 Tree;
            public ulong Hash;
            public int OverhangCells;
            /// <summary> highest vertex z of <see cref="Mesh"/>, set when the chunk is made (a chunk is never changed afterwards: what-if clones share it) </summary>
            public double MaxZ;
            /// <summary> snapshot of <see cref="DgmTileStore.TileExternalWriteGen"/> across the tiles overlapped by this chunk when built/committed </summary>
            public long TileGen;
        }

        long ChunkTileGen(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            int tx0 = x0 / DgmTileStore.TileSize, tx1 = x1 / DgmTileStore.TileSize;
            int ty0 = y0 / DgmTileStore.TileSize, ty1 = y1 / DgmTileStore.TileSize;
            long sum = 0;
            for (int ty = ty0; ty <= ty1; ++ty)
                for (int tx = tx0; tx <= tx1; ++tx)
                    sum += _store.TileExternalWriteGen(ty * _store.TilesX + tx);
            return sum;
        }

        static double MaxZOf(DMesh3 m)
        {
            double z = double.NegativeInfinity;
            foreach (int v in m.VertexIndices()) z = Math.Max(z, m.GetVertex(v).z);
            return z;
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

        /// <summary> Read-only snapshot of materialised exact-dig chunks for visual UV-atlas meshing. </summary>
        public List<(int Cx, int Cy, int X0, int X1, int Y0, int Y1, DMesh3 Mesh, ulong Hash)> SnapshotChunks()
        {
            var list = new List<(int, int, int, int, int, int, DMesh3, ulong)>(_chunks.Count);
            foreach (var kv in _chunks) {
                int cx = unchecked((int)(uint)kv.Key);
                int cy = unchecked((int)(kv.Key >> 32));
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                list.Add((cx, cy, x0, x1, y0, y1, kv.Value.Mesh, kv.Value.Hash));
            }
            return list;
        }

        /// <summary> Drops cached exact chunks intersecting the cell box [x0..x1, y0..y1] after a free-play grid carve. </summary>
        internal void InvalidateRegion(int x0, int x1, int y0, int y1)
        {
            if (_chunks.Count == 0) return;
            int cx0 = Math.Max(0, x0 / ChunkCells), cx1 = Math.Max(0, x1 / ChunkCells);
            int cy0 = Math.Max(0, y0 / ChunkCells), cy1 = Math.Max(0, y1 / ChunkCells);
            for (int cy = cy0; cy <= cy1; ++cy)
                for (int cx = cx0; cx <= cx1; ++cx)
                    _chunks.Remove(Key(cx, cy));
        }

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

        Chunk Build(int cx, int cy) => BuildCore(cx, cy, _store.CellHeight, HashCells);

        Chunk BuildCore(int cx, int cy, Func<int, int, double> cellHeight, Func<int, int, int, int, ulong> hashCells)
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
                    double zt = Math.Max(zb + 0.5, cellHeight(x0 + i, y0 + j));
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
            return new Chunk { Mesh = m, Hash = hashCells(x0, x1, y0, y1), MaxZ = MaxZOf(m), TileGen = ChunkTileGen(cx, cy) };
        }

        /// <summary> chunk solid of a plan surface: the column of chunk (cx, cy) built like a ground chunk from <paramref name="planCellHeight"/> (sample column to height), for the survey reconciliation (<see cref="SurveyReconciliation"/>) </summary>
        internal DMesh3 BuildPlanChunkMesh(int cx, int cy, Func<int, int, double> planCellHeight) => BuildCore(cx, cy, planCellHeight, (a, b, c, d) => 0UL).Mesh;

        /// <summary> sample column range of chunk (cx, cy), inclusive, and the number of chunks along both axes </summary>
        internal void ChunkRange(int cx, int cy, out int x0, out int x1, out int y0, out int y1) => Range(cx, cy, out x0, out x1, out y0, out y1);
        internal int ChunksX => (MaxSampleX + ChunkCells - 1) / ChunkCells;
        internal int ChunksY => (MaxSampleY + ChunkCells - 1) / ChunkCells;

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

        /// <summary> downward-facing area (m2) above which a result counts as overhanging: far above the rounding of vertical faces (~1e-11 m2), far below any real roof </summary>
        public const double OverhangToleranceM2 = 1e-4;

        /// <summary>
        /// Plan-projected area (m2) of the downward-facing triangles of an outward-oriented closed solid, without its flat bottom at <paramref name="zBottom"/>.
        /// A terrain solid without overhangs has none (its top faces up, its walls are vertical); any downward face is a roof of ground over empty space.
        /// Used as the no-overhang invariant of the dig (a cut whose result has more than <see cref="OverhangToleranceM2"/> is refused).
        /// </summary>
        public static double OverhangArea(DMesh3 m, double zBottom)
        {
            double down = 0;
            List<int> downTris = null;
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
                if (a.z == zBottom && b.z == zBottom && c.z == zBottom) continue;
                double cr = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                if (cr < 0) {
                    down -= 0.5 * cr;
                    (downTris ??= new List<int>()).Add(t);
                }
            }
            return WithoutCracks(m, zBottom, downTris, down);
        }

        // (a cut floor that lies on ground cut at the same height before leaves coplanar cracks: down-facing sheets, a micro-metre above or below an up-facing face
        // of the same result, 3.7e-4 m2 in 13 triangles on the Hambach block, none of them a roof; #2904. Only a total above the tolerance is looked at again;
        // downTris are the triangles of m that make up the total)
        static double WithoutCracks(DMesh3 m, double zBottom, List<int> downTris, double total)
        {
            if (total <= OverhangToleranceM2)
                return total;
            double net = 0;
            foreach (int t in downTris) {
                Index3i tri = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
                double area = -0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                if (HasUpFaceWithin(m, zBottom, (a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3, CoplanarGapM) == false)
                    net += area;
            }
            return net;
        }

        /// <summary> a down-facing face this close (m, vertical) above or below an up-facing one counts as a crack of the surface, not a roof (far above the rounding of exact points, far below any real gap) </summary>
        public const double CoplanarGapM = 1e-4;

        // (an up-facing triangle (not the flat bottom) whose plane lies within gap of z at (x, y) and whose plan view contains (x, y))
        static bool HasUpFaceWithin(DMesh3 m, double zBottom, double x, double y, double z, double gap)
        {
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
                if (a.z == zBottom && b.z == zBottom && c.z == zBottom) continue;
                if (Math.Min(a.z, Math.Min(b.z, c.z)) - gap > z || Math.Max(a.z, Math.Max(b.z, c.z)) + gap < z) continue;
                double cr = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                if (cr <= 0) continue;
                double w0 = ((b.x - x) * (c.y - y) - (b.y - y) * (c.x - x)) / cr, w1 = ((c.x - x) * (a.y - y) - (c.y - y) * (a.x - x)) / cr, w2 = 1 - w0 - w1;
                if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                if (Math.Abs(w0 * a.z + w1 * b.z + w2 * c.z - z) <= gap)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// Downward-facing area (m2) of the triangles of <paramref name="result"/> that are not in <paramref name="input"/> (same three vertex positions, same
        /// orientation): the roof a cut adds. Triangles the Boolean copied unchanged keep their vertices bit for bit (the result's points are the nearest doubles
        /// of exact points, and an untouched input vertex is its own exact point), so downward slivers that earlier repairs left in the chunk (logged as
        /// RepairFoldAreaM2, millimetres) are not taken for a roof of this cut. A piece of such a sliver that the cutter splits counts as new.
        /// </summary>
        public static double NewOverhangArea(DMesh3 result, DMesh3 input, double zBottom)
        {
            var old = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            foreach (int t in input.TriangleIndices()) {
                Index3i tri = input.GetTriangle(t);
                Vector3d a = input.GetVertex(tri.a), b = input.GetVertex(tri.b), c = input.GetVertex(tri.c);
                if ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) < 0) old.Add(Canonical(a, b, c));
            }
            double down = 0;
            List<int> downTris = null;
            foreach (int t in result.TriangleIndices()) {
                Index3i tri = result.GetTriangle(t);
                Vector3d a = result.GetVertex(tri.a), b = result.GetVertex(tri.b), c = result.GetVertex(tri.c);
                if (a.z == zBottom && b.z == zBottom && c.z == zBottom) continue;
                double cr = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                if (cr < 0 && !old.Contains(Canonical(a, b, c))) {
                    down -= 0.5 * cr;
                    (downTris ??= new List<int>()).Add(t);
                }
            }
            return WithoutCracks(result, zBottom, downTris, down);
        }

        // the rotation of (a, b, c) that starts at the lexicographically smallest vertex (keeps the orientation)
        static (Vector3d, Vector3d, Vector3d) Canonical(Vector3d a, Vector3d b, Vector3d c)
        {
            static bool Less(Vector3d p, Vector3d q) => p.x < q.x || (p.x == q.x && (p.y < q.y || (p.y == q.y && p.z < q.z)));
            if (Less(b, a) && !Less(c, b)) return (b, c, a);
            if (Less(c, a) && Less(c, b)) return (c, a, b);
            return (a, b, c);
        }

        /// <summary>
        /// The downward-facing triangles of every chunk built so far (flat bottoms excluded): the folds rounding repairs committed, which
        /// <see cref="NewOverhangArea"/> leaves out of the cut-time check. Counted per run so the defects stay visible; the no-overhang state check
        /// (<see cref="WorldOverhangColumns"/>) is independent of both. Returns the triangle count, the chunks holding any, their plan area and the largest
        /// single triangle's plan area (m2).
        /// </summary>
        public (int triangles, int chunks, double totalM2, double maxTriangleM2) WorldFolds()
        {
            int n = 0, nc = 0; double total = 0, max = 0;
            foreach (var c in _chunks.Values) {
                if (c.Mesh == null) continue;
                var m = c.Mesh; bool any = false;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tri = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), d = m.GetVertex(tri.c);
                    if (a.z == _store.ZMin && b.z == _store.ZMin && d.z == _store.ZMin) continue;
                    double cr = (b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x);
                    if (cr >= 0) continue;
                    ++n; any = true; total -= 0.5 * cr; max = Math.Max(max, -0.5 * cr);
                }
                if (any) ++nc;
            }
            return (n, nc, total, max);
        }

        /// <summary>
        /// The world-wide no-overhang invariant as a state check, independent of the cut-time check: the 1 m2 columns of every chunk built so far whose
        /// vertical line (at a generic point of the cell, like the booking) crosses the solid more than once, i.e. has empty space under ground. Must be 0.
        /// </summary>
        public int WorldOverhangColumns()
        {
            int n = 0;
            double zRay = _store.ZMax + 10.0;
            var scratch = new List<int>();
            foreach (var kv in _chunks) {
                var c = kv.Value;
                if (c.Mesh == null) continue;
                int cy = (int)(kv.Key >> 32), cx = (int)(uint)(kv.Key & 0xffffffff);
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                var tree = c.Tree ?? new DMeshAABBTree3(c.Mesh, true);
                for (int y = y0; y < y1; ++y)
                    for (int x = x0; x < x1; ++x) {
                        var h = ColumnHits(c.Mesh, tree, x + 0.5 + 0.4137, y + 0.5 + 0.3071, zRay, scratch);
                        if (h.Count > 2 && h.Count % 2 == 0) ++n;   // (an odd count: the line met an edge, measure zero)
                    }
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

        /// <summary> sample columns (x, y) whose point (x + 0.5, y + 0.5) lies within 1.5 m of the cutter's plan view (a sector of the ring r0..rB); every cell the
        /// cutter can change has its corner samples in it </summary>
        static List<(int x, int y)> Footprint(double px, double py, double a0, double total, double r0, double rB, int maxX, int maxY, double m = 1.5)
        {
            var l = new List<(int, int)>();
            bool full = total >= 2 * Math.PI - 1e-9;
            // the box of the sector (its arc ends at r0 and rB and the axis directions inside the arc), grown by the margin; the whole disk if full
            double bx0 = px - rB, bx1 = px + rB, by0 = py - rB, by1 = py + rB;
            if (!full) {
                bx0 = by0 = double.MaxValue; bx1 = by1 = double.MinValue;
                void Add(double ang, double r) { double x = px + r * Math.Cos(ang), y = py + r * Math.Sin(ang); bx0 = Math.Min(bx0, x); bx1 = Math.Max(bx1, x); by0 = Math.Min(by0, y); by1 = Math.Max(by1, y); }
                double rr0 = Math.Max(0.0, r0 - Math.Abs(m));
                foreach (double r in new[] { rr0, rB }) { Add(a0, r); Add(a0 + total, r); }
                for (int k = (int)Math.Ceiling(a0 / (0.5 * Math.PI)); k * 0.5 * Math.PI <= a0 + total; ++k) Add(k * 0.5 * Math.PI, rB);
            }
            int x0 = Math.Max(0, (int)Math.Floor(bx0 - m - 1)), x1 = Math.Min(maxX, (int)Math.Ceiling(bx1 + m));
            int y0 = Math.Max(0, (int)Math.Floor(by0 - m - 1)), y1 = Math.Min(maxY, (int)Math.Ceiling(by1 + m));
            double mid = a0 + 0.5 * total;
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    double dx = x + 0.5 - px, dy = y + 0.5 - py, r = Math.Sqrt(dx * dx + dy * dy);
                    if (r < r0 - m || r > rB + m) continue;
                    if (!full && r > 1e-9) {
                        double d = Math.IEEERemainder(Math.Atan2(dy, dx) - mid, 2 * Math.PI);
                        double over = Math.Abs(d) - 0.5 * total;   // angle outside the sector
                        if (over > 0 && (over >= 0.5 * Math.PI || r * Math.Sin(over) > m)) continue;
                    }
                    l.Add((x, y));
                }
            return l;
        }

        /// <summary>
        /// A cheap test a planner can run before a cut: true if ground at a sample point strictly inside the plan view of the cutter's top stands above the
        /// top by more than the grid's quantum. Such a cut must leave a roof over the cut and would be refused (the grid view is the column top, a sample
        /// is a vertex of the chunk top, and without overhangs nothing lies above it). False does not promise the cut is accepted: ground between the
        /// samples can still rise above the top; the exact check in the cut decides.
        /// </summary>
        public static bool CertainlyOverhangs(DgmTileStore store, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
            => store?.Tiles != null && CertainlyOverhangsCore(store, store.CellHeight, px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);

        internal static bool CertainlyOverhangsCore(DgmTileStore store, Func<int, int, double> cellHeight, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
        {
            if (store?.Tiles == null) return false;
            double floor = Math.Max(floorZ, store.ZMin + 1.0), top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5), rB = tanBatter > 0.05 ? rOut + Math.Min((top - floor) / tanBatter, 80.0) : rOut;
            double quantum = Math.Max(1.0, store.ZMax - store.ZMin) / 32767.0;
            int maxX = store.TilesX * DgmTileStore.TileSize - 1, maxY = store.TilesY * DgmTileStore.TileSize - 1;
            foreach (var (x, y) in Footprint(px, py, axis - lo, Math.Min(lo + hi, 2 * Math.PI), r0, rB, maxX, maxY, -1e-6))
                if (cellHeight(x, y) > top + quantum) return true;
            return false;
        }

        /// <summary> debugging aid: with G3_DIG_DUMP set, the inputs of the first 10 rejected cuts are written there as OBJ (cut_seq/cutter.obj, chunk_cx_cy.obj) </summary>
        static void Dump(DigCutRecord rec, DMesh3 cutter, List<(int cx, int cy)> work, Chunk[] chunks)
        {
            if (!(Environment.GetEnvironmentVariable("G3_DIG_DUMP") is string root)) return;
            System.IO.Directory.CreateDirectory(root);
            if (System.IO.Directory.GetDirectories(root).Length >= 10) return;
            string dir = System.IO.Path.Combine(root, $"cut_{rec.Seq}");
            System.IO.Directory.CreateDirectory(dir);
            StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dir, "cutter.obj"), cutter, WriteOptions.Defaults);
            for (int i = 0; i < work.Count; ++i)
                StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dir, $"chunk_{work[i].cx}_{work[i].cy}.obj"), chunks[i].Mesh, WriteOptions.Defaults);
        }

        static void AddPhase(Dictionary<string, double> d, string k, double ms) { d.TryGetValue(k, out double v); d[k] = v + ms; }

        /// <summary> sorted z of all crossings of the vertical line through (x, y) with the mesh </summary>
        static List<double> ColumnHits(DMesh3 mesh, DMeshAABBTree3 tree, double x, double y, double zTop, List<int> scratch)
        {
            scratch.Clear();
            var ray = new Ray3d(new Vector3d(x, y, zTop), new Vector3d(0, 0, -1));
            tree.FindAllHitTriangles(ray, scratch);
            var zs = new List<double>(scratch.Count);
            foreach (int t in scratch) {
                IntrRay3Triangle3 q = MeshQueries.TriangleIntersection(mesh, t, ray);
                if (q.Find()) zs.Add(zTop - q.RayParameter);
            }
            zs.Sort();
            return zs;
        }

        /// <summary> the length of the column inside the solid between z = a and z = b (hits sorted; parity: below the first hit is outside... the solid is closed, so pairs) </summary>
        static double InsideLength(List<double> hits, double a, double b)
        {
            double len = 0;
            for (int k = 0; k + 1 < hits.Count; k += 2) {
                double lo = Math.Max(a, hits[k]), hi = Math.Min(b, hits[k + 1]);
                if (hi > lo) len += hi - lo;
            }
            return len;
        }

        /// <summary> adds the intervals of the column that are inside the solid before the cut and not inside it after (hits sorted, an even number) </summary>
        static void AddRemoved(List<(double x, double y, double zTop, double zBot)> rem, double x, double y, List<double> hOld, List<double> hNew)
        {
            for (int a = 0; a + 1 < hOld.Count; a += 2) {
                double hi = hOld[a + 1], cur = hOld[a];
                for (int b = 0; b + 1 < hNew.Count && cur < hi; b += 2) {
                    double nlo = hNew[b], nhi = hNew[b + 1];
                    if (nhi <= cur) continue;
                    if (Math.Min(nlo, hi) - cur >= 1e-9) rem.Add((x, y, Math.Min(nlo, hi), cur));
                    cur = Math.Max(cur, nhi);
                }
                if (hi - cur >= 1e-9) rem.Add((x, y, hi, cur));
            }
        }

        /// <summary> removed volume of a chunk (m3) that is the rounding noise of its two volume sums: nothing is booked </summary>
        const double VolumeNoiseM3 = 1e-5;

        /// <summary>
        /// The columns that book the volume <paramref name="exactM3"/> which a cut removed from one chunk, and the plan area each of them stands for: columns times area is exactly that volume.
        /// One column per 1 m cell (<paramref name="coarse"/>) shows which layers were cut, but a sheet of ground thinner than a cell can lie between all columns or fill too many of them
        /// (#3415). If the columns alone are off by more than a factor of 1.5, the volume is split by height instead: in every tile of <see cref="ProfileTileM"/> the exact volume of every step of
        /// <see cref="ProfileStepM"/> is booked in that step, at the x and y of the centroid of the tile's part. No sheet is too thin for that, at any angle; what it leaves out is the dip of the
        /// layers across a tile.
        /// </summary>
        internal static (List<(double x, double y, double zTop, double zBot)> columns, double areaM2) RemovedColumns(DMesh3 before, DMesh3 after,
            List<(double x, double y, double zTop, double zBot)> coarse, double exactM3)
        {
            if (!(exactM3 > VolumeNoiseM3)) return (new List<(double, double, double, double)>(), 0);
            static double Length(List<(double x, double y, double zTop, double zBot)> l) { double s = 0; foreach (var c in l) s += c.zTop - c.zBot; return s; }
            double sampled = Length(coarse);
            if (sampled <= 1.5 * exactM3 && exactM3 <= 1.5 * sampled) return (coarse, exactM3 / sampled);

            AxisAlignedBox3d box = before.CachedBounds;
            var o = new Vector3d(box.Min.x, box.Min.y, Math.Floor(box.Min.z / ProfileStepM) * ProfileStepM);
            int nx = Math.Max(1, (int)Math.Ceiling(box.Width / ProfileTileM)), ny = Math.Max(1, (int)Math.Ceiling(box.Height / ProfileTileM)), steps = (int)Math.Ceiling((box.Max.z - o.z) / ProfileStepM) + 1;
            var (removed, moment) = VolumeAbove(before, o, nx, ny, steps);
            var (now, momentNow) = VolumeAbove(after, o, nx, ny, steps);
            double most = 0;
            for (int tile = 0; tile < nx * ny; ++tile) {
                moment[tile] -= momentNow[tile];
                for (int k = 0, q = tile * steps; k < steps; ++k, ++q) {
                    removed[q] -= now[q];
                    if (k > 0) most = Math.Max(most, removed[q - 1] -= removed[q]);     // (removed within step k - 1; nothing is above the last height)
                }
            }
            // (all columns stand for the same area: a step with less volume gets a shorter one, in its middle)
            var profile = new List<(double, double, double, double)>();
            for (int tile = 0; tile < nx * ny; ++tile) {
                double volume = 0;
                for (int k = 0; k < steps; ++k) volume += removed[tile * steps + k];
                if (!(volume > 1e-9)) continue;     // (rounding)
                double x0 = tile % nx * ProfileTileM, y0 = tile / nx * ProfileTileM;
                double x = o.x + Math.Clamp(moment[tile].x / volume, x0, x0 + ProfileTileM), y = o.y + Math.Clamp(moment[tile].y / volume, y0, y0 + ProfileTileM);
                for (int k = 0; k < steps; ++k) {
                    double v = removed[tile * steps + k];
                    if (!(v > 1e-9)) continue;
                    double middle = o.z + (k + 0.5) * ProfileStepM, half = 0.5 * ProfileStepM * v / most;
                    profile.Add((x, y, middle + half, middle - half));
                }
            }
            return profile.Count == 0 ? (profile, 0) : (profile, exactM3 / Length(profile));
        }

        /// <summary> height (m) of the steps in which <see cref="RemovedColumns"/> splits a thin piece: a layer border inside a step is off by less than that </summary>
        internal const double ProfileStepM = 0.25;
        /// <summary> side (m) of the tiles in which <see cref="RemovedColumns"/> splits a thin piece: the layers are read once per tile, at the centroid of its part </summary>
        internal const double ProfileTileM = 4;

        /// <summary>
        /// The volume of a closed solid above each of the heights o.z + k * <see cref="ProfileStepM"/> in each of nx by ny tiles of <see cref="ProfileTileM"/> from o on (above[tile * count + k]; the
        /// border tiles reach on outwards), and per tile the integrals of x and y (from o) over its part above o.z. Sums over the triangles, cut at the tile borders, of the integral of
        /// max(z - height, 0) over their plan area (signed, up is positive): linear in the surface, so ground that a cut left alone cancels, also where its triangles changed; vertical triangles have
        /// no plan area.
        /// </summary>
        internal static (double[] above, Vector2d[] moment) VolumeAbove(DMesh3 mesh, Vector3d o, int nx, int ny, int count)
        {
            var above = new double[nx * ny * count];
            var area = new double[nx * ny * count];       // (of the triangles wholly above the height; and area times mean height)
            var lift = new double[nx * ny * count];
            var moment = new Vector2d[nx * ny];
            void Add(int tile, Vector3d p, Vector3d q, Vector3d r) {
                double s = 0.5 * ((q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x));
                if (s == 0) return;
                double a = p.z, b = q.z, c = r.z, sum = a + b + c, mean = sum / 3;
                moment[tile] += s / 12 * new Vector2d((p.x + q.x + r.x) * sum + p.x * a + q.x * b + r.x * c, (p.y + q.y + r.y) * sum + p.y * a + q.y * b + r.y * c);
                if (a > b) (a, b) = (b, a);
                if (b > c) (b, c) = (c, b);
                if (a > b) (a, b) = (b, a);
                int first = tile * count, k = Math.Min(count - 1, (int)Math.Floor(a / ProfileStepM));
                if (k >= 0) { area[first + k] += s; lift[first + k] += s * mean; }
                for (k = Math.Max(k + 1, 0); k < count && k * ProfileStepM < c; ++k) {
                    double h = k * ProfileStepM;        // (a <= h < c)
                    above[first + k] += h >= b ? s * (c - h) * (c - h) * (c - h) / (3 * (c - a) * (c - b))
                        : s * (mean - h + (h - a) * (h - a) * (h - a) / (3 * (b - a) * (c - a)));
                }
            }
            var poly = new List<Vector3d>(8); var strip = new List<Vector3d>(8); var part = new List<Vector3d>(8);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                Vector3d p = mesh.GetVertex(f.a) - o, q = mesh.GetVertex(f.b) - o, r = mesh.GetVertex(f.c) - o;
                if ((q.x - p.x) * (r.y - p.y) == (q.y - p.y) * (r.x - p.x)) continue;
                int Tile(double x, int n) => Math.Clamp((int)Math.Floor(x / ProfileTileM), 0, n - 1);
                int i0 = Tile(Math.Min(p.x, Math.Min(q.x, r.x)), nx), i1 = Tile(Math.Max(p.x, Math.Max(q.x, r.x)), nx);
                int j0 = Tile(Math.Min(p.y, Math.Min(q.y, r.y)), ny), j1 = Tile(Math.Max(p.y, Math.Max(q.y, r.y)), ny);
                if (i0 == i1 && j0 == j1) { Add(j0 * nx + i0, p, q, r); continue; }
                poly.Clear(); poly.Add(p); poly.Add(q); poly.Add(r);
                for (int i = i0; i <= i1; ++i) {
                    Clip(poly, strip, 0, i == 0 ? double.NegativeInfinity : i * ProfileTileM, i == nx - 1 ? double.PositiveInfinity : (i + 1) * ProfileTileM);
                    for (int j = j0; j <= j1; ++j) {
                        Clip(strip, part, 1, j == 0 ? double.NegativeInfinity : j * ProfileTileM, j == ny - 1 ? double.PositiveInfinity : (j + 1) * ProfileTileM);
                        for (int k = 2; k < part.Count; ++k) Add(j * nx + i, part[0], part[k - 1], part[k]);
                    }
                }
            }
            for (int tile = 0; tile < nx * ny; ++tile) {
                double areaSum = 0, liftSum = 0;
                for (int k = count - 1; k >= 0; --k) {
                    areaSum += area[tile * count + k]; liftSum += lift[tile * count + k];
                    above[tile * count + k] += liftSum - areaSum * k * ProfileStepM;
                }
            }
            return (above, moment);
        }

        /// <summary> the part of a convex polygon with lo &lt;= coordinate &lt;= hi (Sutherland and Hodgman) </summary>
        static void Clip(List<Vector3d> poly, List<Vector3d> part, int axis, double lo, double hi)
        {
            part.Clear();
            for (int k = 0; k < poly.Count; ++k) {
                Vector3d a = poly[k], b = poly[(k + 1) % poly.Count];
                double u = a[axis], w = b[axis];
                if (u >= lo && u <= hi) part.Add(a);
                for (int side = 0; side < 2; ++side) {
                    double at = side == 0 == u < w ? lo : hi;       // (the borders in the order in which the edge meets them)
                    if ((u < at && at < w) || (w < at && at < u)) {
                        Vector3d c = a + (b - a) * ((at - u) / (w - u));
                        c[axis] = at;
                        part.Add(c);
                    }
                }
            }
        }

        /// <summary>
        /// One Boolean cut. Returns false (and changes nothing) if the cutter is empty, a chunk Boolean fails, a result is not clean or two chunks disagree on a seam
        /// (<paramref name="rec"/>.Reason tells why); otherwise the chunks and the grid view are updated, the removed material is booked to the classes,
        /// <paramref name="touchedTiles"/> lists the tiles written and true is returned. <paramref name="bookedM3"/> is the volume booked: the exact volume that the
        /// changed chunks lost (<see cref="RemovedColumns"/>; an undercut below the top is booked too).
        /// </summary>
        internal bool TryCut(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter,
            ref DigCutRecord rec, HashSet<int> touchedTiles, out double bookedM3)
        {
            bookedM3 = 0;
            // one implementation for the serial and the parallel cut: PrepareCut on the live world (a cut prepared ahead in parallel is used instead only if
            // it read exactly what this cut would read now, see TakeSpeculativeCut), then the commit
            PreparedExactCut prep = TakeSpeculativeCut(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);
            if (prep != null) {
                prep.Record.Seq = rec.Seq;
                prep.Record.AnalyticSweepM3 = rec.AnalyticSweepM3;   // (computed by the caller on the live ground)
                rec = prep.Record;
            } else {
                prep = PrepareCut(new ParallelCutContext(_store, this, live: true), px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter, rec: rec);
            }
            if (prep.Succeeded) { CommitPreparedCut(prep, touchedTiles, out bookedM3); return true; }
            if (prep.Refused) CommitPreparedCut(prep, touchedTiles, out _);   // (only chunks built for the cut; nothing of it is applied)
            return false;
        }

        /// <summary>
        /// Exact Boolean cut driven by an arbitrary closed, watertight <see cref="DMesh3"/> cutter
        /// (used by Ego Mode's shared wheel-transform swept-circle cutter). Runs the exact same chunk
        /// Boolean difference, seam unification, rounding repair, I3 overhang refusal, and column height/class
        /// booking pipeline as <see cref="TryCut"/>.
        /// </summary>
        internal bool TryCutMesh(DMesh3 cutter, ref DigCutRecord rec, HashSet<int> touchedTiles, out double bookedM3, bool allowOverhang = false)
        {
            bookedM3 = 0;
            if (cutter == null || cutter.TriangleCount < 4) {
                rec.Reason = "empty cutter";
                return false;
            }
            var ctx = new ParallelCutContext(_store, this, live: true);
            var prep = PrepareCutFromCutter(ctx, cutter, allowOverhang, maxInnerParallelism: -1, rec);
            if (prep.Succeeded) { CommitPreparedCut(prep, touchedTiles, out bookedM3); return true; }
            if (prep.Refused) CommitPreparedCut(prep, touchedTiles, out _);
            return false;
        }

        internal static List<(int x, int y)> MeshFootprint(DMesh3 cutter, int maxX, int maxY)
        {
            var set = new HashSet<long>();
            const double margin = 1.5;
            foreach (int tid in cutter.TriangleIndices()) {
                Index3i t = cutter.GetTriangle(tid);
                Vector3d a = cutter.GetVertex(t.a), b = cutter.GetVertex(t.b), c = cutter.GetVertex(t.c);
                double minX = Math.Min(a.x, Math.Min(b.x, c.x));
                double maxXv = Math.Max(a.x, Math.Max(b.x, c.x));
                double minY = Math.Min(a.y, Math.Min(b.y, c.y));
                double maxYv = Math.Max(a.y, Math.Max(b.y, c.y));
                int x0 = Math.Max(0, (int)Math.Floor(minX - margin));
                int x1 = Math.Min(maxX, (int)Math.Ceiling(maxXv + margin));
                int y0 = Math.Max(0, (int)Math.Floor(minY - margin));
                int y1 = Math.Min(maxY, (int)Math.Ceiling(maxYv + margin));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x)
                        set.Add(((long)y << 32) | (uint)x);
            }
            var foot = new List<(int x, int y)>(set.Count);
            foreach (long k in set)
                foot.Add(((int)(uint)(k & 0xffffffff), (int)(k >> 32)));
            foot.Sort((p, q) => p.y != q.y ? p.y.CompareTo(q.y) : p.x.CompareTo(q.x));
            return foot;
        }

        // ------------------------------------------------------------------ speculative cuts (prepared in parallel, used by the serial cut when still valid)

        readonly Dictionary<(long, long, long, long, long, long, long, long, long, long), List<PreparedExactCut>> _speculative =
            new Dictionary<(long, long, long, long, long, long, long, long, long, long), List<PreparedExactCut>>();

        /// <summary> speculative cuts used by <see cref="TryCut"/> instead of computing the cut, and offered ones it found invalid or never asked for </summary>
        public long SpeculativeCutsUsed { get; private set; }
        public long SpeculativeCutsDiscarded { get; private set; }

        static (long, long, long, long, long, long, long, long, long, long) ArgKey(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
            => (BitConverter.DoubleToInt64Bits(px), BitConverter.DoubleToInt64Bits(py), BitConverter.DoubleToInt64Bits(axis), BitConverter.DoubleToInt64Bits(lo),
                BitConverter.DoubleToInt64Bits(hi), BitConverter.DoubleToInt64Bits(rIn), BitConverter.DoubleToInt64Bits(rOut), BitConverter.DoubleToInt64Bits(floorZ),
                BitConverter.DoubleToInt64Bits(window), BitConverter.DoubleToInt64Bits(tanBatter));

        /// <summary>
        /// Offers a cut prepared ahead (on another thread, against a speculative <see cref="ParallelCutContext"/>) to the next <see cref="TryCut"/> with exactly
        /// the same arguments. Only a succeeded or refused preparation with a read log is kept; the rest is computed by the cut itself.
        /// </summary>
        internal void OfferSpeculativeCut(PreparedExactCut prep)
        {
            if (prep?.Args == null || prep.CellReads == null || prep.ChunkReads == null || !(prep.Succeeded || prep.Refused)) return;
            var a = prep.Args;
            var k = ArgKey(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9]);
            if (!_speculative.TryGetValue(k, out var list)) _speculative[k] = list = new List<PreparedExactCut>();
            list.Add(prep);
        }

        /// <summary> drops the speculative cuts no cut asked for (the coordinator calls it at the end of its step) </summary>
        internal void ClearSpeculativeCuts()
        {
            foreach (var l in _speculative.Values) SpeculativeCutsDiscarded += l.Count;
            _speculative.Clear();
        }

        PreparedExactCut TakeSpeculativeCut(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
        {
            if (_speculative.Count == 0 || TestHook != null) return null;
            var k = ArgKey(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);
            if (!_speculative.TryGetValue(k, out var list)) return null;
            for (int i = 0; i < list.Count; ++i) {
                var p = list[i];
                if (!SpeculationHolds(p)) continue;
                list.RemoveAt(i);
                if (list.Count == 0) _speculative.Remove(k);
                ++SpeculativeCutsUsed;
                return p;
            }
            return null;
        }

        /// <summary>
        /// True if the live world now holds exactly what the speculative preparation read: every chunk slot the same chunk object (or still empty), none of
        /// them stale (its grid hash still matches, so <see cref="Get"/> would not resync it), and every grid cell the same value. PrepareCut is a function
        /// of its arguments and these reads (chunk solids are never changed in place), so the preparation then equals the cut computed now, bit for bit.
        /// </summary>
        bool SpeculationHolds(PreparedExactCut p)
        {
            foreach (var kv in p.ChunkReads) {
                _chunks.TryGetValue(kv.Key, out var live);
                if (kv.Value == null) { if (live != null) return false; continue; }
                if (!ReferenceEquals(live, kv.Value)) return false;
                int cx = (int)(uint)(kv.Key & 0xffffffff), cy = (int)(kv.Key >> 32);
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                if (live.Hash != HashCells(x0, x1, y0, y1)) return false;
            }
            foreach (var kv in p.CellReads) {
                int x = (int)(uint)(kv.Key & 0xffffffff), y = (int)(kv.Key >> 32);
                if (_store.RawCell(x, y) != kv.Value) return false;
            }
            return true;
        }

        // ------------------------------------------------------------------ cut preparation (live or speculative) & commit

        /// <summary>
        /// The view <see cref="PrepareCut"/> reads the ground through. Live (<see cref="TryCut"/>): the world and the store themselves. Speculative: a thread-private
        /// read-only view with a local overlay, for preparing one excavator's cuts in parallel on a chunk envelope disjoint from the other excavators'; it never
        /// mutates <see cref="ExactDigWorld._chunks"/> or <see cref="DgmTileStore.Tiles"/>, later strips of the same excavator see its earlier ones via
        /// <see cref="_localChunks"/> and <see cref="_localCells"/>, and every read is logged for <see cref="SpeculationHolds"/>.
        /// </summary>
        internal sealed class ParallelCutContext
        {
            readonly DgmTileStore _store;
            readonly ExactDigWorld _world;
            readonly Dictionary<long, Chunk> _localChunks = new Dictionary<long, Chunk>();
            readonly Dictionary<long, ushort> _localCells = new Dictionary<long, ushort>();
            // read log of the cut being prepared (speculative contexts only): every grid cell and chunk slot it read, with the value it saw (null = no chunk).
            // A speculative cut is used later only if all of them still hold (SpeculationHolds), so it equals the cut computed then.
            Dictionary<long, ushort> _cellReads;
            Dictionary<long, Chunk> _chunkReads;

            /// <summary> live: reads and builds go to the world itself, as the serial cut does (<see cref="Get"/> with its resync); speculative: a private overlay with a read log </summary>
            public bool IsLive { get; }

            public ParallelCutContext(DgmTileStore store, ExactDigWorld world, bool live = false)
            {
                _store = store;
                _world = world;
                IsLive = live;
            }

            internal void BeginReadLog() { if (IsLive) return; _cellReads = new Dictionary<long, ushort>(); _chunkReads = new Dictionary<long, Chunk>(); }
            internal (Dictionary<long, ushort> cells, Dictionary<long, Chunk> chunks) EndReadLog()
            {
                var r = (_cellReads, _chunkReads);
                _cellReads = null; _chunkReads = null;
                return r;
            }

            void LogChunk(long k, Chunk c) { if (_chunkReads != null && !_chunkReads.ContainsKey(k)) _chunkReads[k] = c; }

            static long CellKey(int x, int y) => ((long)y << 32) | (uint)x;

            public ushort RawCell(int gx, int gy)
            {
                long k = CellKey(gx, gy);
                if (!(_localCells.Count > 0 && _localCells.TryGetValue(k, out ushort raw)))
                    raw = _store.RawCell(gx, gy);
                if (_cellReads != null && !_cellReads.ContainsKey(k)) _cellReads[k] = raw;
                return raw;
            }

            public double CellHeight(int gx, int gy)
                => _store.ZMin + (RawCell(gx, gy) >> 1) * ((_store.ZMax - _store.ZMin) / 32767.0);

            double Texel(int gx, int gy)
            {
                int maxX = _store.TilesX * DgmTileStore.TileSize - 1, maxY = _store.TilesY * DgmTileStore.TileSize - 1;
                gx = gx < 0 ? 0 : (gx > maxX ? maxX : gx);
                gy = gy < 0 ? 0 : (gy > maxY ? maxY : gy);
                return CellHeight(gx, gy);
            }

            /// <summary> ground height like <see cref="DgmTileStore.SampleHeight"/>, but every cell it reads goes through <see cref="RawCell"/>, so a speculative cut's read log holds it </summary>
            public float LoggedHeight(double x, double y)
            {
                if (_store.Tiles == null || _store.TilesX == 0) return 0f;
                double fx = x - 0.5, fy = y - 0.5;
                int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
                double tx = fx - ix, ty = fy - iy;
                double a = Texel(ix, iy), b = Texel(ix + 1, iy), c = Texel(ix, iy + 1), d = Texel(ix + 1, iy + 1);
                return (float)((a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty);
            }

            public float SampleHeight(double x, double y)
            {
                if (_localCells.Count == 0) return _store.SampleHeight(x, y);
                if (_store.Tiles == null || _store.TilesX == 0) return 0f;
                double fx = x - 0.5, fy = y - 0.5;
                int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
                double tx = fx - ix, ty = fy - iy;
                double a = Texel(ix, iy), b = Texel(ix + 1, iy), c = Texel(ix, iy + 1), d = Texel(ix + 1, iy + 1);
                return (float)((a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty);
            }

            public ulong HashCells(int x0, int x1, int y0, int y1)
            {
                ulong h = 14695981039346656037UL;
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        h ^= RawCell(x, y);
                        h *= 1099511628211UL;
                    }
                return h;
            }

            public bool TryLookupChunk(long k, out Chunk chunk)
            {
                bool found = _localChunks.TryGetValue(k, out chunk) || _world._chunks.TryGetValue(k, out chunk);
                LogChunk(k, found ? chunk : null);
                return found;
            }

            public Chunk GetOrBuildLocal(int cx, int cy, Dictionary<long, Chunk> builtUntouched)
            {
                long k = Key(cx, cy);
                if (IsLive) return _world.Get(cx, cy);
                if (_localChunks.TryGetValue(k, out var lc)) { LogChunk(k, lc); return lc; }
                if (_world._chunks.TryGetValue(k, out var wc)) { LogChunk(k, wc); return wc; }
                LogChunk(k, null);   // built from the cells it reads (logged): the serial cut builds the same chunk if the slot is still empty and the cells unchanged
                var built = _world.BuildCore(cx, cy, CellHeight, HashCells);
                _localChunks[k] = built;
                builtUntouched[k] = built;
                return built;
            }

            public void ApplyLocalCutHeight(int gx, int gy, double z, double span)
            {
                double cur = _store.ZMin + (RawCell(gx, gy) >> 1) * (span / 32767.0);
                if (z >= cur - 1e-4) return;
                int q = Math.Clamp((int)Math.Round((Math.Max(z, _store.ZMin + 1.0) - _store.ZMin) / span * 32767.0), 0, 32767);
                double stored = _store.ZMin + q * (span / 32767.0);
                if (stored >= cur) return;
                _localCells[CellKey(gx, gy)] = (ushort)((q << 1) | 1);
            }

            public void PutLocalChunk(long k, Chunk c) => _localChunks[k] = c;

            public bool CertainlyOverhangs(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
                => ExactDigWorld.CertainlyOverhangsCore(_store, CellHeight, px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);

            public double AnalyticSweep(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
                => ExactDigWorld.AnalyticSweepCore(_store, SampleHeight, px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);
        }

        /// <summary>
        /// Isolated result of a single exact cut computed inside <see cref="PrepareCut"/>; committed serially in fixed excavator order via <see cref="CommitPreparedCut"/>.
        /// </summary>
        internal sealed class PreparedExactCut
        {
            public DigCutRecord Record;
            public bool Succeeded;
            public bool Refused;
            public bool NeedsGridFallback;
            public double BookedM3;
            public List<(int cx, int cy)> Work;
            public bool[] Changed;
            public Chunk[] NewChunks;
            public List<(int x, int y)>[] Owned;
            public double[][] NewTop;
            /// <summary> per changed chunk the removed intervals of its sample columns, and the plan area (m2) that each of them stands for (<see cref="RemovedColumns"/>) </summary>
            public List<(double x, double y, double zTop, double zBot)>[] RemovedCol;
            public double[] ColumnAreaM2;
            public Dictionary<long, Chunk> ExtraChunks;
            /// <summary> seam pairs this cut accepted as one-sided walls; entered in the world's post-hoc set only when the cut commits </summary>
            public readonly List<(bool, double, int)> OneSidedPairs = new List<(bool, double, int)>();
            public Dictionary<long, Chunk> BuiltUntouchedNeighbours;
            /// <summary> speculative cuts: the cells and chunk slots the preparation read, with the values it saw (see <see cref="SpeculationHolds"/>) </summary>
            public Dictionary<long, ushort> CellReads;
            public Dictionary<long, Chunk> ChunkReads;
            /// <summary> the cut's arguments (px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter) as passed in </summary>
            public double[] Args;
        }

        /// <summary>
        /// Computes the conservative set of chunk keys (cx, cy) that a sweep at (<paramref name="px"/>, <paramref name="py"/>)
        /// over world-angle sector [<paramref name="worldA0"/>, <paramref name="worldA0"/> + <paramref name="worldTotal"/>] can read or write,
        /// including the 1-chunk 4-neighbour halo read/split by <see cref="UnifySeams"/> and <see cref="CountSeamMismatches"/> plus the stand cell chunk.
        /// Two excavators with disjoint envelopes never share any chunk, seam neighbour, or grid cell read/write.
        /// </summary>
        internal HashSet<long> ComputeSweepChunkEnvelope(
            double px, double py, double worldA0, double worldTotal,
            double rIn, double rOut, double floorZ, double window, double tanBatter)
        {
            var env = new HashSet<long>();
            if (_store?.Tiles == null) return env;
            int maxCx = Math.Max(0, (MaxSampleX - 1) / ChunkCells);
            int maxCy = Math.Max(0, (MaxSampleY - 1) / ChunkCells);

            void AddWithHalo(int cx, int cy)
            {
                if (cx < 0 || cy < 0 || cx > maxCx || cy > maxCy) return;
                env.Add(Key(cx, cy));
                if (cx + 1 <= maxCx) env.Add(Key(cx + 1, cy));
                if (cx - 1 >= 0) env.Add(Key(cx - 1, cy));
                if (cy + 1 <= maxCy) env.Add(Key(cx, cy + 1));
                if (cy - 1 >= 0) env.Add(Key(cx, cy - 1));
            }

            // Include the excavator stand chunk + halo (SampleHeight at Pos reads bilinear neighbours)
            int standCx = Math.Clamp((int)Math.Floor(px) / ChunkCells, 0, maxCx);
            int standCy = Math.Clamp((int)Math.Floor(py) / ChunkCells, 0, maxCy);
            AddWithHalo(standCx, standCy);

            double floor = Math.Max(floorZ, _store.ZMin + 1.0);
            double top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5);
            double rB = tanBatter > 0.05 ? rOut + Math.Min((top - floor) / tanBatter, 80.0) : rOut;
            double total = Math.Min(Math.Max(0.0, worldTotal), 2.0 * Math.PI);
            const double m = 2.5;
            bool full = total >= 2.0 * Math.PI - 1e-9;

            // O(chunks) conservative sector AABB (strict superset of Footprint + 1-chunk 4-neighbour seam halo)
            double bx0 = px - rB, bx1 = px + rB, by0 = py - rB, by1 = py + rB;
            if (!full) {
                bx0 = by0 = double.MaxValue; bx1 = by1 = double.MinValue;
                void AddPt(double ang, double r)
                {
                    double x = px + r * Math.Cos(ang), y = py + r * Math.Sin(ang);
                    if (x < bx0) bx0 = x;
                    if (x > bx1) bx1 = x;
                    if (y < by0) by0 = y;
                    if (y > by1) by1 = y;
                }
                double rr0 = Math.Max(0.0, r0 - m);
                AddPt(worldA0, rr0); AddPt(worldA0, rB);
                AddPt(worldA0 + total, rr0); AddPt(worldA0 + total, rB);
                for (int k = (int)Math.Ceiling(worldA0 / (0.5 * Math.PI)); k * 0.5 * Math.PI <= worldA0 + total; ++k)
                    AddPt(k * 0.5 * Math.PI, rB);
            }

            int x0 = Math.Max(0, (int)Math.Floor(bx0 - m - 1));
            int x1 = Math.Min(MaxSampleX, (int)Math.Ceiling(bx1 + m));
            int y0 = Math.Max(0, (int)Math.Floor(by0 - m - 1));
            int y1 = Math.Min(MaxSampleY, (int)Math.Ceiling(by1 + m));

            int cx0 = Math.Max(0, x0 / ChunkCells - 1);
            int cx1 = Math.Min(maxCx, x1 / ChunkCells + 1);
            int cy0 = Math.Max(0, y0 / ChunkCells - 1);
            int cy1 = Math.Min(maxCy, y1 / ChunkCells + 1);

            for (int cy = cy0; cy <= cy1; ++cy)
                for (int cx = cx0; cx <= cx1; ++cx)
                    env.Add(Key(cx, cy));
            return env;
        }

        /// <summary>
        /// True if any existing chunk in <paramref name="envelope"/> has a grid hash that differs from the current
        /// <see cref="DgmTileStore"/> (e.g., because a dump or grid cut edited its cells). Such an excavator falls back
        /// to serial so <see cref="Get"/> runs its exact cascade resync and <see cref="DigCutRecord.ChunksResynced"/> count.
        /// </summary>
        internal bool HasStaleChunkInEnvelope(HashSet<long> envelope)
        {
            foreach (long k in envelope) {
                if (!_chunks.TryGetValue(k, out var c)) continue;
                int cx = (int)(uint)(k & 0xffffffff), cy = (int)(k >> 32);
                if (c.TileGen == ChunkTileGen(cx, cy)) continue;
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                if (c.Hash != HashCells(x0, x1, y0, y1)) return true;
            }
            return false;
        }

        /// <summary>
        /// Computes one exact Boolean cut against <paramref name="ctx"/>; <see cref="CommitPreparedCut"/> applies it. This is the only implementation of the cut:
        /// <see cref="TryCut"/> runs it on a live context (chunks fetched and resynced in the world, as the cut always did); a speculative context (another thread,
        /// ahead of the serial step) changes nothing shared and logs what it read, so <see cref="TakeSpeculativeCut"/> can tell whether the result still holds.
        /// </summary>
        internal PreparedExactCut PrepareCut(
            ParallelCutContext ctx,
            double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter,
            int maxInnerParallelism = -1, DigCutRecord rec = null)
        {
            rec ??= new DigCutRecord {
                RequestedMode = DigMode.ExactBoolean,
                UsedMode = DigMode.HeightGrid,
                Px = px, Py = py, Axis = axis, Lo = lo, Hi = hi, RIn = rIn, ROut = rOut, FloorZ = floorZ, Window = window, TanBatter = tanBatter,
                AnalyticSweepM3 = ctx.AnalyticSweep(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter)
            };
            ctx.BeginReadLog();
            PreparedExactCut p;
            Dictionary<long, ushort> cellReads;
            Dictionary<long, Chunk> chunkReads;
            try { p = PrepareCutCore(ctx, px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter, maxInnerParallelism, rec); }
            finally { (cellReads, chunkReads) = ctx.EndReadLog(); }
            p.CellReads = cellReads; p.ChunkReads = chunkReads;
            p.Args = new[] { px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter };
            return p;
        }

        /// <summary> the pivot of a cut beside a seam plane by less than the seam snap is put on it (<see cref="SeamCoordinate"/>, #3003); only a test switches it off, to compare </summary>
        internal bool PivotOnSeamForTests = true;

        /// <summary>
        /// The coordinate (x or y) of a cut's pivot, or that of the chunk seam plane if it lies within <see cref="SeamTwinDistance"/> of one. A flat side of the cutter that is parallel to a
        /// seam and beside it by less than that leaves a pocket or a sheet of ground thinner than the snap of the seam vertices, and the snap presses it onto the seam as a second layer of
        /// wall: crossings, or walls that disagree (#3003). On the plane the cut is moved by at most the snap distance, and both chunks see the same face.
        /// </summary>
        internal static double SeamCoordinate(double p)
        {
            double plane = Math.Round((p - 0.5) / ChunkCells) * ChunkCells + 0.5;
            return Math.Abs(p - plane) <= SeamTwinDistance ? plane : p;
        }

        PreparedExactCut PrepareCutCore(
            ParallelCutContext ctx,
            double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter,
            int maxInnerParallelism, DigCutRecord rec)
        {
            var prep = new PreparedExactCut { Record = rec };
            var builtUntouched = new Dictionary<long, Chunk>();
            var sw = Stopwatch.StartNew();
            var ph = rec.Phases;
            double lap = 0;
            void Lap(string k) { double t = sw.Elapsed.TotalMilliseconds; AddPhase(ph, k, t - lap); lap = t; }

            if (PivotOnSeamForTests) { rec.Px = px = SeamCoordinate(px); rec.Py = py = SeamCoordinate(py); }
            DMesh3 cutter = BuildCutter(px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter, _store.ZMin);
            if (cutter == null) { rec.Reason = "empty cutter"; prep.NeedsGridFallback = true; return prep; }
            if (SignedVolume(cutter) < 0) cutter.ReverseOrientation();
            rec.CutterTriangles = cutter.TriangleCount;
            double floor = Math.Max(floorZ, _store.ZMin + 1.0), top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5), rB = tanBatter > 0.05 ? rOut + Math.Min((top - floor) / tanBatter, 80.0) : rOut;
            double total = Math.Min(lo + hi, 2 * Math.PI);
            Lap("dig.cutter");

            var foot = Footprint(px, py, axis - lo, total, r0, rB, MaxSampleX, MaxSampleY);
            return PrepareCutBody(ctx, cutter, foot, floor, top, allowOverhang: false, maxInnerParallelism, rec, prep, builtUntouched, sw, lap);
        }

        PreparedExactCut PrepareCutFromCutter(
            ParallelCutContext ctx,
            DMesh3 cutter,
            bool allowOverhang,
            int maxInnerParallelism,
            DigCutRecord rec)
        {
            var prep = new PreparedExactCut { Record = rec };
            var builtUntouched = new Dictionary<long, Chunk>();
            var sw = Stopwatch.StartNew();
            var ph = rec.Phases;
            double lap = 0;
            void Lap(string k) { double t = sw.Elapsed.TotalMilliseconds; AddPhase(ph, k, t - lap); lap = t; }

            if (cutter == null || cutter.TriangleCount < 4) { rec.Reason = "empty cutter"; prep.NeedsGridFallback = true; return prep; }
            if (SignedVolume(cutter) < 0) cutter.ReverseOrientation();
            rec.CutterTriangles = cutter.TriangleCount;
            AxisAlignedBox3d bb = cutter.CachedBounds;
            double floor = Math.Max(bb.Min.z, _store.ZMin + 1.0);
            double top = Math.Max(floor + 0.5, bb.Max.z);
            Lap("dig.cutter");

            var foot = MeshFootprint(cutter, MaxSampleX, MaxSampleY);
            if (foot.Count == 0) { rec.Reason = "outside terrain"; return prep; }
            return PrepareCutBody(ctx, cutter, foot, floor, top, allowOverhang, maxInnerParallelism, rec, prep, builtUntouched, sw, lap);
        }

        PreparedExactCut PrepareCutBody(
            ParallelCutContext ctx,
            DMesh3 cutter,
            List<(int x, int y)> foot,
            double floor,
            double top,
            bool allowOverhang,
            int maxInnerParallelism,
            DigCutRecord rec,
            PreparedExactCut prep,
            Dictionary<long, Chunk> builtUntouched,
            Stopwatch sw,
            double lap)
        {
            var ph = rec.Phases;
            void Lap(string k) { double t = sw.Elapsed.TotalMilliseconds; AddPhase(ph, k, t - lap); lap = t; }
            double quantum = Math.Max(1.0, _store.ZMax - _store.ZMin) / 32767.0;
            var workSet = new Dictionary<long, (int cx, int cy)>();
            var meshAbove = new Dictionary<long, bool>();
            bool MeshAbove(int cx, int cy)
            {
                long k = Key(cx, cy);
                if (!meshAbove.TryGetValue(k, out bool b))
                    meshAbove[k] = b = ctx.TryLookupChunk(k, out Chunk ch) && ch.MaxZ > floor;
                return b;
            }
            foreach (var (x, y) in foot) {
                bool sampleAbove = ctx.CellHeight(x, y) + quantum > floor;
                int cxa = x / ChunkCells, cya = y / ChunkCells;
                for (int ddx = 0; ddx <= 1; ++ddx)
                    for (int ddy = 0; ddy <= 1; ++ddy) {
                        int cx = cxa - ddx, cy = cya - ddy;
                        if (cx < 0 || cy < 0) continue;
                        if ((ddx == 1 && x != cxa * ChunkCells) || (ddy == 1 && y != cya * ChunkCells)) continue;
                        Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                        if (x < x0 || x > x1 || y < y0 || y > y1) continue;
                        if (sampleAbove || MeshAbove(cx, cy)) workSet[Key(cx, cy)] = (cx, cy);
                    }
            }
            var work = new List<(int cx, int cy)>(workSet.Values);
            work.Sort();
            rec.FootprintColumns = foot.Count;
            Lap("dig.footprint");
            if (work.Count == 0) {
                rec.UsedMode = DigMode.ExactBoolean;
                rec.Ms = sw.Elapsed.TotalMilliseconds;
                prep.Succeeded = true;
                prep.Work = work;
                return prep;
            }

            var chunks = new Chunk[work.Count];
            long resyncBefore = ResyncedChunks;
            for (int i = 0; i < work.Count; ++i)
                chunks[i] = ctx.GetOrBuildLocal(work[i].cx, work[i].cy, builtUntouched);
            // the existing neighbours too: the seam steps below read them, and a resync there (the grid changed under one) could cascade into a chunk of
            // this cut after its snapshot. A speculative cut only records them: it is used only if none of them changed or went stale (SpeculationHolds),
            // so the serial cut would find nothing to resync either
            int maxCx0 = (MaxSampleX - 1) / ChunkCells, maxCy0 = (MaxSampleY - 1) / ChunkCells;
            for (int i = 0; i < work.Count; ++i)
                foreach (var (bx, by) in new[] { (work[i].cx + 1, work[i].cy), (work[i].cx - 1, work[i].cy), (work[i].cx, work[i].cy + 1), (work[i].cx, work[i].cy - 1) })
                    if (bx >= 0 && by >= 0 && bx <= maxCx0 && by <= maxCy0 && ctx.TryLookupChunk(Key(bx, by), out _) && ctx.IsLive) Get(bx, by);
            if (ctx.IsLive)
                for (int i = 0; i < work.Count; ++i) chunks[i] = _chunks[Key(work[i].cx, work[i].cy)];   // (a later Get can have resynced an earlier one)
            rec.ChunksResynced = (int)(ResyncedChunks - resyncBefore);
            Lap("dig.chunks");

            var results = new DMesh3[work.Count];
            var changed = new bool[work.Count];
            var errors = new string[work.Count];
            var before = new double[work.Count];
            var after = new double[work.Count];
            var tiny = new bool[work.Count];
            var libPhases = new Dictionary<string, long>[work.Count];
            var pairCounts = new long[work.Count, 2];
            var repairMs = new double[work.Count];
            var checkMs = new double[work.Count];
            var repairCounts = new long[work.Count, 2];
            var overhangArea = new double[work.Count];
            var oldFoldArea = new double[work.Count];
            var foldArea = new double[work.Count];
            var seamSnaps = new int[work.Count];
            var emptyShells = new int[work.Count];
            var extra = new Dictionary<long, DMesh3>();

            var pOpts = maxInnerParallelism > 0 ? new ParallelOptions { MaxDegreeOfParallelism = maxInnerParallelism } : new ParallelOptions();
            Parallel.For(0, work.Count, pOpts, i => {
                try {
                    var op = new ExactMeshBoolean(chunks[i].Mesh, new DMesh3(cutter), ExactMeshBoolean.Operations.Difference) { SafeRounding = false };
                    if (MeasureCertifiedChunks)
                        CertifyFirstInput(op);
                    bool ok = op.Compute();
                    if (op.Counts.TryGetValue("self_join_skipped", out long skippedJoins))
                        System.Threading.Interlocked.Add(ref selfJoinsSkipped, skippedJoins);
                    libPhases[i] = op.PhaseMilliseconds;
                    op.Counts.TryGetValue("candidate_pairs", out pairCounts[i, 0]);
                    op.Counts.TryGetValue("intersecting_pairs", out pairCounts[i, 1]);
                    if (!ok || op.Result == null) { errors[i] = $"boolean {op.Status}: {op.Error}"; return; }
                    if (pairCounts[i, 1] == 0) { results[i] = chunks[i].Mesh; return; }
                    changed[i] = true;
                    results[i] = op.Result;
                    // only the downward area this cut adds counts (see TryCut)
                    overhangArea[i] = NewOverhangArea(op.Result, chunks[i].Mesh, _store.ZMin);
                    oldFoldArea[i] = OverhangArea(op.Result, _store.ZMin) - overhangArea[i];
                } catch (Exception e) { errors[i] = "exception " + e.GetType().Name + ": " + e.Message; }
            });

            Chunk GetLocal(int cx, int cy) => ctx.GetOrBuildLocal(cx, cy, builtUntouched);

            if (Array.TrueForAll(errors, e => e == null)) {
                for (int i = 0; i < work.Count; ++i)
                    if (changed[i] && errors[i] == null) TestHook?.Invoke("result", work[i].cx, work[i].cy, results[i]);
                rec.SeamSplits = UnifySeams(work, chunks, results, changed, extra, seamSnaps, GetLocal);
            }

            Parallel.For(0, work.Count, pOpts, i => {
                if (!changed[i] || errors[i] != null) return;
                try {
                    var t0 = Stopwatch.StartNew();
                    DMesh3 res = results[i];
                    emptyShells[i] = DropEmptyShells(res, SeamTest(work[i].cx, work[i].cy));
                    string why = RepairAndCheck(res, SeamTest(work[i].cx, work[i].cy), SeamPlanes(work[i].cx, work[i].cy), _store.ZMin, out repairMs[i], out repairCounts[i, 0], out repairCounts[i, 1], out tiny[i]);
                    checkMs[i] = t0.Elapsed.TotalMilliseconds - repairMs[i];
                    if (why.Length > 0) { errors[i] = why; return; }
                    foldArea[i] = OverhangArea(res, _store.ZMin);
                    before[i] = SignedVolume(chunks[i].Mesh);
                    after[i] = SignedVolume(res);
                } catch (Exception e) { errors[i] = "exception " + e.GetType().Name + ": " + e.Message; }
            });

            string extraError = null;
            foreach (var kv in extra) {
                int ecx = (int)(uint)(kv.Key & 0xffffffff), ecy = (int)(kv.Key >> 32);
                TestHook?.Invoke("extra", ecx, ecy, kv.Value);
                string why = RepairAndCheck(kv.Value, SeamTest(ecx, ecy), SeamPlanes(ecx, ecy), _store.ZMin, out _, out _, out _, out _);
                if (why.Length > 0) extraError ??= $"neighbour chunk ({ecx},{ecy}) outside the cut: {why}";
            }

            for (int i = 0; i < work.Count; ++i) {
                if (libPhases[i] != null)
                    foreach (var kv in libPhases[i])
                        if (kv.Key.IndexOf('.') < 0) AddPhase(ph, "lib." + kv.Key, kv.Value);
                AddPhase(ph, "dig.repair_cpu", repairMs[i]);
                AddPhase(ph, "dig.check_cpu", checkMs[i]);
                rec.CandidatePairs += pairCounts[i, 0]; rec.IntersectingPairs += pairCounts[i, 1];
                rec.SeamSnaps += seamSnaps[i];
                rec.EmptyShells += emptyShells[i];
                rec.RepairEdits += repairCounts[i, 0]; rec.RoundingCrossings += repairCounts[i, 1];
                if (tiny[i]) ++rec.ChunksWithTinyTriangles;
                if (changed[i]) ++rec.ChunksChanged;
            }
            Lap("dig.boolean");

            double roof = 0;
            for (int i = 0; i < work.Count; ++i) { roof += overhangArea[i]; rec.RepairFoldAreaM2 += foldArea[i]; rec.OldFoldAreaM2 += oldFoldArea[i]; }
            rec.OverhangAreaM2 = roof;
            if (!allowOverhang && roof > OverhangToleranceM2) {
                rec.Refused = true;
                rec.Reason = $"the cut would leave {roof:F2} m2 of ground overhanging it (ground above the cut top {top:F1} m: bench higher than the reach)";
                rec.Ms = sw.Elapsed.TotalMilliseconds;
                prep.Refused = true;
                prep.BuiltUntouchedNeighbours = builtUntouched;
                return prep;
            }
            for (int i = 0; i < work.Count; ++i)
                if (errors[i] != null) { if (ctx.IsLive) Dump(rec, cutter, work, chunks); rec.Reason = $"chunk ({work[i].cx},{work[i].cy}): {errors[i]}"; rec.Ms = sw.Elapsed.TotalMilliseconds; prep.NeedsGridFallback = true; return prep; }
            if (extraError != null) { if (ctx.IsLive) Dump(rec, cutter, work, chunks); rec.Reason = extraError; rec.Ms = sw.Elapsed.TotalMilliseconds; prep.NeedsGridFallback = true; return prep; }

            rec.SeamMismatches = CountSeamMismatches(work, results, changed, extra, GetLocal, rec, prep.OneSidedPairs, ctx.LoggedHeight);
            Lap("dig.seams");
            if (rec.SeamMismatches > 0) {
                if (ctx.IsLive) Dump(rec, cutter, work, chunks);
                rec.Reason = $"seam mismatch on {rec.SeamMismatches} shared plane(s)";
                rec.Ms = sw.Elapsed.TotalMilliseconds;
                prep.NeedsGridFallback = true;
                return prep;
            }

            var trees = new DMeshAABBTree3[work.Count];
            var oldTrees = new DMeshAABBTree3[work.Count];
            var owned = new List<(int x, int y)>[work.Count];
            var idxOf = new Dictionary<long, int>();
            for (int i = 0; i < work.Count; ++i) { idxOf[Key(work[i].cx, work[i].cy)] = i; owned[i] = new List<(int, int)>(); }
            foreach (var (x, y) in foot) {
                int cx = Math.Min(x / ChunkCells, (MaxSampleX - 1) / ChunkCells), cy = Math.Min(y / ChunkCells, (MaxSampleY - 1) / ChunkCells);
                if (idxOf.TryGetValue(Key(cx, cy), out int i) && changed[i]) owned[i].Add((x, y));
            }
            var newTop = new double[work.Count][];
            var removedCol = new List<(double x, double y, double zTop, double zBot)>[work.Count];
            var columnArea = new double[work.Count];
            var overhangCnt = new int[work.Count];
            double zRay = _store.ZMax + 10.0;
            Parallel.For(0, work.Count, pOpts, i => {
                if (!changed[i]) return;
                var mesh = results[i];
                trees[i] = new DMeshAABBTree3(mesh, true);
                oldTrees[i] = chunks[i].Tree ?? new DMeshAABBTree3(chunks[i].Mesh, true);
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                var tops = new double[owned[i].Count];
                var rem = new List<(double, double, double, double)>();
                var scratch = new List<int>();
                for (int k = 0; k < owned[i].Count; ++k) {
                    var (x, y) = owned[i][k];
                    double ex = x == x0 ? 1e-6 : (x == x1 ? -1e-6 : 0.0), ey = y == y0 ? 1e-6 : (y == y1 ? -1e-6 : 0.0);
                    int t = trees[i].FindNearestHitTriangle(new Ray3d(new Vector3d(x + 0.5 + ex, y + 0.5 + ey, zRay), new Vector3d(0, 0, -1)));
                    tops[k] = t == DMesh3.InvalidID ? double.NaN
                        : zRay - MeshQueries.TriangleIntersection(mesh, t, new Ray3d(new Vector3d(x + 0.5 + ex, y + 0.5 + ey, zRay), new Vector3d(0, 0, -1))).RayParameter;
                    double bx = x + 0.5 + (x < x1 ? 0.4137 : -0.4137), by = y + 0.5 + (y < y1 ? 0.3071 : -0.3071);
                    var hOld = ColumnHits(chunks[i].Mesh, oldTrees[i], bx, by, zRay, scratch);
                    var hNew = ColumnHits(mesh, trees[i], bx, by, zRay, scratch);
                    if (hOld.Count % 2 != 0 || hNew.Count % 2 != 0) continue;
                    if (hNew.Count > 2) ++overhangCnt[i];
                    AddRemoved(rem, bx, by, hOld, hNew);
                }
                newTop[i] = tops;
                (removedCol[i], columnArea[i]) = RemovedColumns(chunks[i].Mesh, mesh, rem, before[i] - after[i]);
            });
            Lap("dig.view");

            // Update the thread-private overlay so a subsequent strip by the SAME excavator in this step sees the exact post-cut grid & chunks.
            double span = Math.Max(1.0, _store.ZMax - _store.ZMin);
            double booked = 0;
            int ov = 0;
            for (int i = 0; i < work.Count; ++i) {
                if (!changed[i]) continue;
                for (int k = 0; k < owned[i].Count; ++k) {
                    double z = newTop[i][k];
                    if (double.IsNaN(z)) z = _store.ZMin + 1.0;
                    var (x, y) = owned[i][k];
                    ctx.ApplyLocalCutHeight(x, y, z, span);
                }
                foreach (var (_, _, zt, zb) in removedCol[i]) booked += (zt - zb) * columnArea[i];
                ov += overhangCnt[i];
            }

            double exact = 0, tris0 = 0, tris1 = 0;
            var newChunks = new Chunk[work.Count];
            for (int i = 0; i < work.Count; ++i) {
                tris0 += chunks[i].Mesh.TriangleCount; tris1 += results[i].TriangleCount;
                Range(work[i].cx, work[i].cy, out int x0, out int x1, out int y0, out int y1);
                long key = Key(work[i].cx, work[i].cy);
                if (!changed[i]) {
                    var o = chunks[i];
                    var nc = new Chunk { Mesh = o.Mesh, Tree = o.Tree, Hash = ctx.HashCells(x0, x1, y0, y1), OverhangCells = o.OverhangCells, MaxZ = o.MaxZ, TileGen = ChunkTileGen(work[i].cx, work[i].cy) };
                    newChunks[i] = nc;
                    ctx.PutLocalChunk(key, nc);
                    continue;
                }
                exact += before[i] - after[i];
                var nc2 = new Chunk { Mesh = results[i], Tree = trees[i], Hash = ctx.HashCells(x0, x1, y0, y1), OverhangCells = overhangCnt[i], MaxZ = MaxZOf(results[i]), TileGen = ChunkTileGen(work[i].cx, work[i].cy) };
                newChunks[i] = nc2;
                ctx.PutLocalChunk(key, nc2);
            }
            var extraChunks = new Dictionary<long, Chunk>(extra.Count);
            foreach (var kv in extra) {
                ctx.TryLookupChunk(kv.Key, out var old);
                var ec = new Chunk { Mesh = kv.Value, Tree = null, Hash = old.Hash, OverhangCells = old.OverhangCells, MaxZ = MaxZOf(kv.Value), TileGen = old.TileGen };
                extraChunks[kv.Key] = ec;
                ctx.PutLocalChunk(kv.Key, ec);
            }

            rec.UsedMode = DigMode.ExactBoolean;
            rec.ChunksCut = work.Count;
            rec.TrisBefore = (long)tris0; rec.TrisAfter = (long)tris1;
            rec.ExactRemovedM3 = exact;
            rec.BookedM3 = booked;
            rec.OverhangCells = ov;
            rec.Ms = sw.Elapsed.TotalMilliseconds;

            prep.Succeeded = true;
            prep.BookedM3 = booked;
            prep.Work = work;
            prep.Changed = changed;
            prep.NewChunks = newChunks;
            prep.Owned = owned;
            prep.NewTop = newTop;
            prep.RemovedCol = removedCol;
            prep.ColumnAreaM2 = columnArea;
            prep.ExtraChunks = extraChunks;
            prep.BuiltUntouchedNeighbours = builtUntouched;
            return prep;
        }

        /// <summary>
        /// Commits a <see cref="PreparedExactCut"/> serially onto <see cref="_store"/> and <see cref="_chunks"/> in fixed excavator order.
        /// Produces bit-identical tile heights, class bookings, excavated totals, and chunk solids to <see cref="TryCut"/>.
        /// </summary>
        internal void CommitPreparedCut(PreparedExactCut prep, HashSet<int> touchedTiles, out double bookedM3)
        {
            var sw = Stopwatch.StartNew();
            if (prep.BuiltUntouchedNeighbours != null) {
                foreach (var kv in prep.BuiltUntouchedNeighbours)
                    if (!_chunks.ContainsKey(kv.Key)) {
                        int bcx = (int)(uint)(kv.Key & 0xffffffff), bcy = (int)(kv.Key >> 32);
                        kv.Value.TileGen = ChunkTileGen(bcx, bcy);   // (as if built now, like the serial Get; tiles can have other writes since the preparation)
                        _chunks[kv.Key] = kv.Value;
                    }
            }
            if (!prep.Succeeded || prep.Work == null || prep.Work.Count == 0) {
                bookedM3 = 0.0;
                return;
            }

            double span = Math.Max(1.0, _store.ZMax - _store.ZMin);
            double gridDrop = 0, booked = 0;
            for (int i = 0; i < prep.Work.Count; ++i) {
                if (!prep.Changed[i]) continue;
                for (int k = 0; k < prep.Owned[i].Count; ++k) {
                    double z = prep.NewTop[i][k];
                    if (double.IsNaN(z)) z = _store.ZMin + 1.0;
                    var (x, y) = prep.Owned[i][k];
                    if (_store.ApplyCutHeight(x, y, z, span, touchedTiles, out double drop, book: false)) gridDrop += drop;
                }
                double area = prep.ColumnAreaM2[i];
                foreach (var (x, y, zt, zb) in prep.RemovedCol[i]) {
                    _store.BookRemoved(x, y, zt, zb, area);
                    booked += (zt - zb) * area;
                }
            }
            _store.AddExcavated(booked);
            bookedM3 = booked;
            prep.Record.GridRemovedM3 = gridDrop;
            prep.Record.BookedM3 = booked;

            for (int i = 0; i < prep.Work.Count; ++i) {
                long key = Key(prep.Work[i].cx, prep.Work[i].cy);
                prep.NewChunks[i].TileGen = ChunkTileGen(prep.Work[i].cx, prep.Work[i].cy);   // (after the writes, as the serial cut; the cut's own writes do not count)
                _chunks[key] = prep.NewChunks[i];
            }
            if (prep.ExtraChunks != null) {
                foreach (var kv in prep.ExtraChunks)
                    _chunks[kv.Key] = kv.Value;
            }
            lock (_wallPairs) foreach (var k in prep.OneSidedPairs) _wallPairs.Add(k);

            double commitMs = sw.Elapsed.TotalMilliseconds;
            AddPhase(prep.Record.Phases, "dig.commit", commitMs);
            prep.Record.Ms += commitMs;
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
        /// <summary> Accept a seam pair whose faces differ only by a one-sided wall (see <see cref="SeamsAgreeWorld"/>). Default on (owner decision 2026-12-17, #3003); false restores the strict comparison (A/B runs, tests). Per world, so tests that switch it do not race. </summary>
        public bool AcceptOneSidedSeamWall = true;

        /// <summary> seam pairs (plane, chunk index along the plane) that a committed cut left with a one-sided wall; read only by <see cref="SeamsAgreePostHoc"/> </summary>
        readonly HashSet<(bool, double, int)> _wallPairs = new HashSet<(bool, double, int)>();
        public int OneSidedWallPairs { get { lock (_wallPairs) return _wallPairs.Count; } }

        public static bool SeamsAgree(DMesh3 a, DMesh3 b, bool xAxis, double v, out string detail) => SeamsAgreeStrict(a, b, xAxis, v, out detail);

        /// <summary>
        /// Seam comparison of the world; it reads only its arguments and the cut record, no state of earlier cuts (so a discarded speculative cut or a fall-back leaves nothing behind).
        /// Strictly equal faces agree. With <see cref="AcceptOneSidedSeamWall"/> a pair also agrees when (1) the smaller face's vertex set lies in the larger's and the larger has more area
        /// (the other side has no material there: its chunk was cut open), and either (2a) neither side's seam face changed in this cut (areas equal to those before the cut: the one-sided wall
        /// is inherited from an earlier cut that was judged then), or (2b) the larger side's seam face has the area it had before the cut (it may carry more vertices: the cutter's edges are imprinted;
        /// the cut removed nothing from that chunk at the plane, so the difference is the wall the cut took out of the other chunk) and (3) the cutter has a radial face in this plane
        /// (in the plane to 1e-9 m and 1e-9 in the direction cosine, area &gt; 0 over this stretch, heights sampled every 2 mm), or (2c) the pair had an open wall before the cut and the cut opened no new piece of it (<see cref="OpenWallOnlyCut"/>: a later cut takes a part of the same
        /// seam away from both chunks, or a part of the open wall itself). "Same area" means relative 1e-9 in (2a) and (2b), the rounding of the vertices in (2c). <paramref name="preA"/>/<paramref name="preB"/> are the chunks' meshes before the cut. <paramref name="height"/> is the ground read of condition (3); a preparation in a speculative context MUST pass its logged, overlay-honouring read (null reads the store directly, for serial callers and tests only).
        /// </summary>
        public bool SeamsAgreeWorld(DMesh3 a, DMesh3 b, DMesh3 preA, DMesh3 preB, bool xAxis, double v, int seg, int t0, int t1, DigCutRecord rec, List<(bool, double, int)> accepted, out string detail, Func<double, double, float> height = null)
        {
            if (SeamsAgreeStrict(a, b, xAxis, v, out detail)) return true;
            if (!AcceptOneSidedSeamWall) return false;
            if (preA == null || preB == null) return false;
            var (va, aa) = SeamFace(a, xAxis, v);
            var (vb, ab) = SeamFace(b, xAxis, v);
            var sa = new HashSet<(double, double)>(va); var sb = new HashSet<(double, double)>(vb);
            bool aLarger = va.All(sb.Contains) && ab > aa ? false : (vb.All(sa.Contains) && aa > ab);
            bool bLarger = !aLarger && va.All(sb.Contains) && ab > aa;
            if (!aLarger && !bLarger) return false;
            var (_, apA) = SeamFace(preA, xAxis, v);
            var (_, apB) = SeamFace(preB, xAxis, v);
            bool SameArea(double x, double y) => Math.Abs(x - y) <= 1e-9 * Math.Max(1.0, Math.Max(x, y));
            if (SameArea(aa, apA) && SameArea(ab, apB)) { detail = "one-sided wall inherited: " + detail; return true; }
            if (OpenWallOnlyCut(aLarger ? a : b, aLarger ? b : a, aLarger ? preA : preB, aLarger ? preB : preA, xAxis, v)) { detail = "one-sided wall cut further: " + detail; return true; }
            if (rec == null) return false;
            var (al, ap) = aLarger ? (aa, apA) : (ab, apB);
            if (!SameArea(al, ap)) return false;
            if (CutterPlaneFaceArea(rec, xAxis, v, t0 + 0.5, t1 + 0.5, height ?? _store.SampleHeight) <= 0) return false;
            System.Threading.Interlocked.Increment(ref rec.OneSidedWalls);
            accepted?.Add((xAxis, v, seg));
            detail = "one-sided wall accepted: " + detail; return true;
        }

        /// <summary> (2c) of <see cref="SeamsAgreeWorld"/>: the pair had an open wall before the cut, and the cut opened no new piece of it (a test switches it off, to compare) </summary>
        internal bool AcceptCutOpenWallForTests = true;

        /// <summary>
        /// The walls of a pair compared as regions of their plane, before and after the cut: no wall grew, the smaller wall lies in the larger one, and it is all that the larger one has of the
        /// smaller wall before the cut. What the larger side has beyond the smaller one was open before the cut. No wall may be folded (its areas would count twice). Compared by area, because the two
        /// sides are triangulated differently and a slanted border of the open piece is hit at another place than the border of the smaller wall.
        /// </summary>
        bool OpenWallOnlyCut(DMesh3 large, DMesh3 small, DMesh3 preLarge, DMesh3 preSmall, bool xAxis, double v)
        {
            if (!AcceptCutOpenWallForTests) return false;
            var walls = new List<Vector2d[]>[4];
            var areas = new double[4];
            double largest = 0, border = 0;   // (largest coordinate, longest wall border: for the tolerance)
            DMesh3[] meshes = { large, small, preLarge, preSmall };
            var signed = new double[4];
            for (int i = 0; i < 4; ++i) {
                walls[i] = new List<Vector2d[]>();
                var open = new HashSet<(Vector2d, Vector2d)>();
                foreach (int t in meshes[i].TriangleIndices()) {
                    Index3i f = meshes[i].GetTriangle(t);
                    Vector3d a = meshes[i].GetVertex(f.a), b = meshes[i].GetVertex(f.b), c = meshes[i].GetVertex(f.c);
                    if ((xAxis ? a.x : a.y) != v || (xAxis ? b.x : b.y) != v || (xAxis ? c.x : c.y) != v) continue;
                    Vector2d Q(Vector3d q) => new Vector2d(xAxis ? q.y : q.x, q.z);
                    var p = new[] { Q(a), Q(b), Q(c) };
                    foreach (Vector2d q in p) largest = Math.Max(largest, Math.Max(Math.Abs(q.x), Math.Abs(q.y)));
                    for (int k = 0; k < 3; ++k)
                        if (!open.Remove((p[(k + 1) % 3], p[k]))) open.Add((p[k], p[(k + 1) % 3]));
                    double area = PolygonArea(p, 3);
                    signed[i] += area;
                    areas[i] += Math.Abs(area);
                    if (area < 0) (p[1], p[2]) = (p[2], p[1]);
                    if (area != 0) walls[i].Add(p);
                }
                double length = 0;
                foreach (var (p, q) in open) length += (q - p).Length;
                border = Math.Max(border, length);
            }
            // (a new vertex is the exact cut point rounded once per coordinate; a border of this length whose vertices are off by that much changes the area by at most this. Not relative
            // to the wall's area: a wall of thousands of m2 can be open over a strip micrometres wide, #2904)
            double tol = MathUtil.Epsilon * 2 * largest * border;
            for (int i = 0; i < 4; ++i)
                if (Math.Abs(Math.Abs(signed[i]) - areas[i]) > tol) return false;   // folded
            if (areas[2] <= areas[3] + tol) return false;     // no open wall before the cut on this side: a difference, even within the tolerance, is the cut's own
            return Math.Abs(OverlapArea(walls[1], walls[0]) - areas[1]) <= tol
                && Math.Abs(OverlapArea(walls[3], walls[0]) - areas[1]) <= tol
                && Math.Abs(OverlapArea(walls[1], walls[3]) - areas[1]) <= tol
                && Math.Abs(OverlapArea(walls[0], walls[2]) - areas[0]) <= tol;
        }

        static double PolygonArea(Vector2d[] p, int n)
        {
            double s = 0;
            for (int i = 1; i + 1 < n; ++i) s += (p[i].x - p[0].x) * (p[i + 1].y - p[0].y) - (p[i].y - p[0].y) * (p[i + 1].x - p[0].x);
            return 0.5 * s;
        }

        /// <summary> area that two sets of counter-clockwise triangles have in common (the triangles of one set do not overlap) </summary>
        static double OverlapArea(List<Vector2d[]> first, List<Vector2d[]> second)
        {
            double sum = 0;
            Vector2d[] p = new Vector2d[8], q = new Vector2d[8];
            foreach (Vector2d[] s in first) {
                double x0 = Math.Min(s[0].x, Math.Min(s[1].x, s[2].x)), x1 = Math.Max(s[0].x, Math.Max(s[1].x, s[2].x));
                foreach (Vector2d[] t in second) {
                    if (Math.Min(t[0].x, Math.Min(t[1].x, t[2].x)) >= x1 || Math.Max(t[0].x, Math.Max(t[1].x, t[2].x)) <= x0) continue;
                    int n = 3;
                    for (int i = 0; i < 3; ++i) p[i] = s[i];
                    for (int k = 0; k < 3 && n > 0; ++k) {
                        Vector2d a = t[k], d = t[(k + 1) % 3] - a;
                        double Side(Vector2d z) => d.x * (z.y - a.y) - d.y * (z.x - a.x);
                        int m = 0;
                        for (int i = 0; i < n; ++i) {
                            Vector2d u = p[i], w = p[(i + 1) % n];
                            double su = Side(u), sw = Side(w);
                            if (su >= 0) q[m++] = u;
                            if ((su > 0 && sw < 0) || (su < 0 && sw > 0)) q[m++] = u + (w - u) * (su / (su - sw));
                        }
                        (p, q) = (q, p);
                        n = m;
                    }
                    if (n > 2) sum += PolygonArea(p, n);
                }
            }
            return sum;
        }

        /// <summary>
        /// Seam comparison after the fact (oracle, tests), when the meshes before the cut are no longer known: strictly equal, or a pair that a committed cut accepted as a one-sided wall and
        /// whose smaller face still lies in the larger one. Reads the set of committed cuts only; no cut-time decision reads it.
        /// </summary>
        public bool SeamsAgreePostHoc(DMesh3 a, DMesh3 b, bool xAxis, double v, int seg, out string detail)
        {
            if (SeamsAgreeStrict(a, b, xAxis, v, out detail)) return true;
            bool known; lock (_wallPairs) known = _wallPairs.Contains((xAxis, v, seg));
            if (!known) return false;
            var (va, aa) = SeamFace(a, xAxis, v);
            var (vb, ab) = SeamFace(b, xAxis, v);
            var sa = new HashSet<(double, double)>(va); var sb = new HashSet<(double, double)>(vb);
            return (va.All(sb.Contains) && ab > aa) || (vb.All(sa.Contains) && aa > ab);
        }

        /// <summary> area (m2) of the cutter's two radial faces that lie in the plane (x = v for xAxis, else y = v), for along-plane coordinates in [t0, t1], over the ground now (before the cut) </summary>
        double CutterPlaneFaceArea(DigCutRecord c, bool xAxis, double v, double t0, double t1, Func<double, double, float> height)
        {
            const double tol = 1e-9;
            double floor = c.FloorZ, top = floor + c.Window, area = 0;
            double planeOff = xAxis ? c.Px - v : c.Py - v;
            if (Math.Abs(planeOff) > tol) return 0;
            foreach (double th in new[] { c.Axis - c.Lo, c.Axis + c.Hi }) {
                double across = xAxis ? Math.Cos(th) : Math.Sin(th);   // component of the edge direction normal to the plane: 0 means the face lies in it
                if (Math.Abs(across) > 1e-9) continue;
                double along = xAxis ? Math.Sin(th) : Math.Cos(th);
                for (double r = Math.Max(c.RIn, 0.0); r < c.ROut + 200.0; r += 0.002) {
                    double t = (xAxis ? c.Py : c.Px) + r * along;
                    if (t < t0 || t > t1) continue;
                    double allowed = r <= c.ROut ? floor : floor + (r - c.ROut) * c.TanBatter;
                    double h = height(c.Px + r * Math.Cos(th), c.Py + r * Math.Sin(th));
                    double d = Math.Min(top, h) - allowed;
                    if (d > 0) area += d * 0.002;
                }
            }
            return area;
        }

        static double NearestSeamVertex((double u, double z) q, List<(double, double)> side)
        {
            double d = double.PositiveInfinity;
            foreach (var (u, z) in side) d = Math.Min(d, Math.Sqrt((u - q.u) * (u - q.u) + (z - q.z) * (z - q.z)));
            return d;
        }

        internal static bool SeamsAgreeStrict(DMesh3 a, DMesh3 b, bool xAxis, double v, out string detail)
        {
            var (va, aa) = SeamFace(a, xAxis, v);
            var (vb, ab) = SeamFace(b, xAxis, v);
            detail = "";
            if (Math.Abs(aa - ab) > 1e-9 * Math.Max(1.0, Math.Max(aa, ab))) detail = $"seam area {0.5 * aa} vs {0.5 * ab} m2";
            var sb = new HashSet<(double, double)>(vb);
            foreach (var q in va) if (!sb.Contains(q)) { detail += $" a vertex only on the first side, {NearestSeamVertex(q, vb):G3} m from the nearest of the other"; break; }
            var sa = new HashSet<(double, double)>(va);
            foreach (var q in vb) if (!sa.Contains(q)) { detail += $" a vertex only on the second side, {NearestSeamVertex(q, va):G3} m from the nearest of the other"; break; }
            detail = detail.Trim();
            return detail.Length == 0;
        }

        /// <summary> seam vertices closer than this (m, in both in-plane coordinates, union of both sides) are one vertex: far below any feature of the terrain or
        /// the cutter (the 1 m grid, the cutter's 2 deg facets) and inside the rounding repair's own drift (millimetres); far above the rounding of one exact
        /// point (~1e-13 m). Hambach showed twins 1e-13 m (order swapped by rounding) and clusters up to 3e-7 m (a cutter floor meeting an old floor at a seam) </summary>
        public const double SeamTwinDistance = 1e-6;

        /// <summary> seam vertices whose in-plane u (y on an x seam, x on a y seam) differs by less than this (m) are put on one vertical line: the rounding of
        /// points of one exact line is a few ulps (~1e-12 m here); distinct lines of the terrain and the cutter are millimetres apart or more </summary>
        public const double SeamLineSnap = 1e-9;

        /// <summary> true for a point on one of the four seam planes of chunk (cx, cy) </summary>
        Func<Vector3d, bool> SeamTest(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            double px0 = x0 + 0.5, px1 = x1 + 0.5, py0 = y0 + 0.5, py1 = y1 + 0.5;
            return q => q.x == px0 || q.x == px1 || q.y == py0 || q.y == py1;
        }

        /// <summary> the four seam planes of chunk (cx, cy) </summary>
        (bool xAxis, double v)[] SeamPlanes(int cx, int cy)
        {
            Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
            return new[] { (true, x0 + 0.5), (true, x1 + 0.5), (false, y0 + 0.5), (false, y1 + 0.5) };
        }

        /// <summary> the repair may flip an exactly zero-area seam triangle and merge coincident twin vertices with their zero-volume fold (#2904, opt-in options of MeshRoundingRepair); G3_DIG_NODEGREPAIR switches it off for an A/B run </summary>
        static readonly bool DegenerateSeamRepair = Environment.GetEnvironmentVariable("G3_DIG_NODEGREPAIR") == null;

        /// <summary> the repair's result may add at most <see cref="OverhangToleranceM2"/> of overhang in either stage; G3_DIG_NOFOLDGUARD switches the test off for an A/B run </summary>
        // (the repair refuses single edits that fold the surface, #2904: G3_DIG_NOFOLDREJECT=1 switches it off for an A/B run)
        static readonly bool FoldReject = Environment.GetEnvironmentVariable("G3_DIG_NOFOLDREJECT") == null;
        static readonly bool StageFoldGuard = Environment.GetEnvironmentVariable("G3_DIG_NOFOLDGUARD") == null;

        /// <summary>
        /// The rounding repair of a chunk result with its seam vertices fixed (two stages: seam edges locked, kept only if no seam face changed; else every edge at a seam vertex locked), then the clean check. Returns "" if clean, else why:
        /// clean = closed, no bowties, consistently oriented, no inside-out shells, and no crossing left by the rounding (the repair's exact check; touching at
        /// shared positions, which the exact result has where the cutter grazes the ground, is no crossing). Slivers the fixed seam vertices keep (area below
        /// 1e-12 of the squared diagonal) are exact pieces of the solid: counted in <paramref name="tiny"/>, not defects.
        /// </summary>
        internal static string RepairAndCheck(DMesh3 res, Func<Vector3d, bool> onSeam, (bool xAxis, double v)[] planes, double zBottom, out double repairMs, out long edits, out long crossings, out bool tiny)
        {
            // (G3_DIG_SHADOW: the same input once more with the opposite setting of the degenerate seam repair, to count paired differences; the result of the shadow is dropped)
            if (Environment.GetEnvironmentVariable("G3_DIG_SHADOW") != null) {
                var copy = new DMesh3(res, false, MeshComponents.None);
                string other = RepairAndCheckCore(copy, onSeam, planes, zBottom, !DegenerateSeamRepair, out _, out _, out _, out _);
                string main = RepairAndCheckCore(res, onSeam, planes, zBottom, DegenerateSeamRepair, out repairMs, out edits, out crossings, out tiny);
                if ((other.Length == 0) != (main.Length == 0))
                    Console.WriteLine($"SHADOW differs: options {(DegenerateSeamRepair ? "on" : "off")} '{main}' vs {(DegenerateSeamRepair ? "off" : "on")} '{other}'");
                return main;
            }
            return RepairAndCheckCore(res, onSeam, planes, zBottom, DegenerateSeamRepair, out repairMs, out edits, out crossings, out tiny);
        }

        static string RepairAndCheckCore(DMesh3 res, Func<Vector3d, bool> onSeam, (bool xAxis, double v)[] planes, double zBottom, bool degenerate, out double repairMs, out long edits, out long crossings, out bool tiny)
        {
            var t0 = Stopwatch.StartNew();
            SnapNearSeam(res, onSeam);
            bool OnSeam(int v) => onSeam(res.GetVertex(v));
            // stage 1: only the seam's own edges locked, so a sliver next to the seam can still be collapsed onto a seam vertex; accepted only if the result is
            // clean and every seam face kept its vertices and area (then the neighbour's seam still matches). Else stage 2 on the untouched copy: every edge
            // at a seam vertex locked (no seam change possible, but some near-seam crossings stay)
            var before = new DMesh3(res, false, MeshComponents.None);
            double foldBefore = OverhangArea(res, zBottom);
            var faces = new (List<(double, double)> verts, double area2)[planes.Length];
            for (int i = 0; i < planes.Length; i++) faces[i] = SeamFace(res, planes[i].xAxis, planes[i].v);
            var repair = new MeshRoundingRepair(res) {
                SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                FixedVertexF = OnSeam,
                LockedEdgeF = (a, b) => OnSeam(a) && OnSeam(b),
                AllowZeroAreaLockedFlips = degenerate, AllowZeroVolumePocketRemoval = degenerate, RejectFoldingEdits = FoldReject
            };
            repair.Apply();
            // (and no fold above the overhang tolerance: a downward sliver of 2.4e-4 m2 the freer stage made was an overhang column in the world; Hambach,
            // cut 38831 of the 480 h replay)
            bool keep = repair.RemainingIntersections == 0 && !repair.ScaleNotFinite && !repair.OutsideRange && OverhangArea(res, zBottom) <= foldBefore + OverhangToleranceM2
                && (MeshRobustRepair.FindDefects(res, false) & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None;   // (else stage 2 gets its chance)
            for (int i = 0; keep && i < planes.Length; i++) {
                var f = SeamFace(res, planes[i].xAxis, planes[i].v);
                keep = f.area2 == faces[i].area2 || Math.Abs(f.area2 - faces[i].area2) <= 1e-12 * Math.Max(1.0, faces[i].area2);
                if (keep) keep = f.verts.Count == faces[i].verts.Count && f.verts.SequenceEqual(faces[i].verts);
            }
            MeshRoundingRepair StrictStage2() => new MeshRoundingRepair(res) {
                SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                FixedVertexF = OnSeam,
                LockedEdgeF = (a, b) => OnSeam(a) || OnSeam(b),
                RejectFoldingEdits = FoldReject
            };
            if (!keep) {
                res.Copy(before, false, false, false);
                repair = new MeshRoundingRepair(res) {
                    SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                    FixedVertexF = OnSeam,
                    LockedEdgeF = (a, b) => OnSeam(a) || OnSeam(b),
                    AllowZeroAreaLockedFlips = degenerate, AllowZeroVolumePocketRemoval = degenerate, RejectFoldingEdits = FoldReject
                };
                repair.Apply();
                // (the options can drop a seam vertex that only the fold used, which the neighbour chunk keeps: then the plain stage 2, no seam change possible)
                if (degenerate) {
                    bool SameFaces() {
                        for (int i = 0; i < planes.Length; i++) {
                            var f = SeamFace(res, planes[i].xAxis, planes[i].v);
                            if (f.area2 != faces[i].area2 && !(Math.Abs(f.area2 - faces[i].area2) <= 1e-12 * Math.Max(1.0, faces[i].area2))) return false;
                            if (!f.verts.SequenceEqual(faces[i].verts)) return false;
                        }
                        return true;
                    }
                    bool same = SameFaces();
                    // the dropped vertices are put back on the seam edge they lie on, as UnifySeams does, and the result is judged again (#2904, the crossing at hour 68 of the 78 h record)
                    if (!same && repair.RemainingIntersections == 0 && RestoreSeamVertices(res, planes, faces) > 0 && SameFaces()) {
                        var again = StrictStage2();
                        again.Apply();
                        same = again.RemainingIntersections == 0 && SameFaces();
                    }
                    if (!same) {
                        res.Copy(before, false, false, false);
                        repair = StrictStage2();
                        repair.Apply();
                    }
                }
            }
            if (repair.RemainingIntersections > 0 && Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null) {
                Vector3d at = repair.RemainingDefectAt;
                // (numbers about the repair's input, no geometry: exactly-zero-area triangles in doubles and how many have all three corners on the seam, the
                // hypothesis of #2904; the seam vertex count; the counters of the last stage)
                int zero = 0, zeroSeam = 0, seamVerts = 0; double minArea = double.MaxValue;
                foreach (int v in before.VertexIndices()) if (onSeam(before.GetVertex(v))) ++seamVerts;
                foreach (int t in before.TriangleIndices()) {
                    double a = before.GetTriArea(t);
                    if (a == 0) { ++zero; Index3i f = before.GetTriangle(t); if (onSeam(before.GetVertex(f.a)) && onSeam(before.GetVertex(f.b)) && onSeam(before.GetVertex(f.c))) ++zeroSeam; }
                    else if (a < minArea) minArea = a;
                }
                // which triangles still intersect (exact test on the repaired mesh, so touches it counts are in the number too; a degenerate triangle is in no pair):
                // how many pairs have one with all three corners on the seam, and how many degenerate triangles share a vertex with a triangle of a pair
                var left = MeshRepairMetrics.SelfIntersectionPairs(res);
                int pairsSeam = 0, degenerate3 = 0, degenerateAtPair = 0;
                var pairVertices = new HashSet<int>();
                bool AllSeam(int t) { Index3i f = res.GetTriangle(t); return onSeam(res.GetVertex(f.a)) && onSeam(res.GetVertex(f.b)) && onSeam(res.GetVertex(f.c)); }
                foreach (Index2i pair in left) {
                    foreach (int t in new[] { pair.a, pair.b }) { Index3i f = res.GetTriangle(t); pairVertices.Add(f.a); pairVertices.Add(f.b); pairVertices.Add(f.c); }
                    if (AllSeam(pair.a) || AllSeam(pair.b)) ++pairsSeam;
                }
                foreach (int t in res.TriangleIndices()) {
                    Index3i f = res.GetTriangle(t);
                    var T = new Triangle3d(res.GetVertex(f.a), res.GetVertex(f.b), res.GetVertex(f.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref T) == false) continue;
                    ++degenerate3;
                    if (pairVertices.Contains(f.a) || pairVertices.Contains(f.b) || pairVertices.Contains(f.c)) ++degenerateAtPair;
                }
                Console.WriteLine($"crossing left pairs: {left.Count} intersecting, {pairsSeam} with an all-seam triangle; {degenerate3} degenerate triangles left, {degenerateAtPair} of them at a vertex of such a pair");
                // (where: distances only, no coordinates; the log and the artifact of a run hold no geometry)
                double toPlane = double.MaxValue, toVertex = double.MaxValue;
                foreach (var (xAxis, v) in planes) toPlane = Math.Min(toPlane, Math.Abs((xAxis ? at.x : at.y) - v));
                foreach (int v in before.VertexIndices()) if (onSeam(before.GetVertex(v))) toVertex = Math.Min(toVertex, before.GetVertex(v).Distance(at));
                Console.WriteLine($"crossing left {toPlane:G3} m from a seam plane, {toVertex:G3} m from a seam vertex, drift {repair.MaxDrift:G3}; input {before.TriangleCount} triangles, {zero} with exactly zero area ({zeroSeam} of them with all 3 corners on the seam), {seamVerts} seam vertices, smallest nonzero area {minArea:G3}; initial {repair.InitialIntersections}, remaining {repair.RemainingIntersections}, stage-1 kept {keep}, degenerate options {degenerate}");
            }
            // (stage 2 has no fold test of its own, stage 1 accepts at most foldBefore + the tolerance: the same limit for the result of either stage; #2904, 21 of 137
            // fold-adding chunk repairs of a 120 h run were stage 2 and up to 2.4e-3 m2)
            bool foldAdded = StageFoldGuard && OverhangArea(res, zBottom) > foldBefore + OverhangToleranceM2;
            repairMs = t0.Elapsed.TotalMilliseconds;
            edits = repair.Collapses + repair.Flips + repair.Moves + repair.Zips;
            crossings = repair.InitialIntersections;
            var defects = MeshRobustRepair.FindDefects(res, false);
            tiny = repair.RemainingDegenerate > 0;
            defects &= ~MeshRobustRepair.Defects.DegenerateTriangles;
            return defects != MeshRobustRepair.Defects.None ? MeshRobustRepair.DescribeDefects(defects)
                : foldAdded ? "the repair folded the surface above the overhang tolerance"
                : repair.RemainingIntersections > 0 ? $"{repair.RemainingIntersections} crossing pairs after the rounding"
                : repair.ScaleNotFinite || repair.OutsideRange ? "coordinates out of range" : "";
        }

        /// <summary> puts the vertices back that the walls of <paramref name="faces"/> have and the walls of <paramref name="m"/> lack: a split of the wall edge that holds them (<see cref="SplitSeamEdgesAt"/>, within <see cref="SeamTwinDistance"/>). Returns the splits. </summary>
        internal static int RestoreSeamVertices(DMesh3 m, (bool xAxis, double v)[] planes, (List<(double, double)> verts, double area2)[] faces)
        {
            int n = 0;
            for (int i = 0; i < planes.Length; i++) {
                var have = new HashSet<(double, double)>(SeamFace(m, planes[i].xAxis, planes[i].v).verts);
                var lost = faces[i].verts.FindAll(q => !have.Contains(q));
                if (lost.Count > 0) n += SplitSeamEdgesAt(m, planes[i].xAxis, planes[i].v, lost);
            }
            return n;
        }

        /// <summary> a vertex off the seam closer than this (m) to a seam vertex is put on it before the repair (well inside the repair's own drift, millimetres) </summary>
        public const double NearSeamSnap = 1e-6;

        /// <summary>
        /// Puts every vertex that is not on a seam plane but within <see cref="NearSeamSnap"/> of a seam vertex at that seam vertex's position (seen on Hambach:
        /// a vertex 2e-7 m off the seam next to a seam vertex, a crossing the repair could not remove with the seam fixed and the edges there locked). The
        /// seam's vertex positions do not change (the moved vertex lands on one of them; triangles it makes on the seam have zero area), so the seam stays
        /// identical to the neighbour's. Returns the vertices moved.
        /// </summary>
        internal static int SnapNearSeam(DMesh3 m, Func<Vector3d, bool> onSeam)
        {
            var seam = new List<Vector3d>();
            var near = new List<int>();
            foreach (int v in m.VertexIndices()) { Vector3d q = m.GetVertex(v); if (onSeam(q)) seam.Add(q); }
            if (seam.Count == 0) return 0;
            seam.Sort((a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y != b.y ? a.y.CompareTo(b.y) : a.z.CompareTo(b.z));
            int moved = 0;
            foreach (int v in m.VertexIndices()) {
                Vector3d q = m.GetVertex(v);
                if (onSeam(q)) continue;
                // seam vertices with x within the snap distance (binary search on the sorted x), nearest of them within the distance in 3D
                int lo = 0, hi = seam.Count;
                while (lo < hi) { int mid = (lo + hi) / 2; if (seam[mid].x < q.x - NearSeamSnap) lo = mid + 1; else hi = mid; }
                double best = NearSeamSnap; int bi = -1;
                for (int k = lo; k < seam.Count && seam[k].x <= q.x + NearSeamSnap; ++k) {
                    double d = seam[k].Distance(q);
                    if (d < best) { best = d; bi = k; }
                }
                if (bi < 0) continue;
                m.SetVertex(v, seam[bi]);
                ++moved;
            }
            MergeCoincidentSeamVertices(m, onSeam);
            return moved;
        }

        /// <summary> a closed component of at most this volume (m3) holds no material (a flat shell: rounding noise about a local origin is ~1e-20 m3) </summary>
        public const double EmptyShellM3 = 1e-12;

        /// <summary> largest extent (m, bounding box diagonal) of an empty shell <see cref="DropEmptyShells"/> removes (seen on Hambach: 0.08 m) </summary>
        public const double EmptyShellMaxExtentM = 1.0;

        /// <summary>
        /// Removes the closed components of a chunk's Boolean result that hold no material: a separate shell of volume at most <see cref="EmptyShellM3"/> in
        /// absolute value (summed about a local origin), at most <see cref="EmptyShellMaxExtentM"/> across, with no face on a seam plane, that touches the rest
        /// of the solid (one of its vertices sits at the position of a vertex of another component). Seen on Hambach, cut 24611 of the 480 h replay: where the
        /// cutter grazes the ground next to a seam the exact result has a separate 6-triangle sliver of 2.7e-20 m3 touching the solid at two vertices, flat once
        /// rounded; at world coordinates its volume, -6e-9 m3 of cancellation noise, made the defect check call it inside-out. Removing it changes the solid by
        /// that volume only. Anything else (a void or chip with volume, a shell that touches nothing, a large flat sheet) is left for the defect check, which
        /// falls the cut back. The thresholds are absolute metres (no 2^k frame invariance by design: the demo works in one frame). Returns the shells removed.
        /// </summary>
        internal static int DropEmptyShells(DMesh3 m, Func<Vector3d, bool> onSeam)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            if (comps.Count < 2) return 0;
            var compOf = new Dictionary<int, int>();   // vertex -> component
            for (int ci = 0; ci < comps.Count; ++ci)
                foreach (int t in comps.Components[ci].Indices) { Index3i tv = m.GetTriangle(t); compOf[tv.a] = ci; compOf[tv.b] = ci; compOf[tv.c] = ci; }
            var byPos = new Dictionary<Vector3d, List<int>>();
            foreach (var kv in compOf) {
                Vector3d q = m.GetVertex(kv.Key);
                if (!byPos.TryGetValue(q, out var l)) byPos[q] = l = new List<int>();
                if (!l.Contains(kv.Value)) l.Add(kv.Value);
            }
            var drop = new List<int>();
            int n = 0;
            for (int ci = 0; ci < comps.Count; ++ci) {
                var c = comps.Components[ci];
                var tris = new HashSet<int>(c.Indices);
                bool closed = true, seamFace = false, touches = false;
                double vol = 0;
                var box = AxisAlignedBox3d.Empty;
                Vector3d o = m.GetVertex(m.GetTriangle(c.Indices[0]).a);   // (volume about a local origin: at world coordinates the terms cancel to noise)
                foreach (int t in c.Indices) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), d = m.GetVertex(tv.c);
                    vol += (a - o).Dot((b - o).Cross(d - o)) / 6.0;
                    box.Contain(a); box.Contain(b); box.Contain(d);
                    if (onSeam(a) && onSeam(b) && onSeam(d)) seamFace = true;
                    foreach (Vector3d q in new[] { a, b, d }) if (byPos[q].Count > 1) touches = true;
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        Index2i et = m.GetEdgeT(te[k]);
                        if (et.b == DMesh3.InvalidID || !tris.Contains(et.a) || !tris.Contains(et.b)) closed = false;
                    }
                }
                if (!closed || seamFace || !touches || Math.Abs(vol) > EmptyShellM3 || box.DiagonalLength > EmptyShellMaxExtentM) continue;
                drop.AddRange(c.Indices);
                ++n;
            }
            if (n > 0) MeshEditor.RemoveTriangles(m, drop, true);
            return n;
        }

        /// <summary>
        /// Collapses every edge whose two ends lie on a seam plane at the same position (a vertex snapped onto a seam vertex next to it; Hambach, cut 8677 of
        /// the 480 h replay: the two coincident edges at it were a crossing the repair could not touch, the seam vertices being fixed). The seam keeps its
        /// positions and its area (only zero-area triangles go), so it stays identical to the neighbour's. An edge the mesh cannot collapse stays.
        /// Returns the collapses.
        /// </summary>
        internal static int MergeCoincidentSeamVertices(DMesh3 m, Func<Vector3d, bool> onSeam)
        {
            int n = 0;
            for (bool again = true; again;) {
                again = false;
                foreach (int eid in m.EdgeIndices()) {
                    Index2i ev = m.GetEdgeV(eid);
                    Vector3d a = m.GetVertex(ev.a);
                    if (a != m.GetVertex(ev.b) || !onSeam(a)) continue;
                    int keep = Math.Min(ev.a, ev.b), remove = Math.Max(ev.a, ev.b);
                    if (m.CollapseEdge(keep, remove, out _) == MeshResult.Ok) { ++n; again = true; break; }
                }
            }
            return n;
        }

        /// <summary>
        /// Makes the seams of the changed chunks identical vertex for vertex, before the repair (see TryCut, step 2): per seam plane, the vertices of both sides
        /// (without the corner lines) closer than <see cref="SeamTwinDistance"/> are snapped to the smallest of their cluster (same rule, same result on both
        /// sides); then a vertex one side has and the other lacks is added to the other by splitting the seam edge that holds it exactly (no geometry changes).
        /// An unchanged chunk of the cut that is edited is copied and marked changed; a neighbour outside the cut is copied into <paramref name="extra"/>.
        /// Returns the splits; <paramref name="snaps"/> counts the snapped vertices per chunk.
        /// </summary>
        int UnifySeams(List<(int cx, int cy)> work, Chunk[] chunks, DMesh3[] results, bool[] changed, Dictionary<long, DMesh3> extra, int[] snaps, Func<int, int, Chunk> getChunk = null)
        {
            getChunk ??= Get;
            var idx = new Dictionary<long, int>();
            for (int i = 0; i < work.Count; ++i) idx[Key(work[i].cx, work[i].cy)] = i;
            int maxCx = (MaxSampleX - 1) / ChunkCells, maxCy = (MaxSampleY - 1) / ChunkCells;
            int splits = 0;
            var seen = new HashSet<(long, long)>();
            for (int i = 0; i < work.Count; ++i) {
                if (!changed[i]) continue;
                var (cx, cy) = work[i];
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                foreach (var (bx, by, xAxis, v) in new[] { (cx + 1, cy, true, x1 + 0.5), (cx - 1, cy, true, x0 + 0.5), (cx, cy + 1, false, y1 + 0.5), (cx, cy - 1, false, y0 + 0.5) }) {
                    if (bx < 0 || by < 0 || bx > maxCx || by > maxCy) continue;
                    long ka = Key(cx, cy), kb = Key(bx, by);
                    if (!seen.Add(ka < kb ? (ka, kb) : (kb, ka))) continue;
                    Range(bx, by, out int bx0, out int bx1, out int by0, out int by1);
                    // the other side, editable: a result of this cut (copied and marked changed if the cut left it alone) or a neighbour outside it (copied once)
                    DMesh3 Other()
                    {
                        if (idx.TryGetValue(kb, out int j)) {
                            if (!changed[j]) { results[j] = new DMesh3(results[j]); changed[j] = true; }
                            return results[j];
                        }
                        if (!extra.TryGetValue(kb, out var copy)) { copy = new DMesh3(getChunk(bx, by).Mesh); extra[kb] = copy; }
                        return copy;
                    }
                    DMesh3 other = idx.TryGetValue(kb, out int jj) ? results[jj] : extra.TryGetValue(kb, out var ex) ? ex : getChunk(bx, by).Mesh;
                    // corner lines of each side (a snap there could leave the other plane): left alone
                    double ca0 = xAxis ? y0 + 0.5 : x0 + 0.5, ca1 = xAxis ? y1 + 0.5 : x1 + 0.5, cb0 = xAxis ? by0 + 0.5 : bx0 + 0.5, cb1 = xAxis ? by1 + 0.5 : bx1 + 0.5;
                    // (a vertex on a corner line takes part as a fixed target: a point the cutter makes 1e-10 m from a corner vertex in one chunk only is
                    // snapped onto it; Hambach, cut 29810 of the 480 h replay)
                    var pts = new List<(double u, double z, int side, int vid)>();
                    var fixedPt = new HashSet<(int side, int vid)>();
                    foreach (var (m, side) in new[] { (results[i], 0), (other, 1) })
                        foreach (int vid in m.VertexIndices()) {
                            Vector3d q = m.GetVertex(vid);
                            if ((xAxis ? q.x : q.y) != v) continue;
                            double u = xAxis ? q.y : q.x;
                            if (u == ca0 || u == ca1 || u == cb0 || u == cb1) fixedPt.Add((side, vid));
                            pts.Add((u, q.z, side, vid));
                        }
                    pts.Sort((a, b) => a.u != b.u ? a.u.CompareTo(b.u) : a.z != b.z ? a.z.CompareTo(b.z) : a.side != b.side ? a.side.CompareTo(b.side) : a.vid.CompareTo(b.vid));
                    // clusters: union of pairs closer than the twin distance in both coordinates; representative = the smallest (first in sort order)
                    var parent = new int[pts.Count];
                    for (int a = 0; a < pts.Count; ++a) parent[a] = a;
                    int Find(int a) { while (parent[a] != a) a = parent[a] = parent[parent[a]]; return a; }
                    for (int a = 0; a < pts.Count; ++a)
                        for (int b = a + 1; b < pts.Count && pts[b].u - pts[a].u < SeamTwinDistance; ++b)
                            if (Math.Abs(pts[b].z - pts[a].z) < SeamTwinDistance) { int ra = Find(a), rb = Find(b); if (ra != rb) parent[Math.Max(ra, rb)] = Math.Min(ra, rb); }
                    var fixedOf = new Dictionary<int, int>();   // cluster root -> its first corner-line member
                    for (int a = 0; a < pts.Count; ++a)
                        if (fixedPt.Contains((pts[a].side, pts[a].vid)) && !fixedOf.ContainsKey(Find(a))) fixedOf[Find(a)] = a;
                    DMesh3 otherEd = null;
                    for (int a = 0; a < pts.Count; ++a) {
                        if (fixedPt.Contains((pts[a].side, pts[a].vid))) continue;   // corner-line vertices never move (they are on the other plane too)
                        int r = Find(a);
                        if (fixedOf.TryGetValue(r, out int fr)) r = fr;
                        if (pts[r].u == pts[a].u && pts[r].z == pts[a].z) continue;
                        if (Math.Abs(pts[r].u - pts[a].u) > 4 * SeamTwinDistance || Math.Abs(pts[r].z - pts[a].z) > 4 * SeamTwinDistance) continue;   // a long chain: not snapped (the seam check rejects what still differs)
                        var target = xAxis ? new Vector3d(v, pts[r].u, pts[r].z) : new Vector3d(pts[r].u, v, pts[r].z);
                        if (pts[a].side == 0) { results[i].SetVertex(pts[a].vid, target); ++snaps[i]; }
                        else { otherEd ??= Other(); otherEd.SetVertex(pts[a].vid, target); if (idx.TryGetValue(kb, out int j2)) ++snaps[j2]; }
                    }
                    if (otherEd != null) other = otherEd;
                    // lines: points of one exact vertical line on the seam plane (a vertical cutter face or an older cut through it) round to u values a few ulps
                    // apart, which zigzags the line and folds the sliver next to it (Hambach, cut 8677 of the 480 h replay: 3 ulps). u values closer than
                    // SeamLineSnap (chained, at most 4 times that in all) take one value on both sides: the most frequent, then the smallest (so an exact
                    // sample column keeps its value)
                    var us = new List<(double u, int side, int vid)>();
                    foreach (var (m, side) in new[] { (results[i], 0), (other, 1) })
                        foreach (int vid in m.VertexIndices()) {
                            Vector3d q = m.GetVertex(vid);
                            if ((xAxis ? q.x : q.y) != v) continue;
                            double u = xAxis ? q.y : q.x;
                            if (u == ca0 || u == ca1 || u == cb0 || u == cb1) continue;
                            us.Add((u, side, vid));
                        }
                    us.Sort((a, b) => a.u != b.u ? a.u.CompareTo(b.u) : a.side != b.side ? a.side.CompareTo(b.side) : a.vid.CompareTo(b.vid));
                    for (int a = 0; a < us.Count;) {
                        int b = a + 1;
                        while (b < us.Count && us[b].u - us[b - 1].u < SeamLineSnap && us[b].u - us[a].u < 4 * SeamLineSnap) ++b;
                        if (us[b - 1].u != us[a].u) {
                            double best = us[a].u; int bestN = 0;
                            for (int c = a; c < b;) {
                                int d = c; while (d < b && us[d].u == us[c].u) ++d;
                                if (d - c > bestN) { bestN = d - c; best = us[c].u; }
                                c = d;
                            }
                            for (int c = a; c < b; ++c) {
                                if (us[c].u == best) continue;
                                DMesh3 m = us[c].side == 0 ? results[i] : (otherEd ??= Other());
                                Vector3d q = m.GetVertex(us[c].vid);
                                m.SetVertex(us[c].vid, xAxis ? new Vector3d(q.x, best, q.z) : new Vector3d(best, q.y, q.z));
                                if (us[c].side == 0) ++snaps[i]; else if (idx.TryGetValue(kb, out int j3)) ++snaps[j3];
                            }
                        }
                        a = b;
                    }
                    if (otherEd != null) other = otherEd;
                    // vertices one side lacks: an exact split of the seam edge that holds them
                    var sa = new HashSet<(double, double)>(SeamFace(results[i], xAxis, v).verts);
                    var sb = new HashSet<(double, double)>(SeamFace(other, xAxis, v).verts);
                    var missingInOther = new List<(double, double)>(); foreach (var q in sa) if (!sb.Contains(q)) missingInOther.Add(q);
                    var missingInMine = new List<(double, double)>(); foreach (var q in sb) if (!sa.Contains(q)) missingInMine.Add(q);
                    if (missingInMine.Count > 0) splits += SplitSeamEdgesAt(results[i], xAxis, v, missingInMine);
                    if (missingInOther.Count > 0) splits += SplitSeamEdgesAt(Other(), xAxis, v, missingInOther);
                }
            }
            return splits;
        }

        /// <summary> splits, for each in-plane point (u = y on an x seam or x on a y seam, z), an edge on the seam plane that holds it exactly (strictly inside) </summary>
        internal static int SplitSeamEdgesAt(DMesh3 m, bool xAxis, double v, List<(double u, double z)> pts)
        {
            int n = 0;
            foreach (var (u, z) in pts) {
                var p = new Vector2d(u, z);
                int found = -1, near = -1;
                double nearD = SeamTwinDistance;
                foreach (int e in m.EdgeIndices()) {
                    Index2i ev = m.GetEdgeV(e);
                    Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b);
                    if ((xAxis ? a.x : a.y) != v || (xAxis ? b.x : b.y) != v) continue;
                    var a2 = new Vector2d(xAxis ? a.y : a.x, a.z); var b2 = new Vector2d(xAxis ? b.y : b.x, b.z);
                    if (a2 == p || b2 == p) { found = -2; break; }   // already a vertex (of a triangle not on the seam): nothing to split
                    // a point a hair off the edge: the exact point was on it in both chunks, but the side that made it rounded it (Hambach, cut 23455 of
                    // the 480 h replay: the cutter top crossing an old batter edge on the seam, 1 of the 2 chunks made the vertex). Nearest edge within the
                    // twin distance, the point well inside it
                    Vector2d ab = b2 - a2; double len2 = ab.LengthSquared;
                    double t = len2 > 0 ? (p - a2).Dot(ab) / len2 : -1;
                    if (t > 0 && t < 1 && p.Distance(a2) > SeamTwinDistance && p.Distance(b2) > SeamTwinDistance) {
                        double dist = Math.Abs(ab.x * (p.y - a2.y) - ab.y * (p.x - a2.x)) / Math.Sqrt(len2);
                        if (dist < nearD) { nearD = dist; near = e; }
                    }
                    if ((p.x - a2.x) * (p.x - b2.x) > 0 || (p.y - a2.y) * (p.y - b2.y) > 0) continue;
                    if (ExactPredicates.Orient2d(a2, b2, p) != 0) continue;
                    found = e; break;
                }
                if (found == -1) found = near;
                if (found < 0) continue;
                if (m.SplitEdge(found, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) continue;
                m.SetVertex(info.vNew, xAxis ? new Vector3d(v, u, z) : new Vector3d(u, v, z));
                ++n;
            }
            return n;
        }

        /// <summary>
        /// counts the seam planes of the changed chunks where <see cref="SeamsAgree"/> fails: against the other chunks of this cut (their results) and against the
        /// neighbours the cut left alone (their current solid, built from the grid if it was never built): a cutter that changed one side of a seam must have
        /// changed the other side the same way
        /// </summary>
        int CountSeamMismatches(List<(int cx, int cy)> work, DMesh3[] results, bool[] changed, Dictionary<long, DMesh3> extra, Func<int, int, Chunk> getChunk = null, DigCutRecord rec = null, List<(bool, double, int)> accepted = null, Func<double, double, float> height = null)
        {
            getChunk ??= Get;
            var idx = new Dictionary<long, int>();
            for (int i = 0; i < work.Count; ++i) idx[Key(work[i].cx, work[i].cy)] = i;
            bool dbg = Environment.GetEnvironmentVariable("G3_DIG_DEBUG") != null;
            int maxCx = (MaxSampleX - 1) / ChunkCells, maxCy = (MaxSampleY - 1) / ChunkCells;
            int bad = 0;
            var seen = new HashSet<(long, long)>();
            for (int i = 0; i < work.Count; ++i) {
                if (!changed[i]) continue;
                var (cx, cy) = work[i];
                Range(cx, cy, out int x0, out int x1, out int y0, out int y1);
                foreach (var (bx, by, xAxis, v, mineFirst) in new[] {
                    (cx + 1, cy, true, x1 + 0.5, true), (cx - 1, cy, true, x0 + 0.5, false),
                    (cx, cy + 1, false, y1 + 0.5, true), (cx, cy - 1, false, y0 + 0.5, false) }) {
                    if (bx < 0 || by < 0 || bx > maxCx || by > maxCy) continue;
                    long ka = Key(cx, cy), kb = Key(bx, by);
                    if (!seen.Add(ka < kb ? (ka, kb) : (kb, ka))) continue;
                    DMesh3 other = idx.TryGetValue(kb, out int j) ? results[j] : extra.TryGetValue(kb, out var ex) ? ex : getChunk(bx, by).Mesh;
                    DMesh3 first = mineFirst ? results[i] : other, second = mineFirst ? other : results[i];
                    if (!SeamsAgreeWorld(first, second, mineFirst ? getChunk(cx, cy).Mesh : getChunk(bx, by).Mesh, mineFirst ? getChunk(bx, by).Mesh : getChunk(cx, cy).Mesh, xAxis, v, xAxis ? cy : cx, xAxis ? y0 : x0, xAxis ? y1 : x1, rec, accepted, out string d, height)) { ++bad; if (dbg) Console.WriteLine($"seam {(xAxis ? 'x' : 'y')} chunk ({cx},{cy}) vs ({bx},{by}) {(idx.ContainsKey(kb) ? (changed[idx[kb]] ? "cut" : "in work, unchanged") : extra.ContainsKey(kb) ? "extra" : "untouched")}: {d}"); }
                }
            }
            return bad;
        }

        /// <summary>
        /// Volume the cut envelope takes out of the bilinear terrain: polar midpoint quadrature of max(0, min(top, H) - allowed(r)) over the sector.
        /// </summary>
        public static double AnalyticSweep(DgmTileStore store, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
            => AnalyticSweepCore(store, store.SampleHeight, px, py, axis, lo, hi, rIn, rOut, floorZ, window, tanBatter);

        internal static double AnalyticSweepCore(DgmTileStore store, Func<double, double, float> sampleHeight, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter)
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
                    double h = sampleHeight(px + r * Math.Cos(th), py + r * Math.Sin(th));
                    double d = Math.Min(top, h) - allowed;
                    if (d > 0) sum += d * r * dr * da;
                }
            }
            return sum;
        }
    }
}

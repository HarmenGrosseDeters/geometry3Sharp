using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary> One material of the mine: its own chunked world in its own frame (z measured from <see cref="Z0"/>) </summary>
    public sealed class MineLayer
    {
        public string Name;
        public ChunkedWorld World;
        public double Z0;
        public double Density;          // t per cubic metre
        public double InitialVolume;
        public Func<double, (float r, float g, float b)> Color;
    }

    public sealed class CutParams
    {
        public double Inner = 2, Outer = 6;      // radii of the bucket wheel's sweep around the pivot
        public int HalfWidth = 5;                // half the sweep in 1/64 turns (5 = 28 degrees each side)
        public double Height = 2;                // bench height
        public double Shear = 0;                 // horizontal shift per unit height along the heading: > 0 undercuts (an overhang above the cut)
    }

    public sealed class MineOutcome
    {
        public bool Ok = true;
        public string Status = "ok";
        public long Ms, VerifyMs;
        public Dictionary<string, double> Removed = new Dictionary<string, double>();   // volume per layer, units^3
        public double VerifiedVolume;                                                    // sum of the Intersection volumes of the verified chunks (0 when not verified)
        public double VerifyResidual;                                                    // max |removed - volume(cutter inside the layer)| over the touched chunks; -1 when not verified
        public List<(int layer, int chunk)> Touched = new List<(int, int)>();
        public bool Sound = true;
    }

    /// <summary>
    /// Lignite mine on the dig engine (docs/design/TUNNEL_DIGGER_GAME.md, mining follow-up): an overburden layer above a coal seam, each its own
    /// <see cref="ChunkedWorld"/>; a bucket-wheel cut is one exact solid (an annular sector, extruded and optionally sheared into an overhang) subtracted
    /// from every layer it reaches; the removed volume of every dig is the exact volume change of the touched chunks, checked against the volume of the
    /// cutter inside the chunk (Intersection). Removed overburden goes to the haul; a dump unions a heap into one spoil mesh and consumes haul by its
    /// bank volume (loose volume / swell). 1 unit = 10 m.
    /// </summary>
    public sealed class MineWorld
    {
        public const double UnitMetres = 10, Swell = 1.25, M3PerUnit3 = UnitMetres * UnitMetres * UnitMetres;      // the defaults: 1 unit = 10 m
        public double Metres = UnitMetres;                                  // metres per unit of this mine (a scenario may use another scale)
        public double M3Per => Metres * Metres * Metres;
        public readonly List<MineLayer> Layers = new List<MineLayer>();
        public DMesh3 Spoil;
        public double SizeX, SizeY, TopZ;
        /// <summary> the soundness check of a touched chunk (replaceable for tests) </summary>
        public Func<DMesh3, bool> SoundCheck = GameWorld.IsSound;
        public double Pending;                 // overburden removed and not yet dumped, bank volume (units^3)
        public double DumpedBank;              // bank volume of the overburden that went into the spoil
        public double CoalRemoved, OverburdenRemoved;
        public int Cuts, Dumps, Failed;
        public ulong Chain = 14695981039346656037UL;

        public MineWorld(double sx = 24, double sy = 24, double seamHeight = 2, double coverHeight = 8, double chunk = 4, double unitMetres = UnitMetres)
        {
            Metres = unitMetres;
            SizeX = sx; SizeY = sy; TopZ = seamHeight + coverHeight;
            Layers.Add(new MineLayer {
                Name = "overburden", World = new ChunkedWorld(sx, sy, coverHeight, chunk), Z0 = seamHeight, Density = 1.8,
                Color = z => GameWorld.Stratum(z)
            });
            Layers.Add(new MineLayer {
                Name = "coal", World = new ChunkedWorld(sx, sy, seamHeight, chunk), Z0 = 0, Density = 1.3,
                Color = z => (0.10f, 0.10f, 0.11f)
            });
            foreach (MineLayer l in Layers) l.InitialVolume = l.World.Chunks.Sum(c => Shapes.Volume(c));
        }

        public static int HeadingIndex(Vector3d dir)
        {
            int best = 0; double bd = double.MinValue;
            for (int k = 0; k < 64; ++k) {
                Vector2d c = Shapes.Circle(k / 64.0);
                double d = c.x * dir.x + c.y * dir.y;
                if (d > bd) { bd = d; best = k; }
            }
            return best;
        }

        /// <summary> The bucket-wheel cutter: the annular sector around a pivot placed so that the middle of the sweep is at <paramref name="target"/> </summary>
        public static DMesh3 MakeCutter(Vector3d target, int heading, CutParams p, double zTop)
        {
            Vector2d h = Shapes.Circle(heading / 64.0);
            double rMid = (p.Inner + p.Outer) / 2;
            double px = GameWorld.Snap(target.x) - rMid * h.x, py = GameWorld.Snap(target.y) - rMid * h.y;
            int segs = Math.Max(2, p.HalfWidth);                       // one segment per 1/64 turn of the half sweep
            var poly = new List<Vector2d>();
            for (int i = -segs; i <= segs; ++i) {
                double u = (heading + (double)i * p.HalfWidth / segs) / 64.0;
                Vector2d c = Shapes.Circle(u);
                poly.Add(new Vector2d(px + p.Outer * c.x, py + p.Outer * c.y));
            }
            for (int i = segs; i >= -segs; --i) {
                double u = (heading + (double)i * p.HalfWidth / segs) / 64.0;
                Vector2d c = Shapes.Circle(u);
                poly.Add(new Vector2d(px + p.Inner * c.x, py + p.Inner * c.y));
            }
            double z0 = zTop - p.Height;
            DMesh3 m = ComplexShapes.ExtrudePolygonZ(poly, z0, zTop);
            if (p.Shear != 0)
                Shapes.Transform(m, v => new Vector3d(v.x + p.Shear * (v.z - z0) * h.x, v.y + p.Shear * (v.z - z0) * h.y, v.z));
            return m;
        }

        public Vector3d LastPivot = new Vector3d(6, 16, 8);      // where the machine of the last cut stands (for the picture)
        public int LastHeading;
        public double LastZ = 8;

        /// <summary>
        /// Where the machine of a cut stands: the pivot is the pick point moved back along the heading by the middle radius of the sweep, on the floor of the cutter.
        /// The heading is the nearest 64th turn of <paramref name="dir"/>. <see cref="Cut"/> uses exactly this pose.
        /// </summary>
        public static (Vector3d pivot, int heading, double z, double zTop) PlanStand(Vector3d target, Vector3d dir, CutParams p)
        {
            int heading = HeadingIndex(dir);
            double zTop = Math.Round(target.z * 2) / 2 + 0.5;           // half a unit above the picked point: the cutter never has a face in a layer plane by accident
            Vector2d h = Shapes.Circle(heading / 64.0);
            double rMid = (p.Inner + p.Outer) / 2;
            return (new Vector3d(GameWorld.Snap(target.x) - rMid * h.x, GameWorld.Snap(target.y) - rMid * h.y, zTop - p.Height), heading, zTop - p.Height, zTop);
        }

        /// <summary>
        /// The direction the machine faces for a pick: from where it stands to the pick (it turns towards its work, drives straight at it and stops one sweep radius short),
        /// not along the camera's view; the view direction is used only when the pick is where the machine stands
        /// </summary>
        public Vector3d FaceDirection(Vector3d target, Vector3d viewDir)
        {
            double dx = target.x - LastPivot.x, dy = target.y - LastPivot.y;
            return dx * dx + dy * dy > 1e-6 ? new Vector3d(dx, dy, 0) : viewDir;
        }

        public MineOutcome Cut(Vector3d target, Vector3d dir, CutParams p, bool verify)
        {
            var st = PlanStand(target, dir, p);
            int heading = st.heading;
            double zTop = st.zTop;
            DMesh3 cutter = MakeCutter(target, heading, p, zTop);
            var o = new MineOutcome { VerifyResidual = verify ? 0 : -1 };
            var sw = Stopwatch.StartNew();
            Apply(cutter, verify, o, out double ob, out double coal);
            o.Ms = sw.ElapsedMilliseconds - o.VerifyMs;
            ++Cuts;
            CoalRemoved += coal; OverburdenRemoved += ob; Pending += ob;
            LastPivot = st.pivot;
            LastHeading = heading; LastZ = st.z;
            if (o.Ok && !o.Sound) o.Status = "chunk not closed or not manifold";
            return o;
        }

        /// <summary> subtracts a cutter from every layer it reaches (one Boolean per touched chunk) and returns the removed volume of the overburden and of the coal </summary>
        void Apply(DMesh3 cutter, bool verify, MineOutcome o, out double ob, out double coal)
        {
            ob = 0; coal = 0;
            for (int li = 0; li < Layers.Count; ++li) {
                MineLayer l = Layers[li];
                DMesh3 local = new DMesh3(cutter);
                double z0 = l.Z0;
                Shapes.Transform(local, v => new Vector3d(v.x, v.y, v.z - z0));
                var failures = new List<string>();
                AxisAlignedBox3d cb = local.GetBounds();
                List<int> touched = l.World.Overlapping(cb);
                double removed = 0;
                foreach (int idx in touched) {
                    DMesh3 before = l.World.Chunks[idx];
                    double vb = Shapes.Volume(before);
                    var eb = new ExactMeshBoolean(before, local, ExactMeshBoolean.Operations.Difference);
                    if (!eb.Compute()) { failures.Add($"{l.Name} chunk {idx}: {eb.Status} {eb.Error}"); continue; }
                    l.World.Chunks[idx] = eb.Result;
                    double va = Shapes.Volume(eb.Result);
                    removed += vb - va;
                    o.Touched.Add((li, idx));
                    if (!SoundCheck(eb.Result)) o.Sound = false;
                    foreach (int vid in eb.Result.VertexIndices()) {
                        Vector3d v = eb.Result.GetVertex(vid);
                        for (int a = 0; a < 3; ++a) { Chain ^= (ulong)BitConverter.DoubleToInt64Bits(v[a]); Chain *= 1099511628211UL; }
                    }
                    if (verify) {
                        var sv = Stopwatch.StartNew();
                        var ib = new ExactMeshBoolean(before, local, ExactMeshBoolean.Operations.Intersection);
                        double vi = ib.Compute() ? Shapes.Volume(ib.Result) : double.NaN;
                        o.VerifiedVolume += vi;
                        o.VerifyResidual = Math.Max(o.VerifyResidual, double.IsNaN(vi) ? double.PositiveInfinity : Math.Abs((vb - va) - vi));
                        o.VerifyMs += sv.ElapsedMilliseconds;
                    }
                }
                o.Removed[l.Name] = removed;
                if (l.Name == "coal") coal = removed; else ob = removed;
                if (failures.Count > 0) { o.Ok = false; o.Status = failures[0]; ++Failed; }
            }
        }

        /// <summary>
        /// One bench (Sohle) of an open pit: a rectangle from the floor up to <paramref name="zTop"/>, its walls leaning outwards by <paramref name="batter"/> per unit of height
        /// (an exact dyadic shift of the corners, so the walls stay planar)
        /// </summary>
        public static DMesh3 BenchCutter(double x0, double y0, double x1, double y1, double zFloor, double zTop, double batter)
        {
            var poly = new List<Vector2d> { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) };
            DMesh3 m = ComplexShapes.ExtrudePolygonZ(poly, zFloor, zTop);
            double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
            Shapes.Transform(m, v => new Vector3d(v.x + (v.x > cx ? 1 : -1) * batter * (v.z - zFloor), v.y + (v.y > cy ? 1 : -1) * batter * (v.z - zFloor), v.z));
            return m;
        }

        /// <summary>
        /// A pit with four benches (floors 2 units apart, 3 units narrower per bench, batter 1 : 2, a berm of 2 units between them) in a 32 by 32 unit field;
        /// the last floor is the top of the coal seam. What the pit took out is not counted: the balance starts from this state.
        /// </summary>
        public static MineWorld CreatePit()
        {
            var w = new MineWorld(32, 32, 2, 8, 4);
            for (int k = 1; k <= 4; ++k) {
                double inset = 3 * (k - 1);
                DMesh3 bench = BenchCutter(4 + inset, 4 + inset, 28 - inset, 28 - inset, 10 - 2 * k, 11, 0.5);
                w.Apply(bench, false, new MineOutcome(), out _, out _);
            }
            foreach (MineLayer l in w.Layers) l.InitialVolume = w.VolumeNow(l);
            w.LastPivot = new Vector3d(7, 16, 8); w.LastHeading = 0; w.LastZ = 8;
            return w;
        }

        /// <summary> A pit from a bench plan (see <see cref="BenchPlan"/>) in a 32 by 32 unit field: every bench cutter is applied to all layers; the balance starts from this state </summary>
        public static MineWorld CreatePlannedPit(BenchPlan plan, out string error, double unitMetres = UnitMetres)
        {
            error = "";
            if (!plan.Build()) { error = plan.Error; return null; }
            var w = new MineWorld(32, 32, 2, 8, 4, unitMetres);
            for (int k = 0; k < plan.Benches; ++k) {
                DMesh3 c = plan.Cutter(k);
                AxisAlignedBox3d bb = c.GetBounds();
                if (bb.Min.x < 0.5 || bb.Min.y < 0.5 || bb.Max.x > 31.5 || bb.Max.y > 31.5) { error = $"bench {k + 1} leaves the 32 by 32 field"; return null; }
                var o = new MineOutcome();
                w.Apply(c, false, o, out _, out _);
                if (!o.Ok) { error = o.Status; return null; }
            }
            foreach (MineLayer l in w.Layers) l.InitialVolume = w.VolumeNow(l);
            Vector2d c0 = plan.Floors[0][0];
            w.LastPivot = new Vector3d(c0.x + 1, c0.y + 1, 0); w.LastHeading = 0; w.LastZ = plan.FloorTop;
            return w;
        }

        /// <summary> the node range of the patch of chunk column (pi, pj): the chunk's cells plus one cell into each neighbour (clamped to the grid), so that no patch has a face on a chunk plane </summary>
        public static (int i0, int j0, int i1, int j1) TerrainPatch(int pi, int pj, int cellsPerChunk, int n)
            => (Math.Max(0, pi * cellsPerChunk - 1), Math.Max(0, pj * cellsPerChunk - 1), Math.Min(n, (pi + 1) * cellsPerChunk + 1), Math.Min(n, (pj + 1) * cellsPerChunk + 1));

        /// <summary>
        /// A mine whose ground is a terrain model: the overburden above the terrain is cut away, patch by patch (one patch per chunk column, extended by one cell into its neighbours so that no
        /// patch has a face on a chunk plane), and the balance starts from this state. Null (and <paramref name="error"/>) when a patch fails.
        /// </summary>
        public static MineWorld CreateFromTerrain(MineTerrain t, out string error, int cellsPerChunk = 8)
        {
            error = "";
            var w = new MineWorld(32, 32, 2, 8, 4, t.UnitMetres);
            int n = MineTerrain.Cells;
            for (int pj = 0; pj * cellsPerChunk < n; ++pj)
                for (int pi = 0; pi * cellsPerChunk < n; ++pi) {
                    var (i0, j0, i1, j1) = TerrainPatch(pi, pj, cellsPerChunk, n);
                    var o = new MineOutcome();
                    w.Apply(t.Cutter(i0, j0, i1, j1), false, o, out _, out _);
                    if (!o.Ok) { error = $"terrain patch {pi},{pj}: {o.Status}"; return null; }
                }
            foreach (MineLayer l in w.Layers) l.InitialVolume = w.VolumeNow(l);
            w.LastPivot = new Vector3d(16, 16, t.Z[(n / 2) + (n + 1) * (n / 2)]); w.LastHeading = 0; w.LastZ = w.LastPivot.z;
            w.Failed = 0;
            return w;
        }

        /// <summary> A heap (frustum of a 12-gon cone) on the picked surface: unioned into the spoil; refused when the haul is smaller than its bank volume </summary>
        public (bool ok, string status, double looseVolume) Dump(Vector3d at, double baseRadius, double topRadius, double height)
        {
            DMesh3 heap = Frustum(GameWorld.Snap(at.x), GameWorld.Snap(at.y), Math.Round(at.z * 16) / 16, baseRadius, topRadius, height, 12);
            DMesh3 next;
            if (Spoil == null) next = heap;
            else {
                var eb = new ExactMeshBoolean(Spoil, heap, ExactMeshBoolean.Operations.Union);
                if (!eb.Compute()) { ++Failed; return (false, $"{eb.Status} {eb.Error}", 0); }
                next = eb.Result;
            }
            double loose = Shapes.Volume(next) - (Spoil == null ? 0 : Shapes.Volume(Spoil));
            double bank = loose / Swell;
            if (bank > Pending + 1e-12) return (false, $"not enough hauled material: heap needs {(bank * M3Per).ToString("N0", CultureInfo.InvariantCulture)} m3 bank, haul has {(Pending * M3Per).ToString("N0", CultureInfo.InvariantCulture)} m3", loose);
            Spoil = next;
            Pending -= bank; DumpedBank += bank; ++Dumps;
            return (true, "ok", loose);
        }

        public static DMesh3 Frustum(double cx, double cy, double z0, double rb, double rt, double h, int n)
        {
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) {
                Vector2d c = Shapes.Circle((double)i / n);
                m.AppendVertex(new Vector3d(cx + rb * c.x, cy + rb * c.y, z0));
                m.AppendVertex(new Vector3d(cx + rt * c.x, cy + rt * c.y, z0 + h));
            }
            int cb = m.AppendVertex(new Vector3d(cx, cy, z0)), ct = m.AppendVertex(new Vector3d(cx, cy, z0 + h));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(2 * i, 2 * j, 2 * j + 1);
                m.AppendTriangle(2 * i, 2 * j + 1, 2 * i + 1);
                m.AppendTriangle(cb, 2 * j, 2 * i);
                m.AppendTriangle(ct, 2 * i + 1, 2 * j + 1);
            }
            if (Shapes.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        public double VolumeNow(MineLayer l) => l.World.Chunks.Sum(c => Shapes.Volume(c));

        /// <summary> the mass balance of the overburden: removed - (haul + dumped bank), and the same from the meshes: initial - now - (haul + spoil / swell) </summary>
        public double OverburdenResidual()
        {
            MineLayer ob = Layers[0];
            double spoil = Spoil == null ? 0 : Shapes.Volume(Spoil);
            return (ob.InitialVolume - VolumeNow(ob)) - (Pending + spoil / Swell);
        }

        public RenderMesh Render(int layer, int idx)
        {
            MineLayer l = Layers[layer];
            DMesh3 m = l.World.Chunks[idx];
            List<int> tris = l.World.VisibleTriangles(idx);
            var map = new Dictionary<int, int>();
            var pos = new List<float>(); var col = new List<float>(); var ind = new List<int>(tris.Count * 3);
            int Vtx(int vid)
            {
                if (map.TryGetValue(vid, out int k)) return k;
                Vector3d v = m.GetVertex(vid);
                k = map.Count; map[vid] = k;
                pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)(v.z + l.Z0));
                var (r, g, b) = l.Color(v.z + l.Z0);
                col.Add(r); col.Add(g); col.Add(b);
                return k;
            }
            foreach (int tid in tris) { Index3i t = m.GetTriangle(tid); ind.Add(Vtx(t.a)); ind.Add(Vtx(t.b)); ind.Add(Vtx(t.c)); }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray() };
        }

        public RenderMesh RenderSpoil() => Spoil == null ? null : RenderMesh.OfVertexColored(Spoil, v => (0.78f, 0.70f, 0.52f));

        // ---- the conveyor and the spreader: heaps in rows on the dump field beside the pit ----
        public const double DumpX0 = 38, DumpY0 = 6, DumpPitch = 5;      // the first heap of the dump field, and the spacing (the heaps do not touch)
        public const int DumpColumns = 6, DumpRows = 5;
        public int HeapsPlaced;                                           // heaps of the spreader (not those dumped by hand)

        public static Vector3d HeapPosition(int i) => new Vector3d(DumpX0 + DumpPitch * (i % DumpColumns), DumpY0 + DumpPitch * (i / DumpColumns), 10);

        public sealed class SpreaderResult { public int Placed; public string Stopped = ""; public double Loose; public long Ms; }

        /// <summary>
        /// The spreader at the end of the conveyor puts the haul on the dump field, heap by heap (frustum, base radius 2, top radius 1, height 1.5), each one an exact union
        /// into the spoil, until the haul no longer covers the next heap (it is refused, nothing changes) or the field is full
        /// </summary>
        public SpreaderResult SpreaderRun(int maxHeaps)
        {
            var r = new SpreaderResult();
            var sw = Stopwatch.StartNew();
            while (r.Placed < maxHeaps) {
                if (HeapsPlaced >= DumpColumns * DumpRows) { r.Stopped = "the dump field is full"; break; }
                var d = Dump(HeapPosition(HeapsPlaced), 2, 1, 1.5);
                if (!d.ok) { r.Stopped = d.status; break; }
                ++HeapsPlaced; ++r.Placed; r.Loose += d.looseVolume;
            }
            if (r.Stopped.Length == 0) r.Stopped = "requested heaps placed";
            r.Ms = sw.ElapsedMilliseconds;
            return r;
        }

        /// <summary> The whole mine as one solid for export: both layers in absolute coordinates (the seam below the overburden shares the plane z = Z0 with it) and, optionally, the spoil, joined by exact unions </summary>
        public DMesh3 ExportSolid(bool includeSpoil, out string error)
        {
            var parts = new List<DMesh3>();
            foreach (MineLayer l in Layers) {
                DMesh3 layer = DemoExport.UnionAll(l.World.Chunks, out error);
                if (layer == null) return null;
                double z0 = l.Z0;
                if (z0 != 0) Shapes.Transform(layer, v => new Vector3d(v.x, v.y, v.z + z0));
                parts.Add(layer);
            }
            if (includeSpoil && Spoil != null) parts.Add(Spoil);
            return DemoExport.UnionAll(parts, out error);
        }

        // ---- recultivation: a lake in the pit ----
        public sealed class LakeResult
        {
            public double Level;                 // absolute height of the water surface, units
            public double Volume;                // water volume, units^3
            public double SurfaceArea;           // area of the water surface, units^2
            public RenderMesh Surface;           // the water surface (null when there is no water)
            public long Ms;
            public bool Ok = true;
            public string Status = "ok";
        }

        /// <summary>
        /// Fill the void of the mine with water up to the absolute height <paramref name="h"/>: per chunk the water is the exact Boolean difference of the chunk's box below
        /// the level and the chunk's mesh (chunks wholly below the level count box volume minus mesh volume, chunks wholly above count nothing), so the volume is the exact
        /// void below the level and the surface is the set of the horizontal faces at the level. Every void below the level fills (an enclosed cave as well): the lake
        /// is a model of the pit filling up, not a hydraulic simulation.
        /// </summary>
        public LakeResult Lake(double h, bool surface = true)
        {
            var r = new LakeResult { Level = h };
            var sw = Stopwatch.StartNew();
            var pos = new List<float>(); var ind = new List<int>(); var col = new List<float>();
            foreach (MineLayer l in Layers) {
                ChunkedWorld w = l.World;
                double hl = h - l.Z0;                                                  // the level in the layer's frame
                for (int idx = 0; idx < w.Chunks.Length; ++idx) {
                    int k = idx / (w.Nx * w.Ny);
                    double lo = k * w.Cz, hi = lo + w.Cz;
                    if (lo >= hl) continue;                                            // wholly above the level
                    DMesh3 m = w.Chunks[idx];
                    double boxVol = w.Cx * w.Cy * w.Cz;
                    if (hi < hl) { r.Volume += boxVol - Shapes.Volume(m); continue; }               // wholly below (a chunk whose top is the level goes through the Boolean: its surface faces are needed)
                    int i = idx % w.Nx, j = idx / w.Nx % w.Ny;
                    double top = hl - lo;                                              // the level inside this chunk
                    DMesh3 box = Shapes.Box(new Vector3d((i + 0.5) * w.Cx, (j + 0.5) * w.Cy, lo + top / 2), new Vector3d(w.Cx / 2, w.Cy / 2, top / 2), 2);
                    var eb = new ExactMeshBoolean(box, m, ExactMeshBoolean.Operations.Difference);
                    if (!eb.Compute()) { r.Ok = false; r.Status = $"{l.Name} chunk {idx}: {eb.Status} {eb.Error}"; continue; }
                    DMesh3 water = eb.Result;
                    if (water.TriangleCount == 0) continue;
                    r.Volume += Shapes.Volume(water);
                    foreach (int tid in water.TriangleIndices()) {
                        Index3i t = water.GetTriangle(tid);
                        Vector3d a = water.GetVertex(t.a), b = water.GetVertex(t.b), c = water.GetVertex(t.c);
                        if (a.z != hl || b.z != hl || c.z != hl) continue;
                        Vector3d n = (b - a).Cross(c - a);
                        if (n.z <= 0) continue;                                        // the surface faces up
                        r.SurfaceArea += n.z / 2;
                        if (!surface) continue;
                        int b0 = pos.Count / 3;
                        foreach (Vector3d v in new[] { a, b, c }) { pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)(v.z + l.Z0)); col.Add(0.16f); col.Add(0.42f); col.Add(0.62f); }
                        ind.Add(b0); ind.Add(b0 + 1); ind.Add(b0 + 2);
                    }
                }
            }
            if (ind.Count > 0) r.Surface = new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray(), opacity = 0.7 };
            r.Ms = sw.ElapsedMilliseconds;
            return r;
        }

        /// <summary> the water level (a multiple of <paramref name="resolution"/>) at which the lake holds at least <paramref name="volume"/> units^3, by bisection; the top of the world when the void is smaller </summary>
        public double LevelForVolume(double volume, double resolution = 1.0 / 256)
        {
            double lo = 0, hi = TopZ;
            if (Lake(hi, false).Volume < volume) return hi;
            while (hi - lo > resolution) {
                double mid = Math.Round((lo + hi) / 2 / resolution) * resolution;
                if (mid <= lo || mid >= hi) break;
                if (Lake(mid, false).Volume >= volume) hi = mid; else lo = mid;
            }
            return hi;
        }

        /// <summary> the strata of the overburden and the seam (z range in units); the page draws the same bands in its shader </summary>
        public static readonly (string name, double z0, double z1, (float r, float g, float b) color)[] Strata = {
            ("top soil", 9.7, 10, (0.30f, 0.34f, 0.18f)),
            ("loess", 8, 9.7, (0.74f, 0.63f, 0.40f)),
            ("sand", 6, 8, (0.86f, 0.80f, 0.58f)),
            ("grey clay", 4, 6, (0.50f, 0.55f, 0.60f)),
            ("brown clay", 2, 4, (0.42f, 0.32f, 0.24f)),
            ("lignite", 0, 2, (0.07f, 0.065f, 0.06f)),
        };

        public sealed class SectionResult
        {
            public List<(int layer, int chunk, RenderMesh mesh)> Chunks = new List<(int, int, RenderMesh)>();   // mesh null: nothing of the chunk is left
            public RenderMesh Spoil;
            public double[] BandArea = new double[Strata.Length];     // cap area per stratum, units^2
            public double Area;                                       // cap area in the plane, units^2
            public long Ms;
            public bool Ok = true;
            public string Status = "ok";
        }

        /// <summary>
        /// A section through the whole mine: everything with coordinate &lt; <paramref name="p"/> along <paramref name="axis"/> (0 = x, 1 = y) is cut away by an exact Boolean
        /// difference with a half-space box on the chunks the plane crosses, the chunks wholly behind it are dropped. The world is not changed. The cap faces lie exactly in the
        /// plane; their area per stratum comes from clipping each cap triangle to the stratum's z range.
        /// </summary>
        public SectionResult Section(int axis, double p)
        {
            var r = new SectionResult();
            var sw = Stopwatch.StartNew();
            double lim = Math.Max(SizeX, SizeY) + 4;
            for (int li = 0; li < Layers.Count; ++li) {
                MineLayer l = Layers[li];
                ChunkedWorld w = l.World;
                double step = axis == 0 ? w.Cx : w.Cy;
                for (int idx = 0; idx < w.Chunks.Length; ++idx) {
                    int cell = axis == 0 ? idx % w.Nx : idx / w.Nx % w.Ny;
                    double lo = cell * step, hi = lo + step;
                    DMesh3 m = w.Chunks[idx];
                    if (hi <= p || m.TriangleCount == 0) { r.Chunks.Add((li, idx, null)); continue; }          // wholly behind the plane
                    if (lo < p) {                                                                               // crossed by the plane
                        Vector3d min = axis == 0 ? new Vector3d(-1, -1, -1) : new Vector3d(-1, -1, -1);
                        Vector3d max = axis == 0 ? new Vector3d(p, lim, 40) : new Vector3d(lim, p, 40);
                        DMesh3 half = Shapes.Box((min + max) / 2, (max - min) / 2, 2);
                        var eb = new ExactMeshBoolean(m, half, ExactMeshBoolean.Operations.Difference);
                        if (!eb.Compute()) { r.Ok = false; r.Status = $"{l.Name} chunk {idx}: {eb.Status} {eb.Error}"; r.Chunks.Add((li, idx, null)); continue; }
                        m = eb.Result;
                        if (m.TriangleCount == 0) { r.Chunks.Add((li, idx, null)); continue; }
                    }
                    r.Chunks.Add((li, idx, RenderSection(l, idx, m, axis, p, r)));
                }
            }
            if (Spoil != null) {
                Vector3d min = new Vector3d(-1, -1, -1), max = axis == 0 ? new Vector3d(p, lim, 40) : new Vector3d(lim, p, 40);
                var eb = new ExactMeshBoolean(Spoil, Shapes.Box((min + max) / 2, (max - min) / 2, 2), ExactMeshBoolean.Operations.Difference);
                if (eb.Compute()) r.Spoil = eb.Result.TriangleCount == 0 ? null : RenderMesh.OfVertexColored(eb.Result, v => (0.78f, 0.70f, 0.52f));
                else { r.Ok = false; r.Status = "spoil: " + eb.Status + " " + eb.Error; }
            }
            r.Ms = sw.ElapsedMilliseconds;
            return r;
        }

        RenderMesh RenderSection(MineLayer l, int idx, DMesh3 m, int axis, double p, SectionResult r)
        {
            var visible = new HashSet<int>(l.World.VisibleTriangles(idx, m));
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                if (a[axis] != p || b[axis] != p || c[axis] != p) continue;
                visible.Add(tid);                                                  // a cap face (also a face on a chunk plane that has lost its neighbour)
                // the cap faces away from the removed side: its normal points to -axis
                Vector3d n = (b - a).Cross(c - a);
                if (n[axis] >= 0) continue;
                r.Area += Math.Abs(n[axis]) / 2;
                int i = axis == 0 ? 1 : 0;                                         // the in-plane horizontal coordinate
                for (int k = 0; k < Strata.Length; ++k)
                    r.BandArea[k] += ClippedArea(a[i], a[2] + l.Z0, b[i], b[2] + l.Z0, c[i], c[2] + l.Z0, Strata[k].z0, Strata[k].z1);
            }
            var map = new Dictionary<int, int>();
            var pos = new List<float>(); var col = new List<float>(); var ind = new List<int>();
            int Vtx(int vid)
            {
                if (map.TryGetValue(vid, out int k)) return k;
                Vector3d v = m.GetVertex(vid);
                k = map.Count; map[vid] = k;
                pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)(v.z + l.Z0));
                var (cr, cg, cb) = l.Color(v.z + l.Z0);
                col.Add(cr); col.Add(cg); col.Add(cb);
                return k;
            }
            foreach (int tid in visible.OrderBy(x => x)) { Index3i t = m.GetTriangle(tid); ind.Add(Vtx(t.a)); ind.Add(Vtx(t.b)); ind.Add(Vtx(t.c)); }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray() };
        }

        /// <summary> area of the part of a triangle (u, z) with z0 &lt;= z &lt;= z1 </summary>
        public static double ClippedArea(double u0, double z0, double u1, double z1, double u2, double z2, double lo, double hi)
        {
            var poly = new List<(double u, double z)> { (u0, z0), (u1, z1), (u2, z2) };
            poly = ClipZ(poly, lo, true);
            poly = ClipZ(poly, hi, false);
            double a = 0;
            for (int i = 0; i < poly.Count; ++i) { var p = poly[i]; var q = poly[(i + 1) % poly.Count]; a += p.u * q.z - q.u * p.z; }
            return Math.Abs(a) / 2;
        }

        static List<(double u, double z)> ClipZ(List<(double u, double z)> poly, double limit, bool keepAbove)
        {
            var o = new List<(double u, double z)>();
            for (int i = 0; i < poly.Count; ++i) {
                var p = poly[i]; var q = poly[(i + 1) % poly.Count];
                bool pin = keepAbove ? p.z >= limit : p.z <= limit, qin = keepAbove ? q.z >= limit : q.z <= limit;
                if (pin) o.Add(p);
                if (pin != qin) { double t = (limit - p.z) / (q.z - p.z); o.Add((p.u + t * (q.u - p.u), limit)); }
            }
            return o;
        }

        public string Hash() => Shapes.Hash(Layers.SelectMany(l => l.World.Chunks).Concat(Spoil == null ? new DMesh3[0] : new[] { Spoil }).ToArray());
    }

    /// <summary>
    /// Bench planning: from the plan outline of the top floor (a simple polygon, convex or not) to a staircase of benches. Bench k has its floor at
    /// <c>FloorTop - k * BenchHeight</c>, its outline is the previous floor outline moved inwards by <c>Berm + Batter * BenchHeight</c> (a berm of
    /// <c>Berm</c> stays between the batter's foot and the next wall), and its walls rise to <c>Top</c> leaning outwards by <c>Batter</c> per unit of height:
    /// the top outline is the mitered offset of the floor outline by <c>Batter * (Top - floor)</c>, so every wall is a plane with the same slope. The cutters
    /// are closed solids for the exact Boolean; no trigonometry is used (the miter uses square roots only), so 2^k scales of the outline give the same bits.
    /// </summary>
    public sealed class BenchPlan
    {
        public List<Vector2d> Outline = new List<Vector2d>();      // floor of the top bench
        public int Benches = 4;
        public double FloorTop = 8, BenchHeight = 2, Top = 11, Batter = 0.5, Berm = 2;
        public List<List<Vector2d>> Floors = new List<List<Vector2d>>();     // the floor outline of every bench (after Build)
        public string Error = "";

        public static double SignedArea(IList<Vector2d> p)
        {
            double a = 0;
            for (int i = 0; i < p.Count; ++i) { Vector2d u = p[i], v = p[(i + 1) % p.Count]; a += u.x * v.y - v.x * u.y; }
            return a / 2;
        }

        /// <summary> no two edges cross or touch, except neighbours at their shared vertex (a plain O(n^2) check, floating point is enough for validating a plan) </summary>
        public static bool IsSimple(IList<Vector2d> p)
        {
            int n = p.Count;
            if (n < 3) return false;
            double Cross(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            for (int i = 0; i < n; ++i) {
                Vector2d a = p[i], b = p[(i + 1) % n];
                if (a.x == b.x && a.y == b.y) return false;
                for (int j = i + 1; j < n; ++j) {
                    if (j == i + 1 || (i == 0 && j == n - 1)) continue;
                    Vector2d c = p[j], d = p[(j + 1) % n];
                    double d1 = Cross(a, b, c), d2 = Cross(a, b, d), d3 = Cross(c, d, a), d4 = Cross(c, d, b);
                    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return false;      // proper crossing
                    bool OnSeg(Vector2d u, Vector2d v, Vector2d w) => Cross(u, v, w) == 0 && Math.Min(u.x, v.x) <= w.x && w.x <= Math.Max(u.x, v.x) && Math.Min(u.y, v.y) <= w.y && w.y <= Math.Max(u.y, v.y);
                    if (OnSeg(a, b, c) || OnSeg(a, b, d) || OnSeg(c, d, a) || OnSeg(c, d, b)) return false;                                // touching
                }
            }
            return true;
        }

        /// <summary> the mitered offset of a counter-clockwise polygon: every edge moves outwards by <paramref name="d"/> (inwards when negative); null for a spike (a miter at a turn near 180 degrees) </summary>
        public static List<Vector2d> Offset(IList<Vector2d> p, double d)
        {
            int n = p.Count;
            var nrm = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d e = p[(i + 1) % n] - p[i];
                double len = Math.Sqrt(e.x * e.x + e.y * e.y);
                if (len == 0) return null;
                nrm[i] = new Vector2d(e.y / len, -e.x / len);
            }
            var r = new List<Vector2d>(n);
            for (int i = 0; i < n; ++i) {
                Vector2d n0 = nrm[(i + n - 1) % n], n1 = nrm[i];
                double k = 1 + n0.x * n1.x + n0.y * n1.y;
                if (k < 1e-3) return null;
                r.Add(new Vector2d(p[i].x + d * (n0.x + n1.x) / k, p[i].y + d * (n0.y + n1.y) / k));
            }
            return r;
        }

        /// <summary> the area of the mitered offset by <paramref name="d"/>, in closed form: A + L d + d^2 * sum tan(turn / 2) over the corners (a test oracle) </summary>
        public static double OffsetArea(IList<Vector2d> p, double d)
        {
            int n = p.Count;
            double a = SignedArea(p), len = 0, corner = 0;
            for (int i = 0; i < n; ++i) {
                Vector2d e0 = p[i] - p[(i + n - 1) % n], e1 = p[(i + 1) % n] - p[i];
                len += Math.Sqrt(e1.x * e1.x + e1.y * e1.y);
                double turn = Math.Atan2(e0.x * e1.y - e0.y * e1.x, e0.x * e1.x + e0.y * e1.y);
                corner += Math.Tan(turn / 2);
            }
            return a + len * d + d * d * corner;
        }

        /// <summary> the floor outlines of all benches; false (with <see cref="Error"/>) when the outline is not a simple polygon or a bench no longer fits </summary>
        public bool Build()
        {
            Floors.Clear();
            Error = "";
            var poly = new List<Vector2d>(Outline);
            if (poly.Count < 3 || !IsSimple(poly)) { Error = "the outline is not a simple polygon"; return false; }
            if (SignedArea(poly) < 0) poly.Reverse();
            for (int k = 0; k < Benches; ++k) {
                if (k > 0) {
                    poly = Offset(poly, -(Berm + Batter * BenchHeight));
                    if (poly == null || !IsSimple(poly) || SignedArea(poly) < 1) { Error = $"bench {k + 1} does not fit inside bench {k}"; Floors.Clear(); return false; }
                }
                Floors.Add(poly);
            }
            for (int k = 0; k < Benches; ++k) {               // the walls lean outwards: the top outline must still be a simple polygon (no slot or notch closes up, no spike)
                List<Vector2d> top = Offset(Floors[k], Batter * (Top - FloorZ(k)));
                if (top == null) { Error = $"bench {k + 1} has a corner too sharp for its batter (a spike)"; Floors.Clear(); return false; }
                if (!IsSimple(top) || SignedArea(top) <= 0) { Error = $"the walls of bench {k + 1} run into each other at the top (a slot or notch narrower than twice the batter's reach)"; Floors.Clear(); return false; }
            }
            return true;
        }

        /// <summary> outlines for the demo page: "rectangle", "l-shape" (a reflex corner) and "pentagon" (acute, obtuse and reflex corners) </summary>
        public static List<Vector2d> Preset(string name)
        {
            switch (name) {
                case "l-shape": return new List<Vector2d> { new Vector2d(4, 4), new Vector2d(30, 4), new Vector2d(30, 20), new Vector2d(20, 20), new Vector2d(20, 30), new Vector2d(4, 30) };
                case "pentagon": return new List<Vector2d> { new Vector2d(6, 6), new Vector2d(26, 8), new Vector2d(18, 16), new Vector2d(26, 26), new Vector2d(8, 24) };
                default: return new List<Vector2d> { new Vector2d(4, 4), new Vector2d(28, 4), new Vector2d(28, 28), new Vector2d(4, 28) };
            }
        }

        /// <summary>
        /// A procedural pit from a seed (the same seed gives the same plan on every platform: an integer generator, the exact rational circle, coordinates snapped to 1/16): a
        /// star-shaped outline of 7 to 10 corners around the middle of the field with radii of 10 to 13 units, and 2 to 3 benches. Star-shaped polygons are simple, and the radii
        /// keep every bench (inset 3 per step) and the leaning walls inside the 32 by 32 field. The seed is all that is needed to replay and share the mine.
        /// </summary>
        public static BenchPlan FromSeed(uint seed)
        {
            uint rng = seed * 2654435761u + 12345u;
            uint Next() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
            for (int i = 0; i < 4; ++i) Next();
            int n = 7 + (int)(Next() % 4);
            var plan = new BenchPlan { Benches = 2 + (int)(Next() % 2) };
            for (int i = 0; i < n; ++i) {
                double r = 10 + (Next() % 49) / 16.0;                           // 10 .. 13.0
                Vector2d c = Shapes.Circle((double)i / n) * r;
                plan.Outline.Add(new Vector2d(Math.Round((16 + c.x) * 16) / 16, Math.Round((16 + c.y) * 16) / 16));
            }
            return plan;
        }

        public double FloorZ(int k) => FloorTop - k * BenchHeight;

        /// <summary> the cutter of bench k: a closed solid from its floor up to <see cref="Top"/>, walls leaning outwards at the batter </summary>
        public DMesh3 Cutter(int k)
        {
            List<Vector2d> bottom = Floors[k], top = Offset(bottom, Batter * (Top - FloorZ(k)));
            if (top == null) throw new InvalidOperationException("the batter turns the outline inside out");
            int n = bottom.Count;
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) {
                m.AppendVertex(new Vector3d(bottom[i].x, bottom[i].y, FloorZ(k)));
                m.AppendVertex(new Vector3d(top[i].x, top[i].y, Top));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(2 * i, 2 * j, 2 * j + 1);
                m.AppendTriangle(2 * i, 2 * j + 1, 2 * i + 1);
            }
            foreach (Index3i t in ComplexShapes.EarClip(bottom)) m.AppendTriangle(2 * t.a, 2 * t.c, 2 * t.b);
            foreach (Index3i t in ComplexShapes.EarClip(top)) m.AppendTriangle(2 * t.a + 1, 2 * t.b + 1, 2 * t.c + 1);
            if (Shapes.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary> volume of the cutter of bench k in closed form: the integral of the offset area over the height </summary>
        public double CutterVolume(int k)
        {
            double h = Top - FloorZ(k), b = Batter, A = SignedArea(Floors[k]);
            double a1 = OffsetArea(Floors[k], 1) - A;                 // L + corner terms, from A(d) = A + L d + C d^2 at d = 1 and d = -1
            double a2 = OffsetArea(Floors[k], -1) - A;
            double L = (a1 - a2) / 2, C = (a1 + a2) / 2;
            return A * h + L * b * h * h / 2 + C * b * b * h * h * h / 3;
        }
    }

    /// <summary>
    /// A Hambach-inspired scenario in real proportions (simplified and alienated): a kidney-shaped outline with four benches of 37.5 m over the lower part of a 250 m deep
    /// window, 1 unit = 25 m (an 800 m field). Sources in docs/sources/terrain-analysis-and-spatial.md: a single slope of the Rhenish pits is at most 40 m high (Bergbehoerde
    /// NRW), the Hambach pit is 370 m deep and its dimensions come with the bucket-wheel excavator 288 of the public descriptions (220 m long, 46 m wide, wheel 21.6 m,
    /// see <see cref="ExcavatorSpec"/>). Berms (the platforms a machine works and drives on) are 56 m: 1.1 chassis widths rounded up to a quarter unit, an assumption of the model, not a
    /// published figure; the walls lean 0.75 : 1 (the steep runs of 12 to 30 m height over about 40 m in the NRW terrain model profile, read off once, no data in the repository).
    /// The window keeps the 8 + 2 units height of the demo mine; its stripping ratio is what the geometry gives, not the real 6.2 : 1.
    /// </summary>
    public static class HambachScenario
    {
        public const double UnitMetres = 25;
        public const string Source = "Bucket-wheel excavator 288 (220 x 46 x 96 m, wheel 21.6 m), single slopes of at most 40 m (Bergbehoerde NRW), Hambach depth 370 m, berm 56 m (model assumption); NRW DGM 1 m (dl-de/zero-2-0) read off as coarse figures only";

        public static BenchPlan Plan() => new BenchPlan {
            Benches = 4, FloorTop = 8, BenchHeight = 1.5, Top = 11, Batter = 0.75, Berm = 2.25,
            Outline = new List<Vector2d> {
                new Vector2d(6, 5), new Vector2d(16, 3.5), new Vector2d(26, 5), new Vector2d(29, 15), new Vector2d(26, 26),
                new Vector2d(16, 28.5), new Vector2d(6, 26), new Vector2d(3, 15)
            },
        };

        public static MineWorld Create(out string error) => MineWorld.CreatePlannedPit(Plan(), out error, UnitMetres);

        /// <summary> the cut of one pass of the given machine (default the Bagger 288) at this scale, over a bench of the plan's height </summary>
        public static CutParams Cut(ExcavatorSpec spec = null) => (spec ?? ExcavatorSpec.Bagger288).ToCutParams(UnitMetres, Plan().BenchHeight * UnitMetres);
    }

    /// <summary>
    /// A bucket-wheel excavator as a parameterised model in metres: the machine drawn on the page and the cut it makes both follow from these numbers.
    /// Published figures (length, width, height, wheel diameter) are marked; the reach of the wheel boom and the working height are model assumptions
    /// (docs/sources/terrain-analysis-and-spatial.md): the wheel centre is <see cref="Reach"/> from the slewing axis, one pass cuts a slice one wheel diameter deep
    /// (the sweep is the annulus <c>Reach -/+ Wheel / 2</c>), and the machine works a bench of at most <see cref="MaxBench"/> = 1.8 wheel diameters (a high cut above and a deep cut
    /// below its stand: 39 m for the 288, which matches the 40 m limit of a single slope), and needs a berm of 1.1 chassis widths.
    /// </summary>
    public sealed class ExcavatorSpec
    {
        public string Name = "";
        public double Length, Width, Height, Wheel, Reach;
        public int Buckets = 18;
        public string Source = "";
        public double MaxBench => 1.8 * Wheel;
        public double MinBerm => 1.1 * Width;

        public static readonly ExcavatorSpec Bagger288 = new ExcavatorSpec { Name = "Bagger 288 (RWE)", Length = 220, Width = 46, Height = 96, Wheel = 21.6, Reach = 85, Source = "published: 220 x 46 x 96 m, wheel 21.6 m, 18 buckets; assumed: reach" };
        public static readonly ExcavatorSpec Bagger293 = new ExcavatorSpec { Name = "Bagger 293 (RWE)", Length = 225, Width = 46, Height = 96, Wheel = 21.3, Reach = 88, Source = "published: 225 x 46 x 96 m, wheel about 21.3 m, 18 buckets; assumed: reach" };
        public static readonly ExcavatorSpec Class1950s = new ExcavatorSpec { Name = "1950s class (5,000 t)", Length = 180, Width = 30, Height = 60, Wheel = 16, Reach = 60, Buckets = 12, Source = "published: over 180 m long, wheel over 16 m, 5,000 t; assumed: width, height, reach" };
        public static readonly ExcavatorSpec[] Presets = { Bagger288, Bagger293, Class1950s };

        /// <summary> the cut of one pass at a scale of <paramref name="unitMetres"/> metres per unit: radii snapped to 1/16 unit, the height the machine's bench (at most <see cref="MaxBench"/>) </summary>
        public CutParams ToCutParams(double unitMetres, double benchMetres = 0, int halfWidth = 5)
        {
            double Q(double m) => Math.Round(m / unitMetres * 16) / 16;
            double bench = benchMetres > 0 ? Math.Min(benchMetres, MaxBench) : MaxBench;
            return new CutParams { Inner = Q(Reach - Wheel / 2), Outer = Q(Reach + Wheel / 2), HalfWidth = halfWidth, Height = Q(bench), Shear = 0 };
        }
    }

    /// <summary> A planned route over the mine's surface and the cuts that dig it away: one target and heading per pass of the machine </summary>
    public sealed class MinePathPlan
    {
        public bool Found;
        public string Status = "";
        public List<Vector3d> Route = new List<Vector3d>();          // the A* route over the walkable surface, resampled (for drawing)
        public List<Vector3d> Targets = new List<Vector3d>();        // the centre of each pass
        public List<Vector3d> Directions = new List<Vector3d>();     // its heading (horizontal)
        public double Length;
    }

    /// <summary>
    /// Path mode of the lignite demo: the player marks waypoints on the ground; the route between them is planned with the nav mesh's A* (<see cref="NavMesh.FindPath"/>, the planner the
    /// tunnel demo's minecart uses) over the walkable surface of the mine (the up-facing faces of the drawn surface within 30 degrees: benches, berms and floors; the walls are not
    /// walkable, so a route never climbs a wall and two benches are not connected), smoothed and resampled to one pass of the machine (<see cref="CutParams"/>: a pass is
    /// <c>Outer - Inner</c> deep along the route), and the machine digs the route away pass by pass with the cutter of its own size (exact Booleans, as for a click).
    /// </summary>
    public static class MinePath
    {
        /// <summary> the walkable surface of the mine as a nav mesh: up-facing faces within the slope limit; coal faces under the remaining overburden are not surface </summary>
        public static NavMesh BuildNav(MineWorld w, double slopeCos = NavMesh.Cos30)
        {
            var walk = new List<(Vector3d, Vector3d, Vector3d)>();
            MineLayer ob = w.Layers[0], coal = w.Layers[1];
            // the overburden's bottom faces (normal down, in the plane z = 0 of its frame) say where it still covers the seam
            var cover = new List<(Vector3d a, Vector3d b, Vector3d c)>();
            foreach (DMesh3 m in ob.World.Chunks)
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                    if (Math.Abs(a.z) < 1e-9 && Math.Abs(b.z) < 1e-9 && Math.Abs(c.z) < 1e-9) cover.Add((a, b, c));
                }
            void Collect(MineLayer l, bool isCoal)
            {
                double z0 = l.Z0;
                for (int idx = 0; idx < l.World.Chunks.Length; ++idx) {
                    DMesh3 m = l.World.Chunks[idx];
                    foreach (int tid in l.World.VisibleTriangles(idx)) {
                        Index3i t = m.GetTriangle(tid);
                        Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                        Vector3d n = (b - a).Cross(c - a);
                        double len = Math.Sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
                        if (len < 1e-12 || n.z <= 0 || n.z / len < slopeCos) continue;
                        if (isCoal) {
                            Vector3d cen = (a + b + c) / 3;
                            bool covered = false;
                            foreach (var f in cover) if (InTriangleXY(cen, f.a, f.b, f.c)) { covered = true; break; }
                            if (covered) continue;
                        }
                        walk.Add((new Vector3d(a.x, a.y, a.z + z0), new Vector3d(b.x, b.y, b.z + z0), new Vector3d(c.x, c.y, c.z + z0)));
                    }
                }
            }
            Collect(ob, false);
            Collect(coal, true);
            return NavMesh.FromTriangles(walk, slopeCos, 0, 1e-6);
        }

        static bool InTriangleXY(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            double d1 = (p.x - b.x) * (a.y - b.y) - (a.x - b.x) * (p.y - b.y);
            double d2 = (p.x - c.x) * (b.y - c.y) - (b.x - c.x) * (p.y - c.y);
            double d3 = (p.x - a.x) * (c.y - a.y) - (c.x - a.x) * (p.y - a.y);
            bool neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
            return !(neg && pos);
        }

        /// <summary> the route through the waypoints (A* between each two), smoothed, and the passes along it, one every <paramref name="spacing"/> units of route </summary>
        public static MinePathPlan Plan(NavMesh nav, IList<Vector3d> waypoints, double spacing)
        {
            var r = new MinePathPlan();
            if (waypoints.Count < 2) { r.Status = "mark at least two points"; return r; }
            if (nav.Floor.Count == 0) { r.Status = "no walkable surface"; return r; }
            var route = new List<Vector3d>();
            for (int i = 0; i + 1 < waypoints.Count; ++i) {
                NavPath leg = nav.FindPath(waypoints[i], waypoints[i + 1], 0);
                if (!leg.Found) { r.Status = $"point {i + 1} to point {i + 2}: {leg.Status} (a machine does not climb a wall)"; return r; }
                // the route starts and ends at the marked points themselves (on the height of the nearest surface face), not at the centroids of the faces they fall on
                var legPts = new List<Vector3d>(leg.Points);
                Vector3d OnSurface(Vector3d wp) => new Vector3d(wp.x, wp.y, NavMesh.Centroid(nav.Floor[nav.Nearest(wp)]).z);
                if (i == 0) legPts.Insert(0, OnSurface(waypoints[0]));
                legPts.Add(OnSurface(waypoints[i + 1]));
                foreach (Vector3d q in legPts) if (route.Count == 0 || TunnelSpline.Len(q - route[route.Count - 1]) > 1e-9) route.Add(q);
            }
            if (route.Count < 2) { r.Status = "the points are on the same spot"; return r; }
            // the centroid zigzag of A* is smoothed (ends fixed), then resampled by arc length
            for (int pass = 0; pass < 3 && route.Count > 2; ++pass) {
                var sm = new List<Vector3d>(route);
                for (int i = 1; i + 1 < route.Count; ++i) sm[i] = (route[i - 1] + route[i] * 2 + route[i + 1]) / 4;
                route = sm;
            }
            List<Vector3d> pts = TunnelSpline.Resample(route, spacing);
            pts.Add(route[route.Count - 1]);
            if (pts.Count > 1 && TunnelSpline.Len(pts[pts.Count - 1] - pts[pts.Count - 2]) < spacing * 0.5) pts.RemoveAt(pts.Count - 2);
            r.Route = route;
            for (int i = 0; i < pts.Count; ++i) {
                Vector3d a = pts[Math.Max(0, i - 1)], b = pts[Math.Min(pts.Count - 1, i + 1)];
                Vector3d d = new Vector3d(b.x - a.x, b.y - a.y, 0);
                if (d.x * d.x + d.y * d.y < 1e-12) d = r.Directions.Count > 0 ? r.Directions[r.Directions.Count - 1] : new Vector3d(1, 0, 0);
                r.Targets.Add(pts[i]); r.Directions.Add(d);
            }
            for (int i = 1; i < route.Count; ++i) r.Length += TunnelSpline.Len(route[i] - route[i - 1]);
            r.Found = true; r.Status = "ok";
            return r;
        }

        /// <summary> the spacing of the passes along a route for a cut: a little less than its depth, so that consecutive passes overlap and no ridge is left </summary>
        public static double Spacing(CutParams p) => Math.Max(0.25, 0.8 * (p.Outer - p.Inner));
    }

    /// <summary> A terrain model cut into a mine: the grid heights of the field (in units, on a 1/2 unit lattice), and what was fitted </summary>
    public sealed class MineTerrain
    {
        public const int Cells = 64;                              // nodes per side minus one: a node every half unit of the 32 unit field
        public double[] Z = new double[(Cells + 1) * (Cells + 1)];   // height in units of node (i, j) at Z[i + (Cells + 1) * j]
        public double UnitMetres;
        public double MinMetres, MaxMetres;                       // the elevation range of the window, metres above sea level
        public double WindowMetres;                               // the side of the window, metres
        public double EdgeZ;                                      // mean height of the field's border, units (where the ground around the field starts)
        public string Info = "";

        public const double ZMin = 2.5, ZMax = 9.75, ZTop = 10.5;   // the terrain stays inside the overburden (the seam is below 2, the field top is 10)

        /// <summary> reads an XYZ ASCII or ESRI ASCII grid (by extension) from a stream; the data stays in memory, nothing is written anywhere </summary>
        public static HeightGrid Read(System.IO.Stream stream, string fileName, out string error)
        {
            error = "";
            try {
                using (var reader = new System.IO.StreamReader(stream)) {
                    bool esri = fileName != null && (fileName.EndsWith(".asc", StringComparison.OrdinalIgnoreCase) || fileName.EndsWith(".grd", StringComparison.OrdinalIgnoreCase));
                    HeightGridReadResult r = esri ? HeightGridReader.ReadEsriAscii(reader) : HeightGridReader.ReadXyz(reader);
                    if (!r.Ok) { error = $"{r.Status}: {r.Message}"; return null; }
                    return r.Grid;
                }
            } catch (System.IO.IOException e) { error = e.Message; return null; }
        }

        /// <summary>
        /// Fits a window of the grid to the field. The window is 32 units of <paramref name="unitMetres"/> wide (800 m at 25 m), its south-west corner a fraction (<paramref name="fx"/>,
        /// <paramref name="fy"/>) of the room that is left in the grid; the height is mapped so that the window's lowest point lies at 2.5 units, and when the relief is more than
        /// 7.25 units high the unit grows (in steps of 5 m) until it fits. Heights are rounded to 1/16 unit. Null (and <paramref name="error"/>) when the grid is too small or the window has no data.
        /// </summary>
        public static MineTerrain Fit(HeightGrid g, double fx, double fy, double unitMetres, out string error)
        {
            error = "";
            if (g == null || g.NX < 2 || g.NY < 2) { error = "the grid is empty"; return null; }
            double extentX = g.X1 - g.X0, extentY = g.Y1 - g.Y0;
            double u = unitMetres;
            for (int round = 0; round < 40; ++round) {
                double side = 32 * u;
                if (side > extentX + 1e-9 || side > extentY + 1e-9) { error = $"the grid is {extentX:F0} by {extentY:F0} m, the window needs {side:F0} by {side:F0} m (the relief of the window needs the scale {u:F0} m per unit)"; return null; }
                double x0 = g.X0 + Math.Max(0, Math.Min(1, fx)) * (extentX - side), y0 = g.Y0 + Math.Max(0, Math.Min(1, fy)) * (extentY - side);
                var t = new MineTerrain { UnitMetres = u, WindowMetres = side };
                double lo = double.MaxValue, hi = double.MinValue;
                var h = new double[(Cells + 1) * (Cells + 1)];
                for (int j = 0; j <= Cells; ++j)
                    for (int i = 0; i <= Cells; ++i) {
                        double e = g.Height(Math.Min(x0 + i * side / Cells, g.X1), Math.Min(y0 + j * side / Cells, g.Y1));
                        if (double.IsNaN(e)) { error = "the window has no data at some nodes (no-data cells): move the window"; return null; }
                        h[i + (Cells + 1) * j] = e; lo = Math.Min(lo, e); hi = Math.Max(hi, e);
                    }
                double relief = (hi - lo) / u;
                if (relief > ZMax - ZMin + 1e-9) { u += 5; continue; }
                for (int k = 0; k < h.Length; ++k) t.Z[k] = Math.Round((ZMin + (h[k] - lo) / u) * 16) / 16;
                t.MinMetres = lo; t.MaxMetres = hi;
                double edge = 0; int ne = 0;
                for (int i = 0; i <= Cells; ++i) { edge += t.Z[i] + t.Z[i + (Cells + 1) * Cells] + t.Z[(Cells + 1) * i] + t.Z[Cells + (Cells + 1) * i]; ne += 4; }
                t.EdgeZ = edge / ne;
                t.Info = $"window {side:F0} m, elevations {lo:F0} to {hi:F0} m, relief {hi - lo:F0} m, 1 unit = {u:F0} m";
                return t;
            }
            error = "the relief of the grid does not fit the field";
            return null;
        }

        /// <summary> the solid above the terrain over the nodes [i0, i1] x [j0, j1]: the TIN surface (fixed diagonal from (i, j) to (i + 1, j + 1)) as its bottom, a flat top at <see cref="ZTop"/>, vertical walls </summary>
        public DMesh3 Cutter(int i0, int j0, int i1, int j1)
        {
            int w = i1 - i0 + 1, hgt = j1 - j0 + 1, n = (Cells + 1);
            var m = new DMesh3();
            int Bot(int i, int j) => 2 * ((i - i0) + w * (j - j0));
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    double x = i * 0.5, y = j * 0.5;
                    m.AppendVertex(new Vector3d(x, y, Z[i + n * j]));
                    m.AppendVertex(new Vector3d(x, y, ZTop));
                }
            for (int j = j0; j < j1; ++j)
                for (int i = i0; i < i1; ++i) {
                    int a = Bot(i, j), b = Bot(i + 1, j), c = Bot(i + 1, j + 1), d = Bot(i, j + 1);
                    m.AppendTriangle(a, c, b); m.AppendTriangle(a, d, c);                        // the terrain, seen from inside the cutter
                    m.AppendTriangle(a + 1, b + 1, c + 1); m.AppendTriangle(a + 1, c + 1, d + 1);  // the flat top
                }
            void Wall(int pi, int pj, int qi, int qj)
            {
                int p = Bot(pi, pj), q = Bot(qi, qj);
                m.AppendTriangle(p, q, q + 1); m.AppendTriangle(p, q + 1, p + 1);
            }
            for (int i = i0; i < i1; ++i) Wall(i, j0, i + 1, j0);
            for (int j = j0; j < j1; ++j) Wall(i1, j, i1, j + 1);
            for (int i = i1; i > i0; --i) Wall(i, j1, i - 1, j1);
            for (int j = j1; j > j0; --j) Wall(i0, j, i0, j - 1);
            if (Shapes.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary> the volume (units^3) of the solid between the terrain TIN and <see cref="ZTop"/> over the whole field, in closed form (the prism volume of every triangle) </summary>
        public double VolumeAbove()
        {
            double v = 0; int n = Cells + 1;
            for (int j = 0; j < Cells; ++j)
                for (int i = 0; i < Cells; ++i) {
                    double a = Z[i + n * j], b = Z[i + 1 + n * j], c = Z[i + 1 + n * (j + 1)], d = Z[i + n * (j + 1)];
                    v += 0.125 * ((ZTop - a) + (ZTop - b) + (ZTop - c)) / 3 + 0.125 * ((ZTop - a) + (ZTop - c) + (ZTop - d)) / 3;     // a triangle of 0.5 x 0.5 / 2 = 0.125 area
                }
            return v;
        }
    }

    /// <summary> a scripted mining sequence: benches cut into the overburden from the top, then into the seam, with overhang cuts and dumps; for the native host and the browser check </summary>
    public static class MineScript
    {
        public sealed class SeedParams { public uint Seed = 42; }

        /// <summary> the export of the pit of a seed after a cut and two spreader heaps: triangles, soundness, volume and the hash of the joined solid; for the native host and the browser check </summary>
        public static string RunExport(string json) => CultureScope.Invariant(() => RunExportCore(json));

        static string RunExportCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<SeedParams>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new SeedParams();
            MineWorld w = MineWorld.CreatePlannedPit(BenchPlan.FromSeed(p.Seed), out string err);
            if (w == null) return $"mineexport seed={p.Seed} FAILED {err}";
            w.Cut(new Vector3d(14, 16, 6), new Vector3d(1, 0, 0), new CutParams { Shear = 0.5 }, false);
            w.SpreaderRun(2);
            var sw = Stopwatch.StartNew();
            DMesh3 solid = w.ExportSolid(true, out err);
            if (solid == null) return $"mineexport seed={p.Seed} FAILED {err}";
            DemoExport.Report r = DemoExport.Check(solid);
            byte[] stl = DemoExport.ToBinaryStl(solid, out _, out err);
            return $"mineexport seed={p.Seed} ok={r.Ok} tris={r.Triangles} volume={r.Volume:F6} out={Shapes.Hash(new[] { solid })} stlBytes={(stl == null ? err : stl.Length.ToString())} ms={sw.ElapsedMilliseconds}";
        }

        /// <summary> the pit of a seed (BenchPlan.FromSeed): for the native host and the browser check, one hash line </summary>
        public static string RunSeed(string json) => CultureScope.Invariant(() => RunSeedCore(json));

        static string RunSeedCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<SeedParams>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new SeedParams();
            BenchPlan plan = BenchPlan.FromSeed(p.Seed);
            MineWorld w = MineWorld.CreatePlannedPit(plan, out string err);
            if (w == null) return $"seedpit seed={p.Seed} FAILED {err}";
            return $"seedpit seed={p.Seed} corners={plan.Outline.Count} benches={plan.Benches} failed={w.Failed} out={w.Hash()}";
        }

        public sealed class Params { public int Cuts = 8; public bool Verify = true; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            var w = new MineWorld();
            var ms = new List<long>();
            double maxRes = 0; int unsound = 0, refused = 0;
            for (int i = 0; i < p.Cuts; ++i) {
                // a bench stepping down: cut i at the next lower level, sweeping across the pit, every third cut with an overhang
                double z = w.TopZ - 0.5 - 1.5 * (i % 6);
                double x = 8 + 2.0 * (i % 4), y = 6 + 3.0 * (i / 2 % 5);
                var cp = new CutParams { Shear = i % 3 == 2 ? 0.5 : 0, Height = 2 };
                MineOutcome o = w.Cut(new Vector3d(x, y, z), new Vector3d(1, 0.25, 0), cp, p.Verify);
                ms.Add(o.Ms);
                if (!o.Ok || !o.Sound) ++unsound;
                maxRes = Math.Max(maxRes, o.VerifyResidual);
                if (i % 2 == 1) { var d = w.Dump(new Vector3d(x + 14, y, w.TopZ), 2, 1, 1.5); if (!d.ok) ++refused; }
            }
            var sorted = ms.OrderBy(v => v).ToList();
            double ob = w.OverburdenRemoved, coal = w.CoalRemoved;
            return $"mine cuts={w.Cuts} dumps={w.Dumps} refused={refused} failed={w.Failed} unsound={unsound} median={sorted[sorted.Count / 2]} max={sorted[sorted.Count - 1]}"
                + $" | overburden={ob * MineWorld.M3PerUnit3:F1} m3 coal={coal * MineWorld.M3PerUnit3:F1} m3 haul={w.Pending * MineWorld.M3PerUnit3:F1} m3 spoil={(w.Spoil == null ? 0 : Shapes.Volume(w.Spoil)) * MineWorld.M3PerUnit3:F1} m3"
                + $" | verifyResidual={maxRes:E2} balanceResidual={w.OverburdenResidual():E2} | chain={w.Chain:x16} out={w.Hash()}";
        }
    }
}

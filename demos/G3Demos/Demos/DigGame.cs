using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace G3Demos.Demos
{
    public enum Brush { SphereSmall, SphereLarge, Pipe }

    public sealed class DigOutcome
    {
        public bool Ok;
        public string Status = "";
        public long Ms;
        public List<int> Touched = new List<int>();
        public int Triangles;
        public bool ChunksSound = true;
        public double Removed, Ore, Water, Rock;                // volumes of this dig: chunks' change, ore and water (Geology), the rest is rock
        public List<int> GeoChanged = new List<int>();
        public List<int> NewlyBreached = new List<int>();
    }

    /// <summary>
    /// Game state of the tunnel digger demo (docs/internal/design/TUNNEL_DIGGER_GAME.md step 3): a chunked world, brushes on dyadic positions,
    /// a hash chain over every dig and the checks of the touched chunks. No browser types: the same class runs natively (DigSpikeNative game)
    /// and in the page, so the scripted sequence can be compared bit for bit.
    /// </summary>
    public sealed class GameWorld
    {
        public readonly ChunkedWorld World;
        public int Digs, Failed;
        public ulong Chain = 14695981039346656037UL;
        public string LastStatus = "";
        public long LastMs;
        public readonly List<string> Log = new List<string>();
        /// <summary> the soundness check of a touched chunk (replaceable for tests) </summary>
        public Func<DMesh3, bool> SoundCheck = IsSound;
        /// <summary> optional ore veins and water pockets (TunnelGeology.cs); every dig cuts them and fills the ledger of the outcome </summary>
        public Geology Geo;
        /// <summary> optional log of every successful cutter (the challenge mode needs them for the exact connectivity check) </summary>
        public List<DMesh3> CutterLog;
        public double RockMined;                                 // ledger of the digs so far (with a geology the rock is what is neither ore nor water)

        public static bool IsSound(DMesh3 m)
        {
            if (m.TriangleCount == 0) return true;                 // a chunk dug out completely is empty, not unsound
            MeshCheck chk = MeshCheck.Of(m, false);
            return chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite;
        }

        public GameWorld(double sx = 16, double sy = 16, double sz = 8, double chunk = 4)
        {
            World = new ChunkedWorld(sx, sy, sz, chunk);
        }

        public double SizeX => World.Nx * World.Cx;
        public double SizeY => World.Ny * World.Cy;
        public double SizeZ => World.Nz * World.Cz;

        /// <summary> positions snap to 1/16 so that cutter and chunk bits do not depend on the pointer </summary>
        public static double Snap(double v) => Math.Round(v * 16) / 16;

        /// <summary> the cutter of a brush at a point; the pipe runs along the dominant axis of <paramref name="dir"/> (a prism along z, rotated by a cyclic axis permutation: no mirroring) </summary>
        public static DMesh3 MakeCutter(Brush brush, Vector3d p, Vector3d dir)
        {
            p = new Vector3d(Snap(p.x), Snap(p.y), Snap(p.z));
            switch (brush) {
                case Brush.SphereLarge: return Shapes.Sphere(p, 1.0, 10);
                case Brush.Pipe: {
                    DMesh3 m = ComplexShapes.PrismZ(0, 0, 0.5, 12, -0.5, 0.5);
                    double ax = Math.Abs(dir.x), ay = Math.Abs(dir.y), az = Math.Abs(dir.z);
                    if (ax >= ay && ax >= az) Shapes.Transform(m, v => new Vector3d(v.z + p.x, v.x + p.y, v.y + p.z));       // (x,y,z) -> (z,x,y): the prism runs along x
                    else if (ay >= az) Shapes.Transform(m, v => new Vector3d(v.y + p.x, v.z + p.y, v.x + p.z));            // (x,y,z) -> (y,z,x): along y
                    else Shapes.Transform(m, v => new Vector3d(v.x + p.x, v.y + p.y, v.z + p.z));
                    return m;
                }
                default: return Shapes.Sphere(p, 0.5, 10);
            }
        }

        public DigOutcome Dig(Brush brush, Vector3d p, Vector3d dir)
        {
            return DigCutter(MakeCutter(brush, p, dir));
        }

        /// <summary> digs any closed cutter (a brush, a boring machine ring) with the same checks and hash chain </summary>
        public DigOutcome DigCutter(DMesh3 cutter)
        {
            var failures = new List<string>();
            double before = 0;
            foreach (int idx in World.Overlapping(cutter.GetBounds())) before += Shapes.Volume(World.Chunks[idx]);
            var sw = Stopwatch.StartNew();
            List<int> touched = World.Dig(cutter, true, failures);
            var o = new DigOutcome { Ms = sw.ElapsedMilliseconds, Touched = touched, Ok = failures.Count == 0 };
            ++Digs;
            if (failures.Count > 0) { ++Failed; o.Status = failures[0]; }
            foreach (int idx in touched) {
                DMesh3 m = World.Chunks[idx];
                if (!SoundCheck(m)) o.ChunksSound = false;
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    for (int a = 0; a < 3; ++a) { Chain ^= (ulong)BitConverter.DoubleToInt64Bits(v[a]); Chain *= 1099511628211UL; }
                }
            }
            double after = 0;
            foreach (int idx in touched) after += Shapes.Volume(World.Chunks[idx]);
            o.Removed = before - after;
            if (Geo != null && o.Ok) {
                GeologyOutcome go = Geo.Apply(cutter);
                o.Ore = go.Ore; o.Water = go.Water; o.GeoChanged = go.Changed; o.NewlyBreached = go.NewlyBreached;
                if (!go.Ok) { o.Ok = false; ++Failed; o.Status = go.Status; }
            }
            if (CutterLog != null && o.Ok) CutterLog.Add(cutter);
            o.Rock = o.Removed - o.Ore - o.Water;
            RockMined += o.Rock;
            o.Triangles = World.TriangleCount;
            if (o.Ok) o.Status = touched.Count == 0 ? "no chunk touched" : o.ChunksSound ? "ok" : "chunk not closed or not manifold";
            LastStatus = o.Status; LastMs = o.Ms;
            return o;
        }

        /// <summary> the draw buffers of a chunk without the hidden seam faces, vertex colours by strata (the height of the vertex) </summary>
        public RenderMesh Render(int idx)
        {
            DMesh3 m = World.Chunks[idx];
            List<int> tris = World.VisibleTriangles(idx);
            var map = new Dictionary<int, int>();
            var pos = new List<float>();
            var col = new List<float>();
            var ind = new List<int>(tris.Count * 3);
            int Vtx(int vid)
            {
                if (map.TryGetValue(vid, out int k)) return k;
                Vector3d v = m.GetVertex(vid);
                k = map.Count; map[vid] = k;
                pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)v.z);
                var (r, g, b) = Stratum(v.z);
                col.Add(r); col.Add(g); col.Add(b);
                return k;
            }
            foreach (int tid in tris) {
                Index3i t = m.GetTriangle(tid);
                ind.Add(Vtx(t.a)); ind.Add(Vtx(t.b)); ind.Add(Vtx(t.c));
            }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray() };
        }

        /// <summary> strata bands of one unit: soil, clay, sand, rock </summary>
        public static (float r, float g, float b) Stratum(double z)
        {
            int band = (int)Math.Floor(z);
            switch (((band % 4) + 4) % 4) {
                case 0: return (0.45f, 0.36f, 0.28f);
                case 1: return (0.62f, 0.55f, 0.40f);
                case 2: return (0.52f, 0.52f, 0.55f);
                default: return (0.70f, 0.48f, 0.34f);
            }
        }

        public int VisibleTriangleCount() { int n = 0; for (int i = 0; i < World.Chunks.Length; ++i) n += World.VisibleTriangles(i).Count; return n; }

        public string WorldHash() => Shapes.Hash(World.Chunks);
    }

    /// <summary> a scripted dig sequence on a fresh world, for the browser check and the native host: a fixed walk of brush digs with dyadic positions </summary>
    public static class DigGameScript
    {
        public sealed class Params { public int Digs = 24; public double Chunk = 4; public double SizeX = 16, SizeY = 16, SizeZ = 8; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            var g = new GameWorld(p.SizeX, p.SizeY, p.SizeZ, p.Chunk);
            uint rng = 777;
            double Next() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) % 4096) / 4096.0; }
            var ms = new List<long>();
            int unsound = 0;
            // start at the top face and walk down and sideways: a tunnel entrance, then digs in random directions, with every 6th dig on a chunk plane
            double x = 2, y = 8, z = g.SizeZ;
            for (int i = 0; i < p.Digs; ++i) {
                Brush b = i % 5 == 4 ? Brush.SphereLarge : i % 3 == 2 ? Brush.Pipe : Brush.SphereSmall;
                Vector3d dir = (i % 2 == 0) ? new Vector3d(1, 0, 0) : new Vector3d(0, 0, -1);
                x = Math.Max(0.5, Math.Min(g.SizeX - 0.5, x + (Next() - 0.25) * 1.5));
                y = Math.Max(0.5, Math.Min(g.SizeY - 0.5, y + (Next() - 0.5) * 1.0));
                z = Math.Max(0.5, Math.Min(g.SizeZ, z - Next() * 0.6));
                double px = (i % 6 == 5) ? Math.Round(x / g.World.Cx) * g.World.Cx : x;      // on a chunk plane
                DigOutcome o = g.Dig(b, new Vector3d(px, y, z), dir);
                ms.Add(o.Ms);
                if (!o.Ok || !o.ChunksSound) ++unsound;
            }
            var sorted = ms.OrderBy(v => v).ToList();
            return $"game digs={g.Digs} failed={g.Failed} unsound={unsound} median={sorted[sorted.Count / 2]} max={sorted[sorted.Count - 1]} tris={g.World.TriangleCount} visible={g.VisibleTriangleCount()} chain={g.Chain:x16} out={g.WorldHash()}";
        }
    }
}

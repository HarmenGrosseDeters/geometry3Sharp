using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    public enum Mineral { Ore, Water }

    /// <summary> a closed body inside the rock (an ore vein or a water pocket); its mesh is cut by every dig, so it always holds what is left </summary>
    public sealed class Inclusion
    {
        public int Id;
        public Mineral Kind;
        public DMesh3 Mesh;
        public double Initial;                                  // volume when generated
        public double Remaining;                                // volume now
        public bool Breached;                                   // a dig has opened it (a pocket then drains into the tunnel)
        public bool Empty => Mesh.TriangleCount == 0;
    }

    public sealed class GeologyOutcome
    {
        public bool Ok = true;
        public string Status = "ok";
        public double Ore, Water;                               // volumes mined by this dig (exact Intersection with the cutter)
        public List<int> Changed = new List<int>();
        public List<int> NewlyBreached = new List<int>();
    }

    /// <summary>
    /// Procedural ore veins and water pockets for the tunnel digger (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4d, roadmap item 2). The bodies are closed meshes
    /// inside the rock, built from exact-circle based spheres (scaled and sheared with dyadic factors, positions on the 1/16 grid), so the same seed gives the same bits everywhere.
    /// A dig cuts every body whose bounds meet the cutter with two exact Booleans: the Intersection is what is mined (its volume is the ore or water taken)
    /// and the Difference replaces the body; the two volumes add up to the body's volume before (checked to 1e-9). The rock of a dig is the removed volume of the chunks
    /// minus ore and water, because the bodies are part of the solid.
    /// </summary>
    public sealed class Geology
    {
        public readonly List<Inclusion> Items = new List<Inclusion>();
        public double OreMined, WaterReleased;
        public int Breaches;
        public int Retries;                                      // bodies whose first Difference broke the volume identity and were cut again by the second route

        /// <summary> verification tolerance of the volume identity, units^3 </summary>
        public const double Tolerance = 1e-9;

        public double OreInitial => Items.Where(i => i.Kind == Mineral.Ore).Sum(i => i.Initial);
        public double OreRemaining => Items.Where(i => i.Kind == Mineral.Ore).Sum(i => i.Remaining);
        public double WaterInitial => Items.Where(i => i.Kind == Mineral.Water).Sum(i => i.Initial);

        public Inclusion Add(Mineral kind, DMesh3 mesh)
        {
            double v = Shapes.Volume(mesh);
            var inc = new Inclusion { Id = Items.Count, Kind = kind, Mesh = mesh, Initial = v, Remaining = v };
            Items.Add(inc);
            return inc;
        }

        static double Snap(double v) => Math.Round(v * 16) / 16;

        /// <summary> a body: a unit sphere scaled by (a, b, c), sheared along x by <paramref name="shear"/> * y (a tilted sheet when c is small), placed at the centre </summary>
        public static DMesh3 Body(Vector3d centre, double a, double b, double c, double shear, int sides)
        {
            DMesh3 m = Shapes.Sphere(Vector3d.Zero, 1.0, sides);
            Shapes.Transform(m, v => new Vector3d(a * v.x + shear * (b * v.y) + centre.x, b * v.y + centre.y, c * v.z + centre.z));
            return m;
        }

        /// <summary> A seeded set of <paramref name="veins"/> flat ore bodies and <paramref name="pockets"/> water pockets inside a world of the given size; the bodies keep 0.25 from the world's faces and 0.25 from each other. With <paramref name="near"/> every second body is centred near one of those points (a boring path), so that a run meets some </summary>
        public static Geology Generate(uint seed, double sx, double sy, double sz, int veins, int pockets, IList<Vector3d> near = null)
        {
            var g = new Geology();
            uint rng = seed * 2654435761u + 12345u;
            double Next() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) % 4096) / 4096.0; }
            var boxes = new List<AxisAlignedBox3d>();
            int attempts = 0;
            for (int n = 0; n < veins + pockets && attempts < 400; ++attempts) {
                bool vein = n < veins;
                double a, b, c, shear;
                if (vein) { a = Snap(1.25 + Next() * 1.5); b = Snap(0.75 + Next() * 1.0); c = Snap(0.25 + Next() * 0.25); shear = Snap((Next() - 0.5) * 1.0); }
                else { a = b = c = Snap(0.5 + Next() * 0.5); shear = 0; }
                double ext = Math.Max(a, b * (1 + Math.Abs(shear)));
                var centre = new Vector3d(Snap(ext + 0.25 + Next() * (sx - 2 * ext - 0.5)), Snap(b + 0.25 + Next() * (sy - 2 * b - 0.5)), Snap(c + 0.25 + Next() * (sz - 2 * c - 0.5)));
                if (near != null && near.Count > 0 && (attempts & 1) == 0) {
                    Vector3d h = near[(int)(Next() * near.Count) % near.Count];
                    centre = new Vector3d(Snap(h.x), Snap(h.y + (Next() - 0.5) * 1.5), Snap(h.z + (Next() - 0.5) * 1.5));
                }
                DMesh3 m = Body(centre, a, b, c, shear, vein ? 6 : 5);
                AxisAlignedBox3d bb = m.GetBounds();
                var inflated = new AxisAlignedBox3d(bb.Min - new Vector3d(0.25, 0.25, 0.25), bb.Max + new Vector3d(0.25, 0.25, 0.25));
                if (bb.Min.x < 0.25 || bb.Min.y < 0.25 || bb.Min.z < 0.25 || bb.Max.x > sx - 0.25 || bb.Max.y > sy - 0.25 || bb.Max.z > sz - 0.25) continue;
                if (boxes.Any(o => o.Intersects(inflated))) continue;
                boxes.Add(bb);
                g.Add(vein ? Mineral.Ore : Mineral.Water, m);
                ++n;
            }
            return g;
        }

        /// <summary> cuts every body the cutter reaches; the cutter is a closed mesh. A failed Boolean or a violated volume identity is reported and the body is left unchanged </summary>
        public GeologyOutcome Apply(DMesh3 cutter)
        {
            var o = new GeologyOutcome();
            AxisAlignedBox3d cb = cutter.GetBounds();
            foreach (Inclusion inc in Items) {
                if (inc.Empty || !inc.Mesh.GetBounds().Intersects(cb)) continue;
                var inter = new ExactMeshBoolean(inc.Mesh, cutter, ExactMeshBoolean.Operations.Intersection);
                var diff = new ExactMeshBoolean(inc.Mesh, cutter, ExactMeshBoolean.Operations.Difference);
                if (!inter.Compute()) { Fail(o, inc, "Intersection", inter.Status + " " + inter.Error); continue; }
                if (!diff.Compute()) { Fail(o, inc, "Difference", diff.Status + " " + diff.Error); continue; }
                double mined = inter.Result.TriangleCount == 0 ? 0 : Shapes.Volume(inter.Result);
                double left = diff.Result.TriangleCount == 0 ? 0 : Shapes.Volume(diff.Result);
                double tol = Tolerance * Math.Max(1, inc.Initial);
                if (Math.Abs(inc.Remaining - mined - left) > tol) {
                    // Difference(body, cutter) can come out with a wrong volume although it is closed and manifold (seed 3 of the script, ring 3, body 3: 1e-8 off,
                    // while Intersection, Union and Difference(cutter, body) agree with each other). The remainder is then taken as Difference(body, Intersection),
                    // which has other inputs; the identity decides again, and a second failure is an error
                    var diff2 = new ExactMeshBoolean(inc.Mesh, inter.Result, ExactMeshBoolean.Operations.Difference);
                    double left2 = diff2.Compute() ? (diff2.Result.TriangleCount == 0 ? 0 : Shapes.Volume(diff2.Result)) : double.NaN;
                    if (!(Math.Abs(inc.Remaining - mined - left2) <= tol)) { Fail(o, inc, "volume identity", $"{inc.Remaining:G12} != {mined:G12} + {left:G12} (retry {left2:G12})"); continue; }
                    diff = diff2; left = left2; ++Retries;
                }
                if (mined == 0 && diff.Result.TriangleCount == inc.Mesh.TriangleCount && left == inc.Remaining) continue;      // touched by the bounds only
                inc.Mesh = diff.Result;
                inc.Remaining = left;
                o.Changed.Add(inc.Id);
                if (inc.Kind == Mineral.Ore) { o.Ore += mined; OreMined += mined; }
                else {
                    o.Water += mined; WaterReleased += mined;
                    if (!inc.Breached) { inc.Breached = true; ++Breaches; o.NewlyBreached.Add(inc.Id); }
                }
            }
            return o;
        }

        static void Fail(GeologyOutcome o, Inclusion inc, string what, string detail)
        {
            o.Ok = false;
            o.Status = $"geology body {inc.Id}: {what} {detail}";
        }

        public string Hash() => Shapes.Hash(Items.Select(i => i.Mesh).ToArray());

        /// <summary> draw buffers of a body (positions and indices; the colour comes from the kind in the page) </summary>
        public RenderMesh Render(int id)
        {
            DMesh3 m = Items[id].Mesh;
            var pos = new List<float>(); var ind = new List<int>(); var map = new Dictionary<int, int>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                foreach (int vid in new[] { t.a, t.b, t.c }) {
                    if (!map.TryGetValue(vid, out int k)) {
                        Vector3d v = m.GetVertex(vid);
                        k = map.Count; map[vid] = k;
                        pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)v.z);
                    }
                    ind.Add(k);
                }
            }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = new float[pos.Count] };
        }
    }

    /// <summary> a scripted run: a seeded geology and a boring run through it, the ledger of rock, ore and water (Probe case "geo") </summary>
    public static class GeologyScript
    {
        public sealed class Params { public uint Seed = 7; public int Rings = 8; public int Veins = 6; public int Pockets = 4; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            var g = new GameWorld(16, 16, 8, 4);
            var bore = new TunnelBore(g, TunnelBoreScript.DefaultPath, TunnelProfile.Regular(12, 0.75), 0.125);
            g.Geo = Geology.Generate(p.Seed, 16, 16, 8, p.Veins, p.Pockets, bore.Frames.P);
            double rock = 0;
            int bad = 0;
            string firstBad = "";
            for (int i = 0; i < p.Rings && bore.Advanced < bore.Rings; ++i) {
                RingOutcome o = bore.Advance();
                if (!o.Ok || !o.ChunksSound) { ++bad; if (firstBad.Length == 0) firstBad = o.Status; }
                rock += o.Rock;
            }
            Geology geo = g.Geo;
            return $"geo bodies={geo.Items.Count} rings={bore.Advanced} bad={bad} removed={bore.Removed:G12} rock={rock:G12} ore={geo.OreMined:G12} water={geo.WaterReleased:G12} breaches={geo.Breaches} retries={geo.Retries} oreLeft={geo.OreRemaining:G12} oreInitial={geo.OreInitial:G12} chain={g.Chain:x16} out={g.WorldHash()} geoHash={geo.Hash()}" + (firstBad.Length > 0 ? " firstBad=" + firstBad : "");
        }
    }
}

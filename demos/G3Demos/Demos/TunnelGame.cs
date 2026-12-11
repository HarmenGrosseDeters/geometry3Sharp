using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class TunnelOutcome
    {
        public bool Ok = true;
        public string Status = "ok";
        public long Ms, VerifyMs;
        public double Removed;                 // volume taken out by this dig (change of the touched chunks), m^3
        public double VerifiedVolume = -1;     // sum of Volume(chunk before ∩ cutter), when verified
        public double VerifyResidual = -1;     // |removed - sum of Volume(chunk before ∩ cutter)| over the touched chunks; -1 when not verified
        public List<int> Touched = new List<int>();
        public bool Sound = true;
    }

    /// <summary>
    /// Road tunnel through a ridge (docs/design/CIVIL_CORRIDOR_DEMO.md step 2): a chunked world shaped into a ridge by two exact flank cuts,
    /// a tunnel boring machine that advances along the road axis by exact pipe cutters (12-gon, radius 1.5 m, 1 m long, 0.5 m step: the segments overlap),
    /// a lining of closed rings behind the face, and free digging with spheres (adits, cross passages). The excavated volume of every dig is the change
    /// of the touched chunk meshes, optionally checked against the Intersection of the cutter with the chunks before the dig. 1 unit = 1 m.
    /// No browser types: the same class runs natively and in the page.
    /// </summary>
    public sealed class TunnelWorld
    {
        public const double SizeX = 32, SizeY = 16, SizeZ = 12, Chunk = 4;
        public const double BoreY = 8, BoreZ = 7, Radius = 1.5, LiningInner = 1.375, SegStep = 0.5, SegLen = 1.0;
        public const int Sides = 12;

        public readonly ChunkedWorld World;
        public readonly List<DMesh3> Rings = new List<DMesh3>();
        public int Segments, Digs, Failed;      // Segments is settable for the test of the breakthrough
        public double Excavated;               // all digs, m^3
        public double BoreExcavated;           // the bore's digs only
        public double InitialVolume;
        public ulong Chain = 14695981039346656037UL;
        public readonly double BoreArea;       // area of the 12-gon of the bore (from the cutter's own vertices)
        public Func<DMesh3, bool> SoundCheck = GameWorld.IsSound;

        public TunnelWorld()
        {
            World = new ChunkedWorld(SizeX, SizeY, SizeZ, Chunk);
            // the ridge: crown 4 m wide at the top, flanks at 45 degrees; two triangular prisms along x are removed (the apex lies above the world: no coplanar contact with the top)
            var failures = new List<string>();
            World.Dig(Flank(false), true, failures);
            World.Dig(Flank(true), true, failures);
            if (failures.Count > 0) throw new InvalidOperationException("ridge cut failed: " + failures[0]);
            InitialVolume = TotalVolume();
            BoreArea = Shapes.Volume(BoreCutter(0)) / SegLen;
        }

        static DMesh3 Flank(bool right)
        {
            // polygon in (y, z), extruded along x from -1 to 33
            Vector2d[] p = right ? new[] { new Vector2d(17, 5), new Vector2d(9, 13), new Vector2d(17, 13) }
                                 : new[] { new Vector2d(-1, 5), new Vector2d(7, 13), new Vector2d(-1, 13) };
            var m = new DMesh3();
            foreach (double x in new[] { -1.0, 33.0 }) foreach (Vector2d q in p) m.AppendVertex(new Vector3d(x, q.x, q.y));
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(3, 4, 5);
            for (int i = 0; i < 3; ++i) { int j = (i + 1) % 3; m.AppendTriangle(i, j, 3 + j); m.AppendTriangle(i, 3 + j, 3 + i); }
            if (Shapes.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        public double TotalVolume() => World.Chunks.Sum(c => Shapes.Volume(c));

        /// <summary> the bore cutter of segment k: [0.5 k - 0.5, 0.5 k + 0.5], so the first one starts outside the portal face and each overlaps the one before by half its length </summary>
        public static DMesh3 BoreCutter(int k) => ComplexShapes.PrismX(BoreY, BoreZ, Radius, Sides, SegStep * k - SegStep, SegStep * k + SegStep);

        /// <summary> how far the face has advanced along x (m) </summary>
        public double Progress => SegStep * Segments;
        public bool BrokenThrough => Progress >= SizeX;

        public TunnelOutcome Advance(bool verify)
        {
            TunnelOutcome o = Dig(BoreCutter(Segments), verify);
            if (o.Ok) {
                ++Segments;
                BoreExcavated += o.Removed;
                // the ring that has fallen 1 m behind the face is lined (rings are 0.5 m long); at the far portal the last metre is lined too
                while ((Rings.Count * SegStep + 1.5 <= Progress || BrokenThrough) && Rings.Count * SegStep < SizeX) Rings.Add(Ring(Rings.Count * SegStep, Rings.Count * SegStep + SegStep));
            }
            return o;
        }

        /// <summary> a lining ring: a closed 12-gon tube from radius <see cref="LiningInner"/> to <see cref="Radius"/>, x0 to x1 </summary>
        public static DMesh3 Ring(double x0, double x1)
        {
            var m = new DMesh3();
            // the tube from the two prisms' side walls and the annulus caps: built directly from the polygon rings
            var vo = new int[Sides, 2]; var vi = new int[Sides, 2];
            for (int i = 0; i < Sides; ++i) {
                Vector2d c = Shapes.Circle((double)i / Sides);
                for (int e = 0; e < 2; ++e) {
                    double x = e == 0 ? x0 : x1;
                    vo[i, e] = m.AppendVertex(new Vector3d(x, BoreY + Radius * c.x, BoreZ + Radius * c.y));
                    vi[i, e] = m.AppendVertex(new Vector3d(x, BoreY + LiningInner * c.x, BoreZ + LiningInner * c.y));
                }
            }
            for (int i = 0; i < Sides; ++i) {
                int j = (i + 1) % Sides;
                m.AppendTriangle(vo[i, 0], vo[j, 0], vo[j, 1]); m.AppendTriangle(vo[i, 0], vo[j, 1], vo[i, 1]);       // outer wall
                m.AppendTriangle(vi[i, 0], vi[j, 1], vi[j, 0]); m.AppendTriangle(vi[i, 0], vi[i, 1], vi[j, 1]);       // inner wall
                m.AppendTriangle(vo[i, 0], vi[j, 0], vo[j, 0]); m.AppendTriangle(vo[i, 0], vi[i, 0], vi[j, 0]);       // cap at x0
                m.AppendTriangle(vo[i, 1], vo[j, 1], vi[j, 1]); m.AppendTriangle(vo[i, 1], vi[j, 1], vi[i, 1]);       // cap at x1
            }
            if (Shapes.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        public static DMesh3 SphereCutter(Vector3d p) => Shapes.Sphere(new Vector3d(GameWorld.Snap(p.x), GameWorld.Snap(p.y), GameWorld.Snap(p.z)), 1.0, 10);

        public TunnelOutcome DigSphere(Vector3d p, bool verify) => Dig(SphereCutter(p), verify);

        /// <summary> a dig with any cutter (the sphere and the bore go through here); a failed Boolean is counted and reported, the chunk stays unchanged </summary>
        public TunnelOutcome Dig(DMesh3 cutter, bool verify)
        {
            var o = new TunnelOutcome();
            List<int> overlap = World.Overlapping(cutter.GetBounds());
            double before = overlap.Sum(i => Shapes.Volume(World.Chunks[i]));
            DMesh3[] old = verify ? overlap.Select(i => World.Chunks[i]).ToArray() : null;
            var failures = new List<string>();
            var sw = Stopwatch.StartNew();
            o.Touched = World.Dig(cutter, true, failures);
            o.Ms = sw.ElapsedMilliseconds;
            ++Digs;
            if (failures.Count > 0) { ++Failed; o.Ok = false; o.Status = failures[0]; }
            double after = o.Touched.Sum(i => Shapes.Volume(World.Chunks[i]));
            o.Removed = before - after;
            Excavated += o.Removed;
            foreach (int idx in o.Touched) {
                DMesh3 m = World.Chunks[idx];
                if (!SoundCheck(m)) o.Sound = false;
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    for (int a = 0; a < 3; ++a) { Chain ^= (ulong)BitConverter.DoubleToInt64Bits(v[a]); Chain *= 1099511628211UL; }
                }
            }
            if (verify && o.Ok) {
                var sv = Stopwatch.StartNew();
                double inside = 0;
                foreach (DMesh3 c in old) {
                    var eb = new ExactMeshBoolean(c, cutter, ExactMeshBoolean.Operations.Intersection);
                    if (eb.Compute()) inside += Shapes.Volume(eb.Result);
                    else { o.Status = "verify: " + eb.Status; inside = double.NaN; break; }
                }
                o.VerifiedVolume = inside;
                o.VerifyResidual = Math.Abs(o.Removed - inside);
                o.VerifyMs = sv.ElapsedMilliseconds;
            }
            if (o.Ok) o.Status = o.Touched.Count == 0 ? "no chunk touched" : o.Sound ? "ok" : "chunk not closed or not manifold";
            return o;
        }

        public RenderMesh Render(int idx)
        {
            DMesh3 m = World.Chunks[idx];
            List<int> tris = World.VisibleTriangles(idx);
            var map = new Dictionary<int, int>();
            var pos = new List<float>(); var col = new List<float>(); var ind = new List<int>(tris.Count * 3);
            int Vtx(int vid)
            {
                if (map.TryGetValue(vid, out int k)) return k;
                Vector3d v = m.GetVertex(vid);
                k = map.Count; map[vid] = k;
                pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)v.z);
                var (r, g, b) = GameWorld.Stratum(v.z);
                col.Add(r); col.Add(g); col.Add(b);
                return k;
            }
            foreach (int tid in tris) { Index3i t = m.GetTriangle(tid); ind.Add(Vtx(t.a)); ind.Add(Vtx(t.b)); ind.Add(Vtx(t.c)); }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray() };
        }

        public RenderMesh RenderRing(int i) => RenderMesh.OfVertexColored(Rings[i], v => (0.80f, 0.80f, 0.84f));
    }

    /// <summary> a scripted tunnel run for the browser check and the native host: advance the bore, with cross-passage spheres on the way </summary>
    public static class TunnelScript
    {
        public sealed class Params { public int Advance = 12; public bool Verify = true; public bool Digs = true; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            var w = new TunnelWorld();
            double resid = 0; int unsound = 0;
            var ms = new List<long>();
            for (int i = 0; i < p.Advance; ++i) {
                TunnelOutcome o = w.Advance(p.Verify);
                ms.Add(o.Ms);
                if (!o.Ok || !o.Sound) ++unsound;
                if (o.VerifyResidual > resid) resid = o.VerifyResidual;
                if (p.Digs && i % 4 == 3) {
                    // a cross passage: a sphere beside the bore at a dyadic position
                    TunnelOutcome s = w.DigSphere(new Vector3d(w.Progress - 1.5, i % 8 == 3 ? 6.5 : 9.5, 7), p.Verify);
                    ms.Add(s.Ms);
                    if (!s.Ok || !s.Sound) ++unsound;
                    if (s.VerifyResidual > resid) resid = s.VerifyResidual;
                }
            }
            var sorted = ms.OrderBy(v => v).ToList();
            return $"tunnel segments={w.Segments} digs={w.Digs} failed={w.Failed} unsound={unsound} rings={w.Rings.Count} excavated={w.Excavated:G10} bore={w.BoreExcavated:G10} resid={resid:E1} median={(sorted.Count > 0 ? sorted[sorted.Count / 2] : 0)} tris={w.World.TriangleCount} chain={w.Chain:x16} out={Shapes.Hash(w.World.Chunks)}";
        }
    }
}

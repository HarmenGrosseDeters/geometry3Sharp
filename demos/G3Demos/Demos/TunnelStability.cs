using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary> a roof the thickness check flags: a connected group of thin ceiling triangles and the block of rock that falls </summary>
    public sealed class Overhang
    {
        public readonly List<(Vector3d a, Vector3d b, Vector3d c)> Triangles = new List<(Vector3d, Vector3d, Vector3d)>();
        public double MinThickness = double.MaxValue;
        public AxisAlignedBox3d Block;                          // the box that collapses: the footprint of the flagged triangles (outward to 1/16) from just below the lowest ceiling point to the roof's upper surface
    }

    public sealed class CollapseOutcome
    {
        public bool Ok;
        public string Status = "";
        public double Volume;                                   // the rock that fell (chunks' change)
        public double RubbleVolume;                             // volume of the rubble meshes (equals Volume)
        public List<DMesh3> Rubble = new List<DMesh3>();
        public int Digs;
        public List<int> Touched = new List<int>();             // the chunks that changed
        public List<int> GeoChanged = new List<int>();
    }

    /// <summary>
    /// Stability of a dug world (docs/design/TUNNEL_DIGGER_GAME.md section 4d, roadmap item 3). The thickness check measures the vertical roof thickness above every
    /// ceiling face of the drawn surface (a face that looks down, normal z below -0.5): the distance up to the next face of the surface. The hidden seam faces between
    /// chunks are left out, so a roof that spans chunks is measured as one. A roof thinner than the limit is flagged; flagged faces whose plan bounding boxes touch
    /// form an <see cref="Overhang"/>. The collapse is one exact Boolean difference: the block above the footprint is cut from the world like a dig (one Boolean per
    /// touched chunk) and the rubble is the Intersection of the chunk before with the block, so the volume that fell is known exactly and equals what the world lost.
    /// The thickness uses only + - * / (no trigonometry), so flags and blocks are the same bits natively and in the browser.
    /// </summary>
    public static class Stability
    {
        struct Tri { public Vector3d A, B, C; public double Nz; }

        /// <summary> the drawn surface of the whole world: the visible triangles of every chunk </summary>
        static List<Tri> Surface(ChunkedWorld w)
        {
            var list = new List<Tri>();
            for (int i = 0; i < w.Chunks.Length; ++i) {
                DMesh3 m = w.Chunks[i];
                foreach (int tid in w.VisibleTriangles(i)) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                    double nz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);      // z of the (unnormalized) normal: the signed area of the projection; sign decides up or down
                    list.Add(new Tri { A = a, B = b, C = c, Nz = nz });
                }
            }
            return list;
        }

        static double Area(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d u = b - a, v = c - a;
            Vector3d n = new Vector3d(u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x);
            return Math.Sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        }

        /// <summary> z of the plane of the triangle at (x, y), with the barycentric inclusion test; NaN if (x, y) is outside or the triangle is vertical </summary>
        static double ZAt(Tri t, double x, double y)
        {
            double d = (t.B.y - t.C.y) * (t.A.x - t.C.x) + (t.C.x - t.B.x) * (t.A.y - t.C.y);
            if (d == 0) return double.NaN;
            double l1 = ((t.B.y - t.C.y) * (x - t.C.x) + (t.C.x - t.B.x) * (y - t.C.y)) / d;
            double l2 = ((t.C.y - t.A.y) * (x - t.C.x) + (t.A.x - t.C.x) * (y - t.C.y)) / d;
            double l3 = 1 - l1 - l2;
            if (l1 < 0 || l2 < 0 || l3 < 0) return double.NaN;
            return l1 * t.A.z + l2 * t.B.z + l3 * t.C.z;
        }

        /// <summary> the flagged roofs: ceiling faces whose vertical thickness is below <paramref name="minThickness"/> </summary>
        public static List<Overhang> Find(ChunkedWorld w, double minThickness)
        {
            List<Tri> surf = Surface(w);
            double span = Math.Max(w.Nx * w.Cx, Math.Max(w.Ny * w.Cy, w.Nz * w.Cz));       // the tolerances follow the world's size
            double minArea = 4e-7 * span * span, eps = 1e-9 * span / 16;
            var flagged = new List<(Tri t, double thick, double top)>();
            foreach (Tri t in surf) {
                if (t.Nz >= 0 || (t.A.z == 0 && t.B.z == 0 && t.C.z == 0)) continue;    // the world's bottom face looks down too, but it is not a roof
                                                             // a ceiling looks down: its projected orientation is clockwise
                double area = Area(t.A, t.B, t.C);
                if (area < minArea || -t.Nz / area < 0.5) continue;                     // slivers (the Booleans leave some at chunk planes) have no usable orientation; a wall is steeper than 60 degrees from the horizontal
                double cx = (t.A.x + t.B.x + t.C.x) / 3, cy = (t.A.y + t.B.y + t.C.y) / 3, cz = (t.A.z + t.B.z + t.C.z) / 3;
                double best = double.MaxValue;
                foreach (Tri o in surf) {
                    if (o.Nz == 0) continue;
                    double z = ZAt(o, cx, cy);
                    if (double.IsNaN(z) || z <= cz + eps) continue;
                    if (z - cz < best) best = z - cz;
                }
                if (best != double.MaxValue && best < minThickness) flagged.Add((t, best, cz + best));
            }
            // group: flagged faces whose bounding boxes touch in plan are one roof (union-find)
            int n = flagged.Count;
            var parent = Enumerable.Range(0, n).ToArray();
            int Find(int i) { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; }
            var box = new (double x0, double y0, double x1, double y1)[n];
            for (int i = 0; i < n; ++i) {
                Tri t = flagged[i].t;
                box[i] = (Math.Min(t.A.x, Math.Min(t.B.x, t.C.x)) - eps, Math.Min(t.A.y, Math.Min(t.B.y, t.C.y)) - eps, Math.Max(t.A.x, Math.Max(t.B.x, t.C.x)) + eps, Math.Max(t.A.y, Math.Max(t.B.y, t.C.y)) + eps);
            }
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j)
                    if (box[i].x0 <= box[j].x1 && box[j].x0 <= box[i].x1 && box[i].y0 <= box[j].y1 && box[j].y0 <= box[i].y1) parent[Find(i)] = Find(j);
            var groups = new SortedDictionary<int, List<int>>();
            for (int i = 0; i < n; ++i) { int r = Find(i); if (!groups.TryGetValue(r, out var l)) groups[r] = l = new List<int>(); l.Add(i); }
            var result = new List<Overhang>();
            foreach (List<int> g in groups.Values.OrderBy(l => l[0])) {
                var o = new Overhang();
                double xmin = double.MaxValue, ymin = double.MaxValue, zmin = double.MaxValue, xmax = double.MinValue, ymax = double.MinValue, ztop = double.MinValue;
                foreach (int i in g) {
                    var f = flagged[i];
                    o.Triangles.Add((f.t.A, f.t.B, f.t.C));
                    o.MinThickness = Math.Min(o.MinThickness, f.thick);
                    foreach (Vector3d v in new[] { f.t.A, f.t.B, f.t.C }) {
                        xmin = Math.Min(xmin, v.x); xmax = Math.Max(xmax, v.x); ymin = Math.Min(ymin, v.y); ymax = Math.Max(ymax, v.y); zmin = Math.Min(zmin, v.z);
                    }
                    ztop = Math.Max(ztop, f.top);
                }
                double F(double v) => Math.Floor(v * 16) / 16;
                double C(double v) => Math.Ceiling(v * 16) / 16;
                o.Block = new AxisAlignedBox3d(new Vector3d(F(xmin), F(ymin), F(zmin) - 0.0625), new Vector3d(C(xmax), C(ymax), C(ztop)));
                result.Add(o);
            }
            return result;
        }

        /// <summary> the flagged faces of the roofs as draw buffers (positions and indices) </summary>
        public static RenderMesh RenderFlags(IEnumerable<Overhang> roofs)
        {
            var pos = new List<float>(); var ind = new List<int>();
            foreach (Overhang o in roofs)
                foreach (var t in o.Triangles)
                    foreach (Vector3d v in new[] { t.a, t.b, t.c }) { ind.Add(pos.Count / 3); pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)v.z); }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = new float[pos.Count] };
        }

        /// <summary> collapses one roof: the block is cut from the world (one exact Boolean per touched chunk, checks and hash chain as every dig) and the rubble is what the chunks lost </summary>
        public static CollapseOutcome Collapse(GameWorld g, Overhang roof)
        {
            var o = new CollapseOutcome();
            Vector3d c = roof.Block.Center, h = new Vector3d(roof.Block.Width / 2, roof.Block.Height / 2, roof.Block.Depth / 2);
            DMesh3 block = Shapes.Box(c, h, 2);
            AxisAlignedBox3d bb = block.GetBounds();
            var before = new Dictionary<int, DMesh3>();
            foreach (int idx in g.World.Overlapping(bb)) before[idx] = g.World.Chunks[idx];
            DigOutcome d = g.DigCutter(block);
            o.Digs = 1;
            o.Status = d.Status;
            o.Touched = d.Touched; o.GeoChanged = d.GeoChanged;
            if (!d.Ok || !d.ChunksSound) return o;
            foreach (int idx in d.Touched) {
                var ib = new ExactMeshBoolean(before[idx], block, ExactMeshBoolean.Operations.Intersection);
                if (!ib.Compute()) { o.Status = $"rubble of chunk {idx}: {ib.Status} {ib.Error}"; return o; }
                if (ib.Result.TriangleCount == 0) continue;
                o.Rubble.Add(ib.Result);
                o.RubbleVolume += Shapes.Volume(ib.Result);
            }
            o.Volume = d.Removed;
            o.Ok = Math.Abs(o.Volume - o.RubbleVolume) <= 1e-9 * Math.Max(1, o.Volume);
            if (!o.Ok) o.Status = $"collapse volume {o.Volume:G12} differs from the rubble {o.RubbleVolume:G12}";
            return o;
        }

        /// <summary> collapses flagged roofs one after the other, re-checking after each (a fall can leave a new thin roof), at most <paramref name="maxRounds"/> times </summary>
        public static List<CollapseOutcome> CollapseAll(GameWorld g, double minThickness, int maxRounds = 6)
        {
            var res = new List<CollapseOutcome>();
            for (int round = 0; round < maxRounds; ++round) {
                List<Overhang> roofs = Find(g.World, minThickness);
                if (roofs.Count == 0) break;
                CollapseOutcome o = Collapse(g, roofs[0]);
                res.Add(o);
                if (!o.Ok) break;
            }
            return res;
        }
    }

    /// <summary> a scripted run: a shallow tunnel under the surface, the check and the collapse (Probe case "stab") </summary>
    public static class StabilityScript
    {
        public sealed class Params { public double Limit = 1.0; public double Depth = 0.5; }

        public static string Run(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            var g = new GameWorld(16, 16, 8, 4);
            double z = 8 - p.Depth - 0.75;                          // a tunnel of radius 0.75 whose crown is Depth below the surface
            var bore = new TunnelBore(g, new[] { new Vector3d(1, 8, z), new Vector3d(5, 8, z), new Vector3d(9, 9, z), new Vector3d(13, 9, z) }, TunnelProfile.Regular(12, 0.75), 0.125, 1.0, 2);
            if (!bore.Valid) return "stab invalid: " + bore.Reason;
            int bad = 0;
            while (bore.Advanced < bore.Rings) { RingOutcome r = bore.Advance(); if (!r.Ok || !r.ChunksSound) ++bad; if (!r.Ok) break; }
            double volBefore = g.World.Chunks.Sum(Shapes.Volume);
            var flagged = Stability.Find(g.World, p.Limit);
            var outcomes = Stability.CollapseAll(g, p.Limit);
            double volAfter = g.World.Chunks.Sum(Shapes.Volume);
            double fell = outcomes.Sum(c => c.Volume);
            int notOk = outcomes.Count(c => !c.Ok);
            return $"stab rings={bore.Advanced} bad={bad} flagged={flagged.Count} minThick={(flagged.Count > 0 ? flagged.Min(f => f.MinThickness) : 0):G12} collapses={outcomes.Count} notOk={notOk} fell={fell:G12} worldDelta={volBefore - volAfter:G12} left={Stability.Find(g.World, p.Limit).Count} chain={g.Chain:x16} out={g.WorldHash()}";
        }
    }
}

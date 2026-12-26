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
    /// Stability of a dug world (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4d, roadmap item 3). The thickness check measures the vertical roof thickness above every
    /// ceiling face of the drawn surface (a face that looks down, normal z below -0.5): the distance up to the next face of the surface. The hidden seam faces between
    /// chunks are left out, so a roof that spans chunks is measured as one. A roof thinner than the limit is flagged; flagged faces whose plan bounding boxes touch
    /// form an <see cref="Overhang"/>. The collapse is one exact Boolean difference: the block above the footprint is cut from the world like a dig (one Boolean per
    /// touched chunk) and the rubble is the Intersection of the chunk before with the block, so the volume that fell is known exactly and equals what the world lost.
    /// The thickness uses only + - * / (no trigonometry), so flags and blocks are the same bits natively and in the browser.
    /// </summary>
    public static class Stability
    {
        internal struct Tri { public Vector3d A, B, C; public double Nz; }

        /// <summary>
        /// The surface of the whole world as the stability check sees it: every triangle of every chunk except the interface between two solid chunks. A triangle lying in an inner
        /// grid plane (all vertices within <see cref="PlaneTolerance"/> of it) is hidden when the faces of the neighbouring chunk in that plane cover it completely (area covered at least
        /// 1 - 1e-6); one that is only partly covered, or not at all, is a wall or roof of a cavity and stays. This replaces <see cref="ChunkedWorld.VisibleTriangles(int)"/>, whose centroid
        /// test hides a big face over a cavity that is flush with a chunk plane (the roof of such a cavity is the untouched bottom face of the chunk above, and its centroid lies in the
        /// neighbour's face around the hole), and whose exact plane test misses faces with a vertex slightly off the plane.
        /// </summary>
        internal static List<Tri> Surface(ChunkedWorld w)
        {
            var list = new List<Tri>();
            int[] n = { w.Nx, w.Ny, w.Nz };
            double[] c = { w.Cx, w.Cy, w.Cz };
            double tol = PlaneTolerance(w);
            int PlaneOf(Vector3d a, Vector3d b, Vector3d cc, out int q)
            {
                q = 0;
                for (int axis = 0; axis < 3; ++axis) {
                    double rq = Math.Round(a[axis] / c[axis]);
                    if (rq <= 0 || rq >= n[axis]) continue;
                    double p = rq * c[axis];
                    if (Math.Abs(a[axis] - p) <= tol && Math.Abs(b[axis] - p) <= tol && Math.Abs(cc[axis] - p) <= tol) { q = (int)rq; return axis; }
                }
                return -1;
            }
            for (int i = 0; i < w.Chunks.Length; ++i) {
                DMesh3 m = w.Chunks[i];
                int[] cell = { i % w.Nx, i / w.Nx % w.Ny, i / (w.Nx * w.Ny) };
                var neighbour = new Dictionary<(int, int), List<(Vector3d, Vector3d, Vector3d)>>();
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), cc = m.GetVertex(t.c);
                    int axis = PlaneOf(a, b, cc, out int q);
                    if (axis >= 0) {
                        int nbCell = q == cell[axis] + 1 ? cell[axis] + 1 : q == cell[axis] ? cell[axis] - 1 : -1;
                        if (nbCell >= 0 && nbCell < n[axis]) {
                            if (!neighbour.TryGetValue((axis, q), out var faces)) {
                                int[] nc = (int[])cell.Clone(); nc[axis] = nbCell;
                                DMesh3 nm = w.Chunks[w.Index(nc[0], nc[1], nc[2])];
                                faces = new List<(Vector3d, Vector3d, Vector3d)>();
                                foreach (int ntid in nm.TriangleIndices()) {
                                    Index3i nt = nm.GetTriangle(ntid);
                                    Vector3d na = nm.GetVertex(nt.a), nb = nm.GetVertex(nt.b), nc2 = nm.GetVertex(nt.c);
                                    if (PlaneOf(na, nb, nc2, out int nq) == axis && nq == q) faces.Add((na, nb, nc2));
                                }
                                neighbour[(axis, q)] = faces;
                            }
                            foreach (Tri piece in Uncovered(a, b, cc, faces, axis)) list.Add(piece);
                            continue;
                        }
                    }
                    double nz = (b.x - a.x) * (cc.y - a.y) - (b.y - a.y) * (cc.x - a.x);      // z of the (unnormalized) normal: the signed area of the projection; its sign is up or down
                    list.Add(new Tri { A = a, B = b, C = cc, Nz = nz });
                }
            }
            return list;
        }

        /// <summary>
        /// How far a vertex may lie off a chunk plane and still count as in it: 2^-20 (9.5e-7) of a 16 unit world, scaled with the world. The offsets seen after Booleans with skew cutters
        /// are up to 3.8e-7 (an intersection of a nearly parallel cutter edge with the plane, rounded to doubles); axis-parallel cuts round exactly and leave none. 2.5 times the largest
        /// offset seen keeps the margin small, so that a roof a hundredth of a millimetre off a plane is still a roof
        /// </summary>
        internal static double PlaneTolerance(ChunkedWorld w) => Math.Max(w.Nx * w.Cx, Math.Max(w.Ny * w.Cy, w.Nz * w.Cz)) / 16 * 9.5367431640625e-7;

        static double PolyArea(List<(double x, double y)> poly)
        {
            double pa = 0;
            for (int k = 0; k < poly.Count; ++k) { var q0 = poly[k]; var q1 = poly[(k + 1) % poly.Count]; pa += q0.x * q1.y - q1.x * q0.y; }
            return pa / 2;
        }

        /// <summary> the part of a convex polygon on the left of the directed line p0 -> p1 (<paramref name="left"/>) or on its right </summary>
        static List<(double x, double y)> ClipHalf(List<(double x, double y)> poly, (double x, double y) p0, (double x, double y) p1, bool left)
        {
            double Side((double x, double y) p) => ((p1.x - p0.x) * (p.y - p0.y) - (p1.y - p0.y) * (p.x - p0.x)) * (left ? 1 : -1);
            var next = new List<(double x, double y)>();
            for (int k = 0; k < poly.Count; ++k) {
                var s0 = poly[k]; var s1 = poly[(k + 1) % poly.Count];
                double d0 = Side(s0), d1 = Side(s1);
                if (d0 >= 0) next.Add(s0);
                if ((d0 >= 0) != (d1 >= 0)) { double u = d0 / (d0 - d1); next.Add((s0.x + (s1.x - s0.x) * u, s0.y + (s1.y - s0.y) * u)); }
            }
            return next;
        }

        /// <summary>
        /// The part of an in-plane triangle that the neighbour's faces in the same plane do not cover (the triangle itself if they do not touch it, nothing if they cover it up to
        /// 1e-6 of its area). A big face of the chunk above a cavity that is flush with the plane is then cut down to the roof over the cavity. Convex pieces, clipped by Sutherland-Hodgman
        /// against each neighbour face (the faces of a chunk do not overlap), are fanned into triangles of the original orientation; their 3D points lie on the triangle's plane.
        /// </summary>
        static List<Tri> Uncovered(Vector3d a, Vector3d b, Vector3d c, List<(Vector3d a, Vector3d b, Vector3d c)> faces, int axis)
        {
            int i = axis == 0 ? 1 : 0, j = axis == 2 ? 1 : 2;
            var tri = new List<(double x, double y)> { (a[i], a[j]), (b[i], b[j]), (c[i], c[j]) };
            double signed = PolyArea(tri);
            double nzOf(Vector3d p, Vector3d q, Vector3d r) => (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            if (signed == 0) return new List<Tri>();
            bool flip = signed < 0;
            if (flip) tri.Reverse();
            double area = Math.Abs(signed);
            double xmin = tri.Min(p => p.x), xmax = tri.Max(p => p.x), ymin = tri.Min(p => p.y), ymax = tri.Max(p => p.y);
            var pieces = new List<List<(double x, double y)>> { tri };
            bool touched = false;
            foreach (var f in faces) {
                var fp = new List<(double x, double y)> { (f.a[i], f.a[j]), (f.b[i], f.b[j]), (f.c[i], f.c[j]) };
                if (fp.Max(p => p.x) < xmin || fp.Min(p => p.x) > xmax || fp.Max(p => p.y) < ymin || fp.Min(p => p.y) > ymax) continue;
                if (PolyArea(fp) < 0) fp.Reverse();
                var next = new List<List<(double x, double y)>>();
                foreach (var piece in pieces) {
                    var rest = piece;                                   // what is left of the piece after cutting away the part on the inner side of each edge in turn
                    var outside = new List<List<(double x, double y)>>();
                    for (int e = 0; e < 3 && rest.Count >= 3; ++e) {
                        var p0 = fp[e]; var p1 = fp[(e + 1) % 3];
                        var o = ClipHalf(rest, p0, p1, false);
                        if (o.Count >= 3 && Math.Abs(PolyArea(o)) > 0) outside.Add(o);
                        rest = ClipHalf(rest, p0, p1, true);
                    }
                    if (rest.Count >= 3 && Math.Abs(PolyArea(rest)) > 0) touched = true;   // the face covers a part of this piece
                    next.AddRange(outside);
                }
                pieces = next;
                if (pieces.Count == 0) break;
            }
            double left = pieces.Sum(p => Math.Abs(PolyArea(p)));
            var result = new List<Tri>();
            if (!touched) { result.Add(new Tri { A = a, B = b, C = c, Nz = nzOf(a, b, c) }); return result; }
            if (left <= area * 1e-6) return result;
            // 3D point of a plane point: barycentric coordinates in the original triangle
            Vector3d At((double x, double y) p)
            {
                double d = (tri[1].y - tri[2].y) * (tri[0].x - tri[2].x) + (tri[2].x - tri[1].x) * (tri[0].y - tri[2].y);
                double l1 = ((tri[1].y - tri[2].y) * (p.x - tri[2].x) + (tri[2].x - tri[1].x) * (p.y - tri[2].y)) / d;
                double l2 = ((tri[2].y - tri[0].y) * (p.x - tri[2].x) + (tri[0].x - tri[2].x) * (p.y - tri[2].y)) / d;
                Vector3d v0 = flip ? c : a, v1 = b, v2 = flip ? a : c;
                return v0 * l1 + v1 * l2 + v2 * (1 - l1 - l2);
            }
            foreach (var piece in pieces) {
                if (Math.Abs(PolyArea(piece)) <= area * 1e-9) continue;
                for (int k = 1; k + 1 < piece.Count; ++k) {
                    Vector3d p0 = At(piece[0]), p1 = At(piece[k]), p2 = At(piece[k + 1]);
                    if (flip) { var tmp = p1; p1 = p2; p2 = tmp; }
                    result.Add(new Tri { A = p0, B = p1, C = p2, Nz = nzOf(p0, p1, p2) });
                }
            }
            return result;
        }

        internal static double Area(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d u = b - a, v = c - a;
            Vector3d n = new Vector3d(u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x);
            return Math.Sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        }

        /// <summary> z of the plane of the triangle at (x, y), with the barycentric inclusion test; NaN if (x, y) is outside or the triangle is vertical </summary>
        internal static double ZAt(Tri t, double x, double y)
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

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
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

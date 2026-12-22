using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The exact boundary of a Boolean of any number of closed solids and any rule, computed without the library's arrangement
    /// and classification: each solid is a signed sum of convex cells (a component that is convex, or minus one for a convex
    /// cavity, else the tetrahedra of the component's triangles with one of its vertices), the cells are clipped against each other in rational numbers, and the regions of the
    /// rule are put together by inclusion and exclusion. The result is a SurfaceFingerprint, to be compared with that of
    /// ExactMeshBoolean.ResultExactVertices without a tolerance.
    /// A solid must have the winding number 0 or 1 everywhere (IsSolid).
    /// </summary>
    public sealed class ConvexCellOracle
    {
        /// <summary> a convex polygon and the half-space N.x &lt;= D behind it (N: the primitive integer normal) </summary>
        sealed class Face
        {
            public Rat[] N; public Rat D; public List<Point> P;
            // N and D in doubles, divided by the length of N
            public Vector3d Normal; public double Offset;
        }

        /// <summary> a point, exact and in doubles (each coordinate rounded) </summary>
        sealed class Point
        {
            public readonly Rat[] E;
            public readonly Vector3d A;
            public Point(Rat[] e) { E = e; A = new Vector3d(e[0].ToDouble(), e[1].ToDouble(), e[2].ToDouble()); }
        }

        sealed class Cell
        {
            public int Weight = 1;
            public readonly List<Face> Faces = new List<Face>();

            // a box around the cell in doubles, wider than their rounding: cells whose boxes are apart are not clipped
            Vector3d low, high;

            public void SetBox()
            {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (Face f in Faces) foreach (Point p in f.P) box.Contain(p.A);
                Vector3d margin = 1e-14 * Vector3d.One * Math.Max(box.Min.Abs.Max, box.Max.Abs.Max);
                low = box.Min - margin; high = box.Max + margin;
            }

            public bool IsApartFrom(Cell o)
            {
                for (int k = 0; k < 3; ++k) if (low[k] > o.high[k] || o.low[k] > high[k]) return true;
                return false;
            }

            public Rat SixVolume()
            {
                Rat v = Rat.Zero;
                foreach (Face f in Faces)
                    for (int i = 1; i + 1 < f.P.Count; ++i) v += Dot(f.P[0].E, Cross(f.P[i].E, f.P[i + 1].E));
                return v;
            }
        }

        readonly List<List<Cell>> solids;
        // per set of solids (a bit mask) the cells of their intersection
        readonly List<Cell>[] common;

        public ConvexCellOracle(IReadOnlyList<DMesh3> meshes)
        {
            solids = meshes.Select(CellsOf).ToList();
            common = new List<Cell>[1 << solids.Count];
            for (int mask = 1; mask < common.Length; ++mask) {
                int low = 0;
                while ((mask >> low & 1) == 0) ++low;
                int rest = mask & (mask - 1);
                common[mask] = rest == 0 ? solids[low] : Intersect(common[rest], solids[low]);
            }
        }

        // six times the volume of the intersection of the solids in mask
        Rat SixVolume(int mask)
        {
            Rat v = Rat.Zero;
            if (mask != 0) foreach (Cell c in common[mask]) v = c.Weight > 0 ? v + c.SixVolume() : v - c.SixVolume();
            return v;
        }

        /// <summary> how many products of cells an oracle of these solids makes at most (its cost grows with it) </summary>
        public static long Cost(IReadOnlyList<DMesh3> meshes) => meshes.Aggregate(1L, (x, m) => x * (CellsOf(m).Count + 1));

        /// <summary> closed, embedded and with positive volume in every component: the winding number is 0 or 1 where shells do not nest </summary>
        public static bool IsSolid(DMesh3 mesh) => mesh.TriangleCount > 0 && BooleanOracle.CleanReason(mesh, true) == "" && SurfaceFingerprint.Of(mesh).SixVolume().Sign > 0;

        /// <summary> the boundary of the points x with rule(set of the solids that contain x, as a bit mask) </summary>
        public SurfaceFingerprint Boundary(Func<int, bool> rule)
        {
            var sum = new SurfaceFingerprint();
            for (int mask = 1; mask < common.Length; ++mask) {
                int coefficient = 0;
                for (int s = mask; ; s = (s - 1) & mask) {
                    if (rule(s)) coefficient += Even(mask ^ s) ? 1 : -1;
                    if (s == 0) break;
                }
                if (coefficient != 0 && common[mask].Count > 0) sum = sum.Plus(Print(common[mask], coefficient));
            }
            return sum;
        }

        /// <summary> six times the volume of the points in exactly the solids of mask </summary>
        public Rat RegionSixVolume(int mask)
        {
            Rat r = Rat.Zero;
            int free = (common.Length - 1) & ~mask;
            for (int s = free; ; s = (s - 1) & free) {
                r = Even(s) ? r + SixVolume(mask | s) : r - SixVolume(mask | s);
                if (s == 0) break;
            }
            return r;
        }

        static bool Even(int bits) { bool even = true; for (; bits != 0; bits &= bits - 1) even = !even; return even; }

        // ------------------------------------------------------------------ rational geometry

        static Rat Dot(Rat[] a, Rat[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        static Rat[] Sub(Rat[] a, Rat[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        static Rat[] Cross(Rat[] a, Rat[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        static bool SamePlane(Face a, Face b) => a.D == b.D && a.N[0] == b.N[0] && a.N[1] == b.N[1] && a.N[2] == b.N[2];
        static bool OppositePlane(Face a, Face b) => a.D == -b.D && a.N[0] == -b.N[0] && a.N[1] == -b.N[1] && a.N[2] == -b.N[2];

        // null for a triangle without area
        static Face Triangle(Point a, Point b, Point c)
        {
            Rat[] n = Cross(Sub(b.E, a.E), Sub(c.E, a.E));
            if (n.All(x => x.Sign == 0)) return null;
            BigInteger l = n[0].D * n[1].D * n[2].D;
            BigInteger[] k = n.Select(x => x.N * (l / x.D)).ToArray();
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(k[0], k[1]), k[2]);
            Rat[] normal = k.Select(x => new Rat(x / g, BigInteger.One)).ToArray();
            var f = new Face { N = normal, D = Dot(normal, a.E), P = new List<Point> { a, b, c } };
            // (scaled down first: the integers can be beyond the range of doubles)
            BigInteger most = BigInteger.Max(BigInteger.Max(BigInteger.Abs(normal[0].N), BigInteger.Abs(normal[1].N)), BigInteger.Abs(normal[2].N));
            var scaled = new Vector3d(new Rat(normal[0].N, most).ToDouble(), new Rat(normal[1].N, most).ToDouble(), new Rat(normal[2].N, most).ToDouble());
            f.Normal = scaled / scaled.Length;
            f.Offset = (f.D / new Rat(most, BigInteger.One)).ToDouble() / scaled.Length;
            return f;
        }

        // the side of p of the plane of h: by doubles where they are far from it (their error is some units in the last place of the
        // coordinates, 1e-12 of them is far above it), else exactly
        static int Side(Face h, Point p)
        {
            double d = h.Normal.Dot(p.A) - h.Offset;
            if (Math.Abs(d) > 1e-12 * (p.A.MaxAbs + Math.Abs(h.Offset))) return Math.Sign(d);
            return (Dot(h.N, p.E) - h.D).Sign;
        }

        // the part of a convex polygon in the half-space of h; null if it has no area
        static List<Point> Clip(List<Point> p, Face h)
        {
            int[] side = p.Select(x => Side(h, x)).ToArray();
            if (side.All(s => s <= 0)) return p;
            if (side.All(s => s >= 0)) return null;
            var r = new List<Point>();
            for (int i = 0; i < p.Count; ++i) {
                int j = (i + 1) % p.Count;
                if (side[i] <= 0) r.Add(p[i]);
                if (side[i] * side[j] < 0) {
                    Rat[] a = p[i].E, b = p[j].E;
                    Rat da = Dot(h.N, a) - h.D, db = Dot(h.N, b) - h.D, t = da / (da - db);
                    r.Add(new Point(new[] { a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]) }));
                }
            }
            return r.Count >= 3 ? r : null;
        }

        // null if the cells have no volume in common
        static Cell Intersect(Cell a, Cell b)
        {
            if (a.IsApartFrom(b)) return null;
            var c = new Cell { Weight = a.Weight * b.Weight };
            // (a plane that is a face of both, on the same side: the polygons of a stand for it)
            foreach (var (from, by, first) in new[] { (a, b, true), (b, a, false) })
                foreach (Face f in from.Faces) {
                    if (!first && by.Faces.Any(h => SamePlane(f, h))) continue;
                    List<Point> p = f.P;
                    foreach (Face h in by.Faces) {
                        if (OppositePlane(f, h)) return null;
                        if (SamePlane(f, h)) continue;
                        p = Clip(p, h);
                        if (p == null) break;
                    }
                    if (p != null) c.Faces.Add(new Face { N = f.N, D = f.D, P = p, Normal = f.Normal, Offset = f.Offset });
                }
            // (without a volume in common they have no face with an area left, or two opposite planes)
            if (c.Faces.Count < 4) return null;
            c.SetBox();
            return c;
        }

        static List<Cell> Intersect(List<Cell> a, List<Cell> b)
        {
            var r = new List<Cell>();
            foreach (Cell x in a)
                foreach (Cell y in b) {
                    Cell c = Intersect(x, y);
                    if (c != null) r.Add(c);
                }
            return r;
        }

        static List<Cell> CellsOf(DMesh3 mesh)
        {
            Dictionary<int, Point> at = mesh.VertexIndices().ToDictionary(v => v, v => new Point(SurfaceFingerprint.Exact(mesh.GetVertex(v))));
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            var cells = new List<Cell>();
            foreach (MeshConnectedComponents.Component part in parts) AddCells(mesh, part.Indices, at, cells);
            foreach (Cell c in cells) c.SetBox();
            return cells;
        }

        static void AddCells(DMesh3 mesh, int[] part, Dictionary<int, Point> at, List<Cell> cells)
        {
            List<Index3i> triangles = part.Select(t => mesh.GetTriangle(t)).ToList();
            List<int> vertices = triangles.SelectMany(t => t.array).Distinct().ToList();
            foreach (int sign in new[] { 1, -1 }) {
                // (a cavity is a convex cell with its triangles the other way round, subtracted)
                List<Face> faces = triangles.Select(t => sign > 0 ? Triangle(at[t.a], at[t.b], at[t.c]) : Triangle(at[t.a], at[t.c], at[t.b])).Where(f => f != null).ToList();
                if (!faces.All(f => vertices.All(v => Side(f, at[v]) <= 0))) continue;
                var whole = new Cell { Weight = sign };
                whole.Faces.AddRange(faces);
                cells.Add(whole);
                return;
            }
            Point o = at[vertices.OrderByDescending(v => mesh.GetVtxEdgeCount(v)).First()];
            foreach (Index3i t in triangles) {
                Point a = at[t.a], b = at[t.b], c = at[t.c];
                Face f = Triangle(a, b, c);
                int side = f == null ? 0 : Side(f, o);
                if (side == 0) continue;
                if (side > 0) { Point x = b; b = c; c = x; }
                var cell = new Cell { Weight = -side };
                cell.Faces.AddRange(new[] { Triangle(a, b, c), Triangle(o, b, a), Triangle(o, c, b), Triangle(o, a, c) });
                cells.Add(cell);
            }
        }

        static SurfaceFingerprint Print(List<Cell> cells, int factor)
        {
            var m = new DMesh3();
            var exact = new List<ExactPoint3>();
            int Vertex(Point point)
            {
                Rat[] p = point.E;
                BigInteger w = p[0].D * p[1].D * p[2].D;
                exact.Add(ExactPoint3.Create(p[0].N * (w / p[0].D), p[1].N * (w / p[1].D), p[2].N * (w / p[2].D), w));
                return m.AppendVertex(Vector3d.Zero);
            }
            foreach (Cell c in cells)
                for (int k = 0; k < Math.Abs(factor); ++k)
                    foreach (Face f in c.Faces)
                        for (int i = 1; i + 1 < f.P.Count; ++i) {
                            int x = Vertex(f.P[0]), y = Vertex(f.P[i]), z = Vertex(f.P[i + 1]);
                            if (c.Weight * factor > 0) m.AppendTriangle(x, y, z); else m.AppendTriangle(x, z, y);
                        }
            return SurfaceFingerprint.Of(m, exact.ToArray());
        }
    }
}

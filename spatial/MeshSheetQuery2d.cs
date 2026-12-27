using System;
using System.Collections.Generic;
using System.Numerics;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>What <see cref="MeshSheetQuery2d.Query"/> found at a plan point.</summary>
    public enum SheetQueryStatus
    {
        /// <summary>No triangle is over or under the point.</summary>
        NoHit,
        /// <summary>At least one height, and no vertical triangle at the point.</summary>
        Hit,
        /// <summary>The point lies on a wall (see <see cref="MeshSheetQuery2d"/>). Heights of other triangles are still returned.</summary>
        OnVertical
    }

    /// <summary>One height over a plan point, on one sheet.</summary>
    public struct SheetHit
    {
        /// <summary>The sheet, from 0; see <see cref="MeshSheetQuery2d"/>.</summary>
        public int SheetId;
        /// <summary>The smallest id of the triangles of this sheet that contain the point.</summary>
        public int TriangleId;
        /// <summary>Weights of the corners of <see cref="TriangleId"/>, in their order.</summary>
        public Vector3d Barycentric;
        /// <summary>z of the surface over the point.</summary>
        public double Height;
    }

    /// <summary>A wall (vertical triangle) at a plan point: the z range it covers there.</summary>
    public struct VerticalHit
    {
        public int TriangleId;
        public double MinHeight;
        public double MaxHeight;
    }

    /// <summary>
    /// All heights of a surface over a plan point (z is up, the plan is xy), for surfaces that can have several: faults, overhangs,
    /// walls, cliffs. Experimental API: names and details may change before stabilisation.
    /// <para>A wall is a triangle that is vertical: its plan projection has no area but it has area in space. A sheet is a maximal set of
    /// other triangles connected through mesh edges across which the plan orientation does not change, so walls and fold lines end a
    /// sheet; optionally a change of triangle group ends it too. Walls that are vertical only up to rounding (a rotated model) are thin
    /// triangles of either orientation, which can join the sheets above and below them: give a wall threshold then. Sheets are numbered by their smallest triangle id. A sheet can have
    /// two heights over one point (a spiral ramp). Connection is by vertex id, not by position.</para>
    /// <para>The mesh must be wound consistently (neighbours run along their shared edge in opposite directions), since sheets compare the
    /// plan orientation of neighbours: one turned triangle of a flat surface becomes a sheet of its own, and a fold between two opposite
    /// windings is not seen. Orient the mesh first (gs.MeshRepairOrientation.OrientComponents).</para>
    /// <para>A query returns one hit per point of the surface and sheet: a shared edge or vertex counts once per sheet, not once per
    /// triangle, and on a fold edge both sheets report it. Which triangles contain the point is decided exactly, without tolerance.
    /// Heights and weights are rounded; the height is within 2^-38 times the z range of the triangle plus 2^-51 times its largest
    /// |z| of the exact one.</para>
    /// <para>The mesh is copied: later changes of it are not seen. Concurrent queries with their own lists are safe.</para>
    /// </summary>
    [Experimental("G3EXP004")]
    public sealed class MeshSheetQuery2d
    {
        const int NoTriangle = -2, NoSheet = -1;

        readonly Triangle3d[] corners;
        readonly Index3i[] vertexIds;
        readonly int[] triangleIds;
        /// <summary> sheet of each entry of corners; NoSheet: a wall or without area </summary>
        readonly int[] sheets;
        readonly bool[] wall;
        /// <summary> plan orientation of each entry of corners that has a sheet </summary>
        readonly sbyte[] turns;
        readonly int[] sheetById;
        readonly TriangleQuadtree2d tree;

        /// <summary>Number of sheets; their ids are 0 to SheetCount - 1.</summary>
        public int SheetCount { get; private set; }

        /// <param name="mesh">the surface; its vertices must be finite</param>
        /// <param name="splitAtGroups">also end a sheet where the triangle group changes</param>
        /// <param name="wallNormalZ">a triangle whose unit normal has |z| up to this is a wall too; 0 (only exactly vertical ones),
        /// at least 0 and below 1. For walls that are vertical only up to rounding, at least twice the rounding step of the coordinates
        /// divided by the smallest altitude of a wall triangle: 2e-2 for millimetre coordinates and altitudes of 0.1 m, 1e-6 for
        /// turned double coordinates that were never rounded. Slopes this close to vertical become walls too.</param>
        public MeshSheetQuery2d(DMesh3 mesh, bool splitAtGroups = false, double wallNormalZ = 0)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (!(wallNormalZ >= 0 && wallNormalZ < 1)) throw new ArgumentOutOfRangeException(nameof(wallNormalZ));
            int count = mesh.TriangleCount;
            corners = new Triangle3d[count];
            vertexIds = new Index3i[count];
            triangleIds = new int[count];
            sheets = new int[count];
            wall = new bool[count];
            turns = new sbyte[count];
            sheetById = new int[mesh.MaxTriangleID];
            for (int i = 0; i < sheetById.Length; ++i) sheetById[i] = NoTriangle;

            var indexOf = new int[mesh.MaxTriangleID];
            var orientation = new int[count];
            var parent = new int[count];
            int n = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                var triangle = new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
                QuadtreeGeometry2d.Validate(triangle.V0);
                QuadtreeGeometry2d.Validate(triangle.V1);
                QuadtreeGeometry2d.Validate(triangle.V2);
                corners[n] = triangle;
                vertexIds[n] = t;
                triangleIds[n] = tid;
                indexOf[tid] = n;
                parent[n] = n;
                orientation[n] = ExactPredicates.Orient2d(XY(triangle.V0), XY(triangle.V1), XY(triangle.V2));
                wall[n] = orientation[n] == 0 ? HasSideArea(triangle) : wallNormalZ > 0 && Steep(triangle, wallNormalZ);
                // (orientation 0 from here on: not part of any sheet)
                if (wall[n]) orientation[n] = 0;
                ++n;
            }

            bool groups = splitAtGroups && mesh.HasTriangleGroups;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                int i = indexOf[et.a], j = indexOf[et.b];
                if (orientation[i] == 0 || orientation[i] != orientation[j]) continue;
                if (groups && mesh.GetTriangleGroup(et.a) != mesh.GetTriangleGroup(et.b)) continue;
                int a = Root(parent, i), b = Root(parent, j);
                if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b);
            }

            // (triangle ids ascend with the index, so the first member met of a set numbers its sheet)
            var label = new int[count];
            for (int i = 0; i < count; ++i) label[i] = NoSheet;
            int sheetCount = 0;
            for (int i = 0; i < count; ++i) {
                sheets[i] = NoSheet;
                if (orientation[i] != 0) {
                    int root = Root(parent, i);
                    if (label[root] == NoSheet) label[root] = sheetCount++;
                    sheets[i] = label[root];
                }
                sheetById[triangleIds[i]] = sheets[i];
            }
            SheetCount = sheetCount;
            for (int i = 0; i < count; ++i) turns[i] = (sbyte)orientation[i];
            tree = TriangleQuadtree2d.Over(corners);
        }

        /// <summary>The sheet of a triangle of the mesh, -1 if it is a wall or has no area.</summary>
        public int SheetOf(int triangleId)
        {
            if (triangleId < 0 || triangleId >= sheetById.Length || sheetById[triangleId] == NoTriangle)
                throw new ArgumentOutOfRangeException(nameof(triangleId));
            return sheetById[triangleId];
        }

        /// <summary>
        /// Fills <paramref name="hits"/> with the heights over <paramref name="point"/>, lowest first (then by sheet and triangle), and
        /// <paramref name="verticals"/>, if given, with the walls that contain it in the plan, by triangle id. Both lists are cleared first.
        /// </summary>
        public SheetQueryStatus Query(Vector2d point, List<SheetHit> hits, List<VerticalHit> verticals = null)
        {
            if (hits == null) throw new ArgumentNullException(nameof(hits));
            QuadtreeGeometry2d.Validate(point);
            hits.Clear();
            verticals?.Clear();

            List<int> near = scratchNear ?? (scratchNear = new List<int>());
            List<Found> found = scratchFound ?? (scratchFound = new List<Found>());
            near.Clear();
            found.Clear();
            var visitor = new Visitor { Corners = corners, Point = point, Near = near };
            tree.Traverse(ref visitor);

            bool onVertical = false;
            foreach (int i in near) {
                if (wall[i]) {
                    VerticalHit range;
                    if (WallRange(i, point, out range)) {
                        onVertical = true;
                        verticals?.Add(range);
                    }
                } else if (sheets[i] != NoSheet) {
                    Found f;
                    if (Locate(i, turns[i], point, out f)) found.Add(f);
                }
            }
            if (verticals != null) verticals.Sort(ByTriangle);

            // one hit per sheet and surface point: the lowest triangle of each
            found.Sort(ByCarrier);
            for (int k = 0; k < found.Count; ++k) {
                Found f = found[k];
                if (k > 0 && found[k - 1].SameSurfacePoint(f)) continue;
                hits.Add(Evaluate(f, point));
            }
            hits.Sort(ByHeight);
            return onVertical ? SheetQueryStatus.OnVertical : hits.Count > 0 ? SheetQueryStatus.Hit : SheetQueryStatus.NoHit;
        }

        [ThreadStatic] static List<int> scratchNear;
        [ThreadStatic] static List<Found> scratchFound;
        static readonly Comparison<Found> ByCarrier = Found.Compare;
        static readonly Comparison<VerticalHit> ByTriangle = (a, b) => a.TriangleId.CompareTo(b.TriangleId);
        static readonly Comparison<SheetHit> ByHeight = (a, b) => {
            int c = a.Height.CompareTo(b.Height);
            if (c == 0) c = a.SheetId.CompareTo(b.SheetId);
            return c != 0 ? c : a.TriangleId.CompareTo(b.TriangleId);
        };

        struct Visitor : IQuadtreeVisitor2d
        {
            internal Triangle3d[] Corners;
            internal Vector2d Point;
            internal List<int> Near;
            public bool TestRegion(AxisAlignedBox2d region) { return QuadtreeGeometry2d.NearRegion(region, Point, 0); }
            public bool Visit(int id)
            {
                ref Triangle3d t = ref Corners[id];
                if (Point.x >= Math.Min(t.V0.x, Math.Min(t.V1.x, t.V2.x)) && Point.x <= Math.Max(t.V0.x, Math.Max(t.V1.x, t.V2.x)) &&
                    Point.y >= Math.Min(t.V0.y, Math.Min(t.V1.y, t.V2.y)) && Point.y <= Math.Max(t.V0.y, Math.Max(t.V1.y, t.V2.y)))
                    Near.Add(id);
                return false;
            }
        }

        /// <summary>
        /// A triangle containing the point, and the part of the surface the point is on: a vertex (A == B), an edge (A &lt; B) or
        /// the inside of the triangle (A == -1, B its index).
        /// </summary>
        struct Found
        {
            internal int Sheet, A, B, Index;
            /// <summary> for an edge, the corner off it; for a vertex, the corner at the point; else -1 </summary>
            internal int Corner;

            internal bool SameSurfacePoint(in Found o) { return Sheet == o.Sheet && A == o.A && B == o.B; }
            internal static int Compare(Found x, Found y)
            {
                int c = x.Sheet.CompareTo(y.Sheet);
                if (c == 0) c = x.A.CompareTo(y.A);
                if (c == 0) c = x.B.CompareTo(y.B);
                return c != 0 ? c : x.Index.CompareTo(y.Index);
            }
        }

        /// <summary> Whether the triangle, of plan orientation turn (not 0), contains the point, and on which part of it. Exact. </summary>
        bool Locate(int i, int turn, Vector2d p, out Found f)
        {
            f = default(Found);
            Vector2d a = XY(corners[i].V0), b = XY(corners[i].V1), c = XY(corners[i].V2);
            int ab = ExactPredicates.Orient2d(a, b, p);
            if (ab * turn < 0) return false;
            int bc = ExactPredicates.Orient2d(b, c, p);
            if (bc * turn < 0) return false;
            int ca = ExactPredicates.Orient2d(c, a, p);
            if (ca * turn < 0) return false;

            f = new Found { Sheet = sheets[i], Index = i, A = -1, B = i, Corner = -1 };
            Index3i v = vertexIds[i];
            // (two zero sides meet in a corner; three would need a triangle without area)
            if (bc == 0 || ca == 0 || ab == 0) {
                int zeros = (bc == 0 ? 1 : 0) + (ca == 0 ? 1 : 0) + (ab == 0 ? 1 : 0);
                if (zeros == 2) {
                    f.Corner = bc != 0 ? 0 : ca != 0 ? 1 : 2;
                    f.A = f.B = v[f.Corner];
                } else {
                    f.Corner = bc == 0 ? 0 : ca == 0 ? 1 : 2;
                    int u = v[(f.Corner + 1) % 3], w = v[(f.Corner + 2) % 3];
                    f.A = Math.Min(u, w);
                    f.B = Math.Max(u, w);
                }
            }
            return true;
        }

        SheetHit Evaluate(in Found f, Vector2d p)
        {
            Triangle3d t = corners[f.Index];
            var hit = new SheetHit { SheetId = f.Sheet, TriangleId = triangleIds[f.Index] };
            var w = Vector3d.Zero;
            if (f.A >= 0 && f.A == f.B) {
                w[f.Corner] = 1;
                hit.Height = t[f.Corner].z;
            } else if (f.A >= 0) {
                int i = (f.Corner + 1) % 3, j = (f.Corner + 2) % 3;
                if (vertexIds[f.Index][i] > vertexIds[f.Index][j]) { int s = i; i = j; j = s; }
                double wi, wj;
                hit.Height = OnEdge(t[i], t[j], p, out wi, out wj);
                w[i] = wi;
                w[j] = wj;
            } else {
                w = Weights(t, p);
                double z0 = t.V0.z, height = z0 + w.y * (t.V1.z - z0) + w.z * (t.V2.z - z0);
                if (!QuadtreeGeometry2d.Finite(height)) height = w.x * z0 + w.y * t.V1.z + w.z * t.V2.z;
                hit.Height = height;
            }
            if (!QuadtreeGeometry2d.Finite(hit.Height))
                throw new ArithmeticException("The interpolated height is outside the finite double range.");
            hit.Barycentric = w;
            return hit;
        }

        /// <summary> Height and weights of a point on the plan segment a b, a != b in the plan. The same bits for both sides of an edge. </summary>
        static double OnEdge(in Vector3d a, in Vector3d b, Vector2d p, out double wa, out double wb)
        {
            double dx = b.x - a.x, dy = b.y - a.y;
            bool alongX = Math.Abs(dx) >= Math.Abs(dy);
            double from = alongX ? a.x : a.y, to = alongX ? b.x : b.y, at = alongX ? p.x : p.y, d = to - from;
            if (QuadtreeGeometry2d.Finite(d)) {
                wa = (to - at) / d;
                wb = (at - from) / d;
            } else {
                BigInteger whole = QuadtreeGeometry2d.Integer(to) - QuadtreeGeometry2d.Integer(from);
                wa = QuadtreeGeometry2d.Ratio(QuadtreeGeometry2d.Integer(to) - QuadtreeGeometry2d.Integer(at), whole);
                wb = QuadtreeGeometry2d.Ratio(QuadtreeGeometry2d.Integer(at) - QuadtreeGeometry2d.Integer(from), whole);
            }
            double z = a.z + wb * (b.z - a.z);
            return QuadtreeGeometry2d.Finite(z) ? z : wa * a.z + wb * b.z;
        }

        /// <summary> Weights of a point inside a triangle: in double where the error is small against the area, else exactly. </summary>
        static Vector3d Weights(in Triangle3d t, Vector2d p)
        {
            Vector2d a = XY(t.V0), b = XY(t.V1), c = XY(t.V2);
            double m0, m1, m2;
            double n0 = Cross(p, b, c, out m0), n1 = Cross(a, p, c, out m1), n2 = Cross(a, b, p, out m2);
            double total = n0 + n1 + n2, size = Math.Abs(total);
            // Each area has an error below 2^-51 times its m: with m <= 64 size the weights are good to 2^-42.
            if (size > 1e-250 && size < 1e300 && m0 <= 64 * size && m1 <= 64 * size && m2 <= 64 * size)
                return new Vector3d(Math.Max(0, n0 / total), Math.Max(0, n1 / total), Math.Max(0, n2 / total));
            BigInteger e0 = ExactCross(p, b, c), e1 = ExactCross(a, p, c), e2 = ExactCross(a, b, p), sum = e0 + e1 + e2;
            return new Vector3d(QuadtreeGeometry2d.Ratio(e0, sum), QuadtreeGeometry2d.Ratio(e1, sum), QuadtreeGeometry2d.Ratio(e2, sum));
        }

        static double Cross(Vector2d a, Vector2d b, Vector2d c, out double magnitude)
        {
            double left = (b.x - a.x) * (c.y - a.y), right = (b.y - a.y) * (c.x - a.x);
            magnitude = Math.Abs(left) + Math.Abs(right);
            return left - right;
        }

        static BigInteger ExactCross(Vector2d a, Vector2d b, Vector2d c)
        {
            BigInteger x = QuadtreeGeometry2d.Integer(a.x), y = QuadtreeGeometry2d.Integer(a.y);
            return (QuadtreeGeometry2d.Integer(b.x) - x) * (QuadtreeGeometry2d.Integer(c.y) - y) -
                (QuadtreeGeometry2d.Integer(b.y) - y) * (QuadtreeGeometry2d.Integer(c.x) - x);
        }

        /// <summary> The z range of a wall over a point: for a vertical one from the edges that pass over the point, else one height. </summary>
        bool WallRange(int i, Vector2d p, out VerticalHit hit)
        {
            Triangle3d t = corners[i];
            int turn = ExactPredicates.Orient2d(XY(t.V0), XY(t.V1), XY(t.V2));
            if (turn != 0) {
                Found f;
                bool over = Locate(i, turn, p, out f);
                double height = over ? Evaluate(f, p).Height : 0;
                hit = new VerticalHit { TriangleId = triangleIds[i], MinHeight = height, MaxHeight = height };
                return over;
            }
            double min = double.PositiveInfinity, max = double.NegativeInfinity;
            for (int k = 0; k < 3; ++k) {
                int u = k, w = (k + 1) % 3;
                if (vertexIds[i][u] > vertexIds[i][w]) { int s = u; u = w; w = s; }
                Vector3d a = t[u], b = t[w];
                if (!QuadtreeGeometry2d.OnSegment(p, XY(a), XY(b))) continue;
                double lo, hi, wa, wb;
                if (a.x == b.x && a.y == b.y) {
                    lo = Math.Min(a.z, b.z);
                    hi = Math.Max(a.z, b.z);
                } else {
                    lo = hi = OnEdge(a, b, p, out wa, out wb);
                }
                min = Math.Min(min, lo);
                max = Math.Max(max, hi);
            }
            hit = new VerticalHit { TriangleId = triangleIds[i], MinHeight = min, MaxHeight = max };
            if (min > max) return false;
            if (!QuadtreeGeometry2d.Finite(min) || !QuadtreeGeometry2d.Finite(max))
                throw new ArithmeticException("The interpolated height is outside the finite double range.");
            return true;
        }

        /// <summary> For a triangle whose plan projection has no area: whether it has area in space (exact). </summary>
        static bool HasSideArea(in Triangle3d t)
        {
            return ExactPredicates.Orient2d(new Vector2d(t.V0.x, t.V0.z), new Vector2d(t.V1.x, t.V1.z), new Vector2d(t.V2.x, t.V2.z)) != 0 ||
                ExactPredicates.Orient2d(new Vector2d(t.V0.y, t.V0.z), new Vector2d(t.V1.y, t.V1.z), new Vector2d(t.V2.y, t.V2.z)) != 0;
        }

        /// <summary> Whether the unit normal has |z| up to limit. Edges are divided by their largest component first. </summary>
        static bool Steep(in Triangle3d t, double limit)
        {
            Vector3d u = t.V1 - t.V0, v = t.V2 - t.V0;
            double su = Math.Max(Math.Abs(u.x), Math.Max(Math.Abs(u.y), Math.Abs(u.z)));
            double sv = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            u = new Vector3d(u.x / su, u.y / su, u.z / su);
            v = new Vector3d(v.x / sv, v.y / sv, v.z / sv);
            double x = u.y * v.z - u.z * v.y, y = u.z * v.x - u.x * v.z, z = u.x * v.y - u.y * v.x;
            return Math.Abs(z) <= limit * Math.Sqrt(x * x + y * y + z * z);
        }

        static int Root(int[] parent, int i)
        {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        }

        static Vector2d XY(in Vector3d p) { return new Vector2d(p.x, p.y); }
    }
}

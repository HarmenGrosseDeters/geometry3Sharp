using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Checks the faces of a remeshing result against its input (#2535): folded faces, a body turned inside out, and the certified two-sided Hausdorff distance. It uses the two
    /// meshes alone, so it judges the result of any tool. A closed manifold with the input's topology can still have pleats or lie far from the input; topology is not checked here.
    ///
    /// A face is folded if one of three tests says so:
    /// 1. <see cref="CrossedFaces"/>: its outline, projected along its own Newell normal, crosses itself. For a quad this is the same as "both diagonals
    ///    give two triangles of opposite orientation", so it does not depend on the first vertex; a planar dart is concave (<see cref="ConcaveQuads"/>), not folded.
    /// 2. <see cref="OpposedFaces"/>: no input triangle within one edge length of the face faces the same way (cosine above 0). The nearest triangle alone is not used:
    ///    on a wall thinner than the error of the result it can be the other side.
    /// 3. <see cref="LayeredFaces"/>: on the line through each triangle of a face along the normal of the face, within half an edge length or within one, the result has more sheets facing
    ///    one way than the input can have there. A sheet of the result lies within one edge length of the input, so the input is searched one edge further along the line
    ///    and one edge around it (25 lines). A pleat is three sheets where the input has one; on a thin wall both have one sheet each way, whichever side is nearer.
    ///    Walls of the result steeper than 60 degrees to the face are not counted (one that leans a little over its foot is met by the line), and two levels joined by one count once.
    /// On random extruded shapes the tests flag 0.6 % of 3000 results that are only displaced and find 97 % of 700 pleats; the missed ones are narrow and next to a step. Walls that pass
    /// through each other without a fold are not found (count self-intersections for that).
    /// </summary>
    public class PolyRemeshCheck
    {
        public DMesh3 Input;
        public DPolyMesh Result;
        /// <summary> the target edge length: the unit of the distances and the reach of the tests </summary>
        public double EdgeLength;
        /// <summary> whether <see cref="Hausdorff"/> is computed </summary>
        public bool ComputeDistance = true;

        // results
        public HashSet<int> CrossedFaces = new HashSet<int>(), OpposedFaces = new HashSet<int>(), LayeredFaces = new HashSet<int>();
        /// <summary> faces without an area, or with a repeated or invalid vertex </summary>
        public HashSet<int> DegenerateFaces = new HashSet<int>();
        /// <summary>
        /// the faces of test 3 with all sheets counted and the input searched only half an edge further and around: it finds more pleats where sheets of the input are close, but also flags
        /// results that are only displaced, so these faces are not counted as folded
        /// </summary>
        public HashSet<int> DoubtfulFaces = new HashSet<int>();
        public int ConcaveQuads;
        /// <summary> faces whose nearest input triangle faces the other way: a common fold test that is wrong on thin walls, for comparison only </summary>
        public int AgainstNearest;
        /// <summary> for the first layered faces: the sheets of the result facing each way / of the input, and where the sheets of the result lie along the line, in edge lengths, with the cosine of their normal </summary>
        public List<string> LayeredDetails = new List<string>();
        /// <summary> the result has another number of components with a negative volume than the input, or a total volume of the other sign (closed meshes; of an open one the sign means nothing) </summary>
        public bool InsideOut;
        /// <summary> certified upper bounds of the distances over EdgeLength; NaN if not computed or without a triangulation </summary>
        public double Hausdorff = double.NaN, HausdorffResultToInput = double.NaN, HausdorffInputToResult = double.NaN;

        public int FoldedFaces { get { return CrossedFaces.Union(OpposedFaces).Union(LayeredFaces).Count(); } }

        const double MaxDistance = 1.0;   // of a sheet of the result from the input, for test 3

        public PolyRemeshCheck(DMesh3 input, DPolyMesh result, double edgeLength) { Input = input; Result = result; EdgeLength = edgeLength; }

        /// <summary> false without two non-empty meshes with finite vertices and a positive finite EdgeLength; then nothing is checked </summary>
        public bool Compute()
        {
            CrossedFaces.Clear(); OpposedFaces.Clear(); LayeredFaces.Clear(); DegenerateFaces.Clear(); DoubtfulFaces.Clear(); LayeredDetails.Clear();
            ConcaveQuads = AgainstNearest = 0;
            InsideOut = false;
            Hausdorff = HausdorffResultToInput = HausdorffInputToResult = double.NaN;
            if (Input == null || Input.TriangleCount == 0 || Result == null || Result.FaceCount == 0 || !(EdgeLength > 0) || double.IsInfinity(EdgeLength)) return false;
            foreach (int v in Input.VertexIndices()) if (Input.GetVtxEdgeCount(v) > 0 && !Input.GetVertex(v).IsFinite) return false;
            for (int v = 0; v < Result.VertexCount; ++v) if (!Result.GetVertex(v).IsFinite) return false;

            // in a unit scale (times a power of two, so the bits of the verdict are the same at every such scale and no product or normal leaves the double range)
            DMesh3 input = Input; DPolyMesh result = Result; double edge = EdgeLength;
            int k = Exponent(edge);
            if (k != 0) {
                edge = ExactPoint3.ScaleB(edge, -k);
                input = new DMesh3(Input);
                foreach (int v in input.VertexIndices()) if (input.GetVertex(v).IsFinite) input.SetVertex(v, Scaled(input.GetVertex(v), -k));
                result = new DPolyMesh();
                for (int v = 0; v < Result.VertexCount; ++v) result.AppendVertex(Scaled(Result.GetVertex(v), -k));
                for (int f = 0; f < Result.FaceCount; ++f) result.AppendFace(Result.GetFace(f), 0);
            }

            DMesh3 tris = result.ToDMesh3(out int[] triToFace);
            CrossedFaceTest(result);
            var inTree = new DMeshAABBTree3(input, true);
            OpposedTest(input, inTree, result, edge);
            if (tris.TriangleCount == 0) return true;
            LayerTest(input, inTree, result, tris, triToFace, edge);
            if (input.IsClosed() && tris.IsClosed())
                InsideOut = NegativeComponents(input, out double volIn) != NegativeComponents(tris, out double volOut) || volIn < 0 != volOut < 0;   // (the total: a hollow body turned inside out also has one negative component)
            if (ComputeDistance) {
                HausdorffResultToInput = Certified(tris, input, edge);
                HausdorffInputToResult = Certified(input, tris, edge);
                Hausdorff = Math.Max(HausdorffResultToInput, HausdorffInputToResult);
            }
            return true;
        }

        static Vector3d Scaled(Vector3d p, int k) => new Vector3d(ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k), ExactPoint3.ScaleB(p.z, k));

        // the binary exponent of a positive finite x: x times 2^-e is in [1, 2)
        static int Exponent(double x)
        {
            int e = (int)Math.Floor(Math.Log(x, 2));
            double y = ExactPoint3.ScaleB(x, -e);   // (the logarithm can be off by one next to a power of two)
            return y >= 2 ? e + 1 : y < 1 ? e - 1 : e;
        }

        static double Certified(DMesh3 a, DMesh3 b, double edge)
        {
            var d = new MeshDeviation(a, b) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = 1e-2 * edge };
            return d.Compute() && MathUtil.IsFinite(d.HausdorffUpperBound) ? d.HausdorffUpperBound / edge : double.NaN;
        }

        // ---- test 1 ----

        void CrossedFaceTest(DPolyMesh m)
        {
            for (int f = 0; f < m.FaceCount; ++f) {
                Vector3d[] p = Local(m, f);
                Vector3d n = p == null ? Vector3d.Zero : Newell(p);
                double l = n.Length;
                if (!(l > 1e-12)) { DegenerateFaces.Add(f); continue; }
                n /= l;
                Vector3d u = Vector3d.Zero, w = Vector3d.Zero;
                Vector3d.GenerateComplementBasis(ref u, ref w, n);
                w = n.Cross(u);   // right-handed: a convex face turns left at every corner
                Vector2d[] q = p.Select(x => new Vector2d(x.Dot(u), x.Dot(w))).ToArray();
                int k = q.Length;
                bool crossed = false, concave = false;
                for (int i = 0; i < k; ++i) {
                    if (Orient(q[(i + k - 1) % k], q[i], q[(i + 1) % k]) < 0) concave = true;
                    for (int j = i + 2; j < k; ++j)
                        if ((j + 1) % k != i && Cross(q[i], q[(i + 1) % k], q[j], q[(j + 1) % k])) crossed = true;
                }
                if (crossed) { CrossedFaces.Add(f); }
                else if (concave && k == 4) ConcaveQuads++;
            }
        }

        /// <summary> the corners of face f relative to its first, divided by the largest distance; null if degenerate or invalid </summary>
        static Vector3d[] Local(DPolyMesh m, int f)
        {
            int[] fv = m.GetFace(f);
            if (fv.Length < 3 || fv.Distinct().Count() != fv.Length || fv.Any(v => v < 0 || v >= m.VertexCount)) return null;
            Vector3d o = m.GetVertex(fv[0]);
            Vector3d[] p = fv.Select(v => m.GetVertex(v) - o).ToArray();
            double s = p.Max(x => x.Length);
            if (!(s > 0)) return null;
            for (int i = 0; i < p.Length; ++i) p[i] /= s;
            return p;
        }

        static Vector3d Newell(Vector3d[] p)
        {
            Vector3d n = Vector3d.Zero;
            for (int i = 1; i + 1 < p.Length; ++i) n += (p[i] - p[0]).Cross(p[i + 1] - p[0]);
            return n;
        }

        // the noise of the projection is about 1e-16 on coordinates of size 1; a smaller determinant counts as collinear
        static double Orient(Vector2d a, Vector2d b, Vector2d c)
        {
            double d = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            return Math.Abs(d) < 1e-13 ? 0 : d;
        }

        static bool Cross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            return Orient(a, b, c) * Orient(a, b, d) < 0 && Orient(c, d, a) * Orient(c, d, b) < 0;
        }

        // ---- test 2 ----

        void OpposedTest(DMesh3 input, DMeshAABBTree3 tree, DPolyMesh m, double edge)
        {
            for (int f = 0; f < m.FaceCount; ++f) {
                Vector3d[] p = Local(m, f);
                Vector3d n = p == null ? Vector3d.Zero : Newell(p);
                if (!(n.Length > 1e-12)) continue;
                int[] fv = m.GetFace(f);
                Vector3d c = Vector3d.Zero;
                foreach (int v in fv) c += m.GetVertex(v) / fv.Length;
                tree.TriangleFilterF = null;
                int near = tree.FindNearestTriangle(c);
                if (near >= 0 && n.Dot(input.GetTriNormal(near)) < 0) AgainstNearest++;
                tree.TriangleFilterF = t => n.Dot(input.GetTriNormal(t)) > 0;
                if (tree.FindNearestTriangle(c, edge) < 0) { OpposedFaces.Add(f); }
            }
            tree.TriangleFilterF = null;
        }

        // ---- test 3 ----

        void LayerTest(DMesh3 input, DMeshAABBTree3 inTree, DPolyMesh result, DMesh3 tris, int[] triToFace, double edge)
        {
            var outTree = new DMeshAABBTree3(tris, true);
            var hits = new List<int>();
            foreach (int t in tris.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                tris.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d[] face = Local(result, triToFace[t]);   // the normal of the face: that of a sliver triangle of a slightly bent face can point anywhere
                Vector3d n = face == null ? Vector3d.Zero : Newell(face);
                double l = n.Length;
                if (!(l > 1e-12)) continue;
                n /= l;
                Vector3d p = 0.31830988 * a + 0.26794919 * b + 0.41374093 * c;   // (no round numbers: the line should not run along an edge of another sheet of a regular grid)
                bool layered = false, tight = false;
                foreach (double window in Windows) {
                    List<int> up = Sheets(tris, outTree, p, n, window * edge, 1, hits), down = Sheets(tris, outTree, p, n, window * edge, -1, hits);
                    int allSame = up.Count, allOpposite = down.Count;
                    if (allSame <= 1 && allOpposite <= 1) continue;   // the input always counts as at least one sheet each way
                    int inSame = InputSheets(input, inTree, p, n, edge, window + MaxDistance, MaxDistance, 1, hits), inOpposite = InputSheets(input, inTree, p, n, edge, window + MaxDistance, MaxDistance, -1, hits);
                    CountLevels(tris, up.Concat(down), p, n, out int same, out int opposite);
                    if (same > inSame || opposite > inOpposite) {
                        if (!layered && LayeredDetails.Count < 5)
                            LayeredDetails.Add(Note(tris, outTree, p, n, window, edge, same + "+" + opposite + "/" + inSame + "+" + inOpposite, hits));
                        layered = tight = true;
                    }
                    tight = tight || allSame > InputSheets(input, inTree, p, n, edge, window + 0.5, 0.5, 1, hits) || allOpposite > InputSheets(input, inTree, p, n, edge, window + 0.5, 0.5, -1, hits);
                }
                if (layered) { LayeredFaces.Add(triToFace[t]); }
                if (tight) { DoubtfulFaces.Add(triToFace[t]); }
            }
        }

        /// <summary>
        /// the sheets of test 3 among the triangles that the line meets. A wall steeper than 60 degrees to the face is none: one that leans a little over its foot is met by the line,
        /// though it is only displaced. Without it two levels that such a wall joins follow each other facing the same way, and they count once
        /// </summary>
        static void CountLevels(DMesh3 m, IEnumerable<int> met, Vector3d p, Vector3d n, out int same, out int opposite)
        {
            same = opposite = 0;
            int last = 0;
            bool wall = false;   // since the last sheet; without a wall between them all sheets count, also those of a flat pleat, which lie in one place in any order
            foreach (double cos in met.Select(t => { Vector3d tn = m.GetTriNormal(t); return (At: tn.Dot(m.GetTriVertex(t, 0) - p) / tn.Dot(n), Cos: tn.Dot(n)); })
                         .OrderBy(x => x.At).ThenBy(x => x.Cos).Select(x => x.Cos)) {
                if (Math.Abs(cos) <= 0.5) { wall = true; continue; }
                int side = Math.Sign(cos);
                if (!(wall && side == last)) { if (side > 0) same++; else opposite++; }
                last = side; wall = false;
            }
        }

        /// <summary> half lengths of the line of test 3 in the result, in target edges </summary>
        static readonly double[] Windows = { 0.5, 1.0 };

        static string Note(DMesh3 m, DMeshAABBTree3 tree, Vector3d p, Vector3d n, double window, double edge, string counts, List<int> hits)
        {
            var at = new List<(double At, double Cos)>();
            foreach (int side in new[] { 1, -1 })
                foreach (int t in Sheets(m, tree, p, n, window * edge, side, hits)) {
                    Vector3d tn = m.GetTriNormal(t);
                    at.Add((tn.Dot(m.GetTriVertex(t, 0) - p) / tn.Dot(n) / edge, tn.Dot(n)));
                }
            return counts + " at " + string.Join(" ", at.OrderBy(x => x.At).Select(x => string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:0.###}({1:0.0})", x.At, x.Cos)));
        }

        /// <summary>
        /// the sheets of the input that face n (side 1) or -n (side -1) near p: the most that one of the 25 lines (up to radius edges away) meets, or, if larger, the number of different sheets the
        /// lines meet together. Two hit triangles are on the same sheet if triangles facing that side connect them within the window, so a sheet that is oblique to the lines is one
        /// </summary>
        int InputSheets(DMesh3 input, DMeshAABBTree3 tree, Vector3d p, Vector3d n, double edge, double window, double radius, int side, List<int> hits)
        {
            Vector3d u = Vector3d.Zero, w = Vector3d.Zero;
            Vector3d.GenerateComplementBasis(ref u, ref w, n);
            int most = 1;
            var all = new HashSet<int>();
            for (int k = 0; k < 25; ++k) {
                double r = (k + 7) / 8 / 3.0 * radius * edge, ang = k * Math.PI / 4 + (k + 7) / 8 * 0.39;
                List<int> s = Sheets(input, tree, p + r * (Math.Cos(ang) * u + Math.Sin(ang) * w), n, window * edge, side, hits);
                most = Math.Max(most, s.Count);
                all.UnionWith(s);
            }
            int sheets = 0;
            double reach = (window * window + radius * radius) * edge * edge * (1 + 1e-9);   // the farthest a hit can be from p: a smaller ball would leave hits of one sheet unconnected
            var seen = new HashSet<int>(); var stack = new Stack<int>();
            foreach (int start in all) {
                if (side * input.GetTriNormal(start).Dot(n) <= 0.1 || !seen.Add(start)) continue;   // a wall almost along the line joins two levels and is no sheet of its own
                sheets++;
                stack.Push(start);
                while (stack.Count > 0) {
                    Index3i next = input.GetTriNeighbourTris(stack.Pop());
                    for (int k = 0; k < 3; ++k)
                        if (next[k] >= 0 && !seen.Contains(next[k]) && side * input.GetTriNormal(next[k]).Dot(n) > 0.1 && MeshQueries.TriDistanceSqr(input, next[k], p) <= reach) {
                            seen.Add(next[k]); stack.Push(next[k]);
                        }
                }
            }
            return Math.Max(most, sheets);
        }

        /// <summary>
        /// the triangles that the line p + s n, |s| at most h, meets and that face n (side 1) or -n (side -1). A line through a shared edge or vertex of neighbouring
        /// triangles meets one sheet, not two: such a hit counts once
        /// </summary>
        static List<int> Sheets(DMesh3 m, DMeshAABBTree3 tree, Vector3d p, Vector3d n, double h, int side, List<int> hits)
        {
            hits.Clear();
            tree.FindAllHitTriangles(new Ray3d(p - h * n, n), hits, 2 * h);
            var r = new List<int>(); var onEdge = new List<int>();
            foreach (int t in hits) {
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2), tn = (b - a).Cross(c - a);
                if (side * tn.Dot(n) <= 0) continue;
                Vector3d x = p + (tn.Dot(a - p) / tn.Dot(n)) * n;
                double l2 = tn.LengthSquared, inside = Math.Min((b - a).Cross(x - a).Dot(tn), Math.Min((c - b).Cross(x - b).Dot(tn), (a - c).Cross(x - c).Dot(tn))) / l2;
                if (inside < 1e-9) {
                    Index3i tv = m.GetTriangle(t);
                    if (onEdge.Any(o => { Index3i ov = m.GetTriangle(o); return tv.array.Intersect(ov.array).Any(); })) continue;
                    onEdge.Add(t);
                }
                r.Add(t);
            }
            return r;
        }

        /// <summary> how many components have a negative volume (cavities, or parts that are inside out) </summary>
        static int NegativeComponents(DMesh3 m, out double total)
        {
            total = 0;
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            int n = 0;
            foreach (var c in comps.Components) {
                Vector3d o = m.GetTriVertex(c.Indices[0], 0);
                double v = 0;
                foreach (int t in c.Indices) v += (m.GetTriVertex(t, 0) - o).Dot((m.GetTriVertex(t, 1) - o).Cross(m.GetTriVertex(t, 2) - o));
                total += v;
                if (v < 0) n++;
            }
            return n;
        }
    }
}

// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace QuadJudging
{
    /// <summary>
    /// Independent judge of a quad (or quad-dominant) remeshing result against its input (#2535). It uses only the two meshes, so every tool is judged alike.
    /// A result is <see cref="Clean"/> if it is a closed manifold with the input's components and genus, has no folded face, and its certified two-sided
    /// Hausdorff distance to the input is at most <see cref="MaxDistance"/> target edges. The face count is judged separately (<see cref="AtDensity"/>).
    ///
    /// Three fold tests, each on its own count:
    /// 1. <see cref="CrossedFaces"/>: the outline of a face, projected along its own Newell normal, crosses itself. For a quad this is the same as "both diagonals
    ///    give two triangles of opposite orientation", so it does not depend on the first vertex; a planar dart is concave (<see cref="ConcaveQuads"/>), not folded.
    /// 2. <see cref="AgainstInput"/>: no input triangle within one target edge of the face faces the same way (cosine above 0). The nearest triangle alone is not used:
    ///    on a wall thinner than the error of the result it can be the other side.
    /// 3. <see cref="LayeredTriangles"/>: on the line through each triangle of a face along the normal of the face, within half a target edge or within one, the result has more sheets facing
    ///    one way than the input can have there. A sheet of the result lies within one edge of the input (<see cref="MaxDistance"/>), so the input is searched one edge further along the line
    ///    and one edge around it (25 lines). A pleat is three sheets where the input has one; on a thin wall both have one sheet each way, whichever side is nearer.
    ///    Walls of the result steeper than 60 degrees to the face are not counted (one that leans a little over its foot is met by the line), and two levels joined by one count once.
    ///    <see cref="LayeredTight"/> counts all of them and searches the input only half an edge further and around: it finds more pleats where sheets of the input are close, but can flag a
    ///    result that is only displaced, so it is reported and is not part of Clean.
    ///
    /// Not part of Clean: a result whose walls pass through each other without a fold (its sheets are as many as the input's, only in the wrong order) shows in
    /// <see cref="SelfIntersections"/> alone, so report that count next to it.
    /// </summary>
    public class QuadJudge
    {
        public double MaxDistance = 1.0;
        public double DensityFactor = 2.0;
        public PolyMeshMetrics Metrics;
        public bool TriClosed, TopologyOk, OrientationOk, Finite, Clean, AtDensity;
        public int CrossedFaces, AgainstInput, LayeredTriangles, LayeredTight, ConcaveQuads, DegenerateFaces;
        /// <summary> the test of the first judge, for comparison: the nearest input triangle faces the other way (wrong on thin walls) </summary>
        public int AgainstNearest;
        /// <summary> the faces of test 3 without an edge that turns by more than 120 degrees within two rings: a pleat has one, so a result where this is every layered face is doubtful (on a thin wall the other side of a pleat is flagged too). Information only </summary>
        public int LayeredWithoutTurn;
        /// <summary> pairs of intersecting triangles of the triangulated result (exact predicates); information only </summary>
        public int SelfIntersections = -1;
        /// <summary> in target edges; NaN if not computed </summary>
        public double Hausdorff = double.NaN, HausdorffOutToIn = double.NaN, HausdorffInToOut = double.NaN;
        public double TargetFaces;
        /// <summary> for the first faces of test 3: sheets of the result facing each way / of the input, and where the sheets of the result lie along the line, in target edges </summary>
        public List<string> LayeredNotes = new List<string>();
        /// <summary> the faces each test flags </summary>
        public HashSet<int> CrossedFaceIds = new HashSet<int>(), AgainstInputIds = new HashSet<int>(), LayeredIds = new HashSet<int>(), LayeredTightIds = new HashSet<int>();

        public int FoldedFaces { get { return CrossedFaceIds.Union(AgainstInputIds).Union(LayeredIds).Count(); } }

        public void Compute(DMesh3 input, DPolyMesh result, double edge, bool distance = true)
        {
            Metrics = null;
            TriClosed = TopologyOk = OrientationOk = Finite = Clean = AtDensity = false;
            CrossedFaces = AgainstInput = LayeredTriangles = LayeredTight = ConcaveQuads = DegenerateFaces = AgainstNearest = LayeredWithoutTurn = 0;
            SelfIntersections = -1;
            Hausdorff = HausdorffOutToIn = HausdorffInToOut = double.NaN;
            CrossedFaceIds.Clear(); AgainstInputIds.Clear(); LayeredIds.Clear(); LayeredTightIds.Clear(); LayeredNotes.Clear();

            double area = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).y;
            TargetFaces = area / (edge * edge);
            if (result == null || result.FaceCount == 0 || !(edge > 0)) return;
            Metrics = PolyMeshMetrics.Compute(result);
            Finite = true;
            for (int v = 0; v < result.VertexCount; ++v) if (!result.GetVertex(v).IsFinite) Finite = false;
            if (!Finite) return;
            double ratio = Metrics.Faces / TargetFaces;
            AtDensity = ratio >= 1 / DensityFactor && ratio <= DensityFactor;

            var skipped = new List<int>();
            DMesh3 tris = result.ToDMesh3(out int[] triToFace, skipped);
            TriClosed = skipped.Count == 0 && tris.TriangleCount > 0 && tris.IsClosed();
            TopologyOk = ComponentEulers(input).SequenceEqual(ComponentEulers(tris));

            OrientationOk = NegativeComponents(input, out double volIn) == NegativeComponents(tris, out double volOut) && volIn < 0 == volOut < 0;   // (the total: a hollow body turned inside out also has one negative component)

            CrossedFaceTest(result);
            var inTree = new DMeshAABBTree3(input, true);
            AgainstInputTest(input, inTree, result, edge);
            LayerTest(input, inTree, result, tris, triToFace, edge);
            LayeredWithoutTurn = WithoutTurn(tris, triToFace);
            SelfIntersections = MeshRepairMetrics.SelfIntersections(tris);

            if (distance && TriClosed) {
                HausdorffOutToIn = Certified(tris, input, edge);
                HausdorffInToOut = Certified(input, tris, edge);
                Hausdorff = Math.Max(HausdorffOutToIn, HausdorffInToOut);
            }
            Clean = TriClosed && Metrics.IsManifold && Metrics.BoundaryVertices == 0 && TopologyOk && OrientationOk && FoldedFaces == 0 && DegenerateFaces == 0 && Hausdorff <= MaxDistance;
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
                if (!(l > 1e-12)) { DegenerateFaces++; continue; }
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
                if (crossed) { CrossedFaces++; CrossedFaceIds.Add(f); }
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

        void AgainstInputTest(DMesh3 input, DMeshAABBTree3 tree, DPolyMesh m, double edge)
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
                if (tree.FindNearestTriangle(c, edge) < 0) { AgainstInput++; AgainstInputIds.Add(f); }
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
                        if (!layered && LayeredNotes.Count < 5)
                            LayeredNotes.Add(Note(tris, outTree, p, n, window, edge, same + "+" + opposite + "/" + inSame + "+" + inOpposite, hits));
                        layered = tight = true;
                    }
                    tight = tight || allSame > InputSheets(input, inTree, p, n, edge, window + 0.5, 0.5, 1, hits) || allOpposite > InputSheets(input, inTree, p, n, edge, window + 0.5, 0.5, -1, hits);
                }
                if (layered) { LayeredTriangles++; LayeredIds.Add(triToFace[t]); }
                if (tight) { LayeredTight++; LayeredTightIds.Add(triToFace[t]); }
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

        int WithoutTurn(DMesh3 tris, int[] triToFace)
        {
            var near = new HashSet<int>();
            foreach (int e in tris.EdgeIndices()) {
                Index4i ei = tris.GetEdge(e);
                if (ei.d < 0 || tris.GetTriNormal(ei.c).Dot(tris.GetTriNormal(ei.d)) >= -0.5) continue;
                near.Add(ei.a); near.Add(ei.b);
            }
            for (int ring = 0; ring < 2; ++ring)
                foreach (int v in near.ToArray()) foreach (int o in tris.VtxVerticesItr(v)) near.Add(o);
            var confirmed = new HashSet<int>();
            foreach (int t in tris.TriangleIndices()) {
                Index3i tv = tris.GetTriangle(t);
                if (near.Contains(tv.a) || near.Contains(tv.b) || near.Contains(tv.c)) confirmed.Add(triToFace[t]);
            }
            return LayeredIds.Count(f => !confirmed.Contains(f));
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

        /// <summary> the Euler characteristics of the edge-connected components, sorted </summary>
        public static int[] ComponentEulers(DMesh3 m)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var r = new List<int>();
            foreach (var c in comps.Components) {
                var vs = new HashSet<int>(); var es = new HashSet<int>();
                foreach (int t in c.Indices) {
                    Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) { vs.Add(tv[k]); es.Add(te[k]); }
                }
                r.Add(vs.Count - es.Count + c.Indices.Length);
            }
            r.Sort();
            return r.ToArray();
        }

        /// <summary>
        /// Sensitivity control: copies the result, pushes up to count vertices (seeded, no two within two rings) across the opposite side of their one-ring, which folds
        /// faces there, and returns how many of these places the fold tests flag.
        /// </summary>
        public static void InjectedFolds(DMesh3 input, DPolyMesh result, double edge, int count, int seed, out int injected, out int found)
        {
            int nv = result.VertexCount;
            var faces = new List<int>[nv];
            var copy = new DPolyMesh();
            for (int v = 0; v < nv; ++v) copy.AppendVertex(result.GetVertex(v));
            for (int f = 0; f < result.FaceCount; ++f) {
                int[] fv = result.GetFace(f);
                copy.AppendFace(fv, 0);
                foreach (int v in fv) (faces[v] ?? (faces[v] = new List<int>())).Add(f);
            }
            var rnd = new Random(seed);
            var order = Enumerable.Range(0, nv).Where(v => faces[v] != null).OrderBy(v => rnd.Next()).ThenBy(v => v).ToList();
            var blocked = new HashSet<int>();   // vertices
            var places = new List<List<int>>();
            foreach (int v in order) {
                if (places.Count >= count) break;
                if (blocked.Contains(v)) continue;
                // the edge neighbour farthest away: the vertex goes past it by 60 % of that edge
                int far = -1; double best = 0;
                foreach (int f in faces[v]) {
                    int[] fv = result.GetFace(f); int i = Array.IndexOf(fv, v);
                    foreach (int o in new[] { fv[(i + 1) % fv.Length], fv[(i + fv.Length - 1) % fv.Length] }) {
                        double d = result.GetVertex(o).Distance(result.GetVertex(v));
                        if (d > best) { best = d; far = o; }
                    }
                }
                if (far < 0) continue;
                copy.SetVertex(v, result.GetVertex(v) + 1.6 * (result.GetVertex(far) - result.GetVertex(v)));
                var near = new HashSet<int> { v };
                for (int ring = 0; ring < 4; ++ring)
                    foreach (int x in near.ToArray()) foreach (int f in faces[x]) near.UnionWith(result.GetFace(f));
                blocked.UnionWith(near);
                places.Add(faces[v].Concat(faces[far]).Distinct().ToList());
            }
            var j = new QuadJudge();
            j.Compute(input, copy, edge, distance: false);
            injected = places.Count;
            found = places.Count(p => p.Any(f => j.CrossedFaceIds.Contains(f) || j.AgainstInputIds.Contains(f) || j.LayeredIds.Contains(f)));
        }
    }
}

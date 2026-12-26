using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> ExactMeshImprint (docs/internal/design/EXACT_IMPRINT.md): the guarantees G1 to G5 on procedural pairs. </summary>
    public class ExactMeshImprintTests
    {
        internal static DMesh3 Box(Vector3d c, Vector3d h, Matrix3d rot)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, h) }.Generate().MakeDMesh();
            foreach (int vid in m.VertexIndices().ToArray())
                m.SetVertex(vid, rot * m.GetVertex(vid) + c);
            return m;
        }
        internal static DMesh3 Sphere(Vector3d c, double r, int n)
        {
            var m = new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            return m;
        }
        static Matrix3d Rot() => Matrix3d.AxisAngleD(Vector3d.AxisZ, 29) * Matrix3d.AxisAngleD(Vector3d.AxisX, 17);

        // target and cutter after the similarity (exact for the powers of two)
        internal static void Pair(Similarity s, out DMesh3 target, out DMesh3 cutter)
        {
            target = Box(s.Apply(Vector3d.Zero), s.ApplyLength(1) * Vector3d.One, s.Rotation);
            cutter = Box(s.Apply(new Vector3d(0.3, 0.2, 0.1)), s.ApplyLength(0.7) * Vector3d.One, s.Rotation * Rot());
        }

        static ExactMeshImprint Run(DMesh3 target, DMesh3 cutter, Action<ExactMeshImprint> configure = null)
        {
            var imprint = new ExactMeshImprint() { Target = target, Cutter = cutter };
            configure?.Invoke(imprint);
            Assert.True(imprint.Compute(), imprint.Error);
            Assert.Equal(ExactMeshImprint.ImprintStatus.Success, imprint.Status);
            Assert.True(imprint.Result.CheckValidity(true, FailMode.ReturnOnly));
            return imprint;
        }

        static double SignedArea(DMesh3 m, int tid, int axis)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            Vector3d n = (b - a).Cross(c - a);
            return n[axis] / 2;
        }

        // G1: the target's vertices, untouched triangles and the orientation of the pieces
        internal static void AssertKeepsTarget(DMesh3 target, ExactMeshImprint imprint)
        {
            DMesh3 r = imprint.Result;
            foreach (int vid in target.VertexIndices()) {
                Assert.True(r.IsVertex(vid));
                Assert.Equal(target.GetVertex(vid), r.GetVertex(vid));
            }
            foreach (int tid in target.TriangleIndices()) {
                bool kept = r.IsTriangle(tid) && imprint.SourceTriangle[tid] == tid && r.GetTriangle(tid) == target.GetTriangle(tid);
                if (kept) continue;
                // split: every piece of it lies on the same side (its normal turns the same way)
                Vector3d n = target.GetTriNormal(tid);
                foreach (int pid in r.TriangleIndices().Where(p => imprint.SourceTriangle[p] == tid)) {
                    Assert.True(r.GetTriNormal(pid).Dot(n) > 0.99, "a piece is turned over");
                }
            }
            Assert.Equal(r.MaxTriangleID, imprint.SourceTriangle.Length);
            for (int pid = 0; pid < r.MaxTriangleID; ++pid)
                if (r.IsTriangle(pid) == false) Assert.Equal(-1, imprint.SourceTriangle[pid]);
            foreach (int pid in r.TriangleIndices()) {
                int src = imprint.SourceTriangle[pid];
                Assert.True(src >= 0 && target.IsTriangle(src));
                // the piece lies on its source (up to the rounding)
                Index3i st = target.GetTriangle(src), pt = r.GetTriangle(pid);
                Vector3d c = (r.GetVertex(pt.a) + r.GetVertex(pt.b) + r.GetVertex(pt.c)) / 3;
                double d = new DistPoint3Triangle3(c, new Triangle3d(target.GetVertex(st.a), target.GetVertex(st.b), target.GetVertex(st.c))).Get();
                Assert.True(d < 1e-6 * target.CachedBounds.DiagonalLength, "the source of a piece is not where it is: " + d);
            }
        }

        [Fact]
        public void CubeCutByTiltedCube_ClosedManifoldKeepsTheTarget()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            var imprint = Run(target, cutter);
            Assert.True(imprint.Result.TriangleCount > target.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(imprint.Result, true));
            Assert.True(imprint.Result.IsClosed());
            AssertKeepsTarget(target, imprint);
            Assert.True(imprint.CurveEdges.Count > 8);
            Assert.True(imprint.RoundingClean);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(imprint.Result));
            Assert.False(imprint.HasCracks);
            // the arrangement's pieces are the target's only (the cutter is not triangulated), and no repair edit changed their number
            Assert.Equal(imprint.Result.TriangleCount, imprint.Counts["pieces"]);
            Assert.Equal(0, imprint.Counts["rounding_edits"]);
        }

        [Fact]
        public void Disjoint_ResultIsACopy()
        {
            var target = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity);
            var cutter = Box(new Vector3d(10, 0, 0), Vector3d.One, Matrix3d.Identity);
            var imprint = Run(target, cutter);
            Assert.Equal(target.TriangleCount, imprint.Result.TriangleCount);
            Assert.Empty(imprint.CurveEdges);
            AssertKeepsTarget(target, imprint);
        }

        [Fact]
        public void InvalidInput()
        {
            Assert.False(new ExactMeshImprint().Compute());
            var bad = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity);
            bad.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            var imprint = new ExactMeshImprint() { Target = bad, Cutter = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity) };
            Assert.False(imprint.Compute());
            Assert.Equal(ExactMeshImprint.ImprintStatus.InvalidInput, imprint.Status);
            Assert.Null(imprint.Result);
        }

        // ---- invariance, reuse, determinism ----

        public static IEnumerable<object[]> Similarities() { foreach (var s in Similarity.All()) yield return new object[] { s.Name }; }

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Invariance_ExactPiecesAreTheSameUnderEverySimilarity(string name)
        {
            Similarity s = Similarity.All().First(x => x.Name == name);
            DMesh3 t0, c0, t1, c1;
            Pair(Similarity.Identity, out t0, out c0);
            Pair(s, out t1, out c1);
            var a = Run(t0, c0, i => i.SafeRounding = false);
            var b = Run(t1, c1, i => i.SafeRounding = false);
            Assert.Equal(a.Counts["pieces"], b.Counts["pieces"]);
            Assert.Equal(a.Counts["new_vertices"], b.Counts["new_vertices"]);
            Assert.Equal(a.Counts["curve_edges"], b.Counts["curve_edges"]);
            Assert.Equal(a.Result.TriangleCount, b.Result.TriangleCount);
            // scalings by a power of two are exact: the rounded vertices are the same bit for bit, scaled
            if (s.IsRotated == false && s.Translation == Vector3d.Zero && Math.Log(s.Scale, 2) % 1 == 0) {
                foreach (int v in a.Result.VertexIndices())
                    Assert.Equal(s.Apply(a.Result.GetVertex(v)), b.Result.GetVertex(v));
            }
        }

        [Fact]
        public void Reuse_ComputeTwice_SameResult_AndAfterChangingTheCutter()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            var imprint = new ExactMeshImprint() { Target = target, Cutter = cutter };
            Assert.True(imprint.Compute());
            DMesh3 first = imprint.Result;
            var edges = new HashSet<long>(imprint.CurveEdges);
            Assert.True(imprint.Compute());
            Assert.True(Same(first, imprint.Result));
            Assert.Equal(edges, imprint.CurveEdges);
            imprint.Cutter = Box(new Vector3d(5, 5, 5), Vector3d.One, Matrix3d.Identity);
            Assert.True(imprint.Compute());
            Assert.Equal(target.TriangleCount, imprint.Result.TriangleCount);
            Assert.Empty(imprint.CurveEdges);
            imprint.Cutter = cutter;
            Assert.True(imprint.Compute());
            Assert.True(Same(first, imprint.Result));
        }

        static bool Same(DMesh3 a, DMesh3 b) =>
            a.MaxVertexID == b.MaxVertexID && a.MaxTriangleID == b.MaxTriangleID
            && a.VertexIndices().All(v => b.IsVertex(v) && a.GetVertex(v) == b.GetVertex(v))
            && a.TriangleIndices().All(t => b.IsTriangle(t) && a.GetTriangle(t) == b.GetTriangle(t));

        [Fact]
        public void Determinism_SerialEqualsParallel_AndRepeatedRuns()
        {
            DMesh3 target = Sphere(Vector3d.Zero, 1, 12), cutter = Sphere(new Vector3d(0.6, 0.2, 0.1), 0.8, 12);
            var reference = Run(target, cutter);
            for (int i = 0; i < 3; ++i) {
                var again = Run(target, cutter);
                Assert.True(Same(reference.Result, again.Result));
                Assert.Equal(reference.CurveEdges, again.CurveEdges);
                Assert.Equal(reference.SourceTriangle, again.SourceTriangle);
            }
            gParallel.SerialOnThisThread = true;
            try {
                var serial = Run(target, cutter);
                Assert.True(Same(reference.Result, serial.Result));
                Assert.Equal(reference.CurveEdges, serial.CurveEdges);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        // ---- the curves are the arrangement's ----

        static string Key(ExactPoint3 p) => p.ToString();

        [Fact]
        public void CurveEdges_EqualTheArrangementsIntersectionCurves()
        {
            DMesh3 target = Sphere(Vector3d.Zero, 1, 10), cutter = Box(new Vector3d(0.3, 0.2, 0.1), new Vector3d(0.7, 0.7, 0.7), Rot());
            var imprint = Run(target, cutter, i => { i.SafeRounding = false; i.ComputeExactVertices = true; });
            var fromImprint = new HashSet<string>();
            foreach (long k in imprint.CurveEdges) {
                string a = Key(imprint.ResultExactVertices[(int)(k >> 32)]), b = Key(imprint.ResultExactVertices[(int)(k & 0xFFFFFFFF)]);
                fromImprint.Add(string.CompareOrdinal(a, b) < 0 ? a + "|" + b : b + "|" + a);
            }
            var arr = new ExactMeshArrangement(new List<DMesh3> { target, cutter }) { TriangulateMeshes = new[] { true, false } };
            arr.Compute();
            var fromArrangement = new HashSet<string>();
            foreach (long k in arr.ConstraintEdges) {
                string a = Key(arr.ToInputExact(arr.Exact((int)(k >> 32)))), b = Key(arr.ToInputExact(arr.Exact((int)(k & 0xFFFFFFFF))));
                fromArrangement.Add(string.CompareOrdinal(a, b) < 0 ? a + "|" + b : b + "|" + a);
            }
            Assert.True(fromArrangement.Count > 20);
            Assert.Equal(fromArrangement.OrderBy(x => x), fromImprint.OrderBy(x => x));
        }

        [Fact]
        public void ProjectedAreaOfThePiecesEqualsTheSourcesExactly()
        {
            // the exact vertices: the signed area projected onto the dominant plane of the source is rational and additive
            DMesh3 target = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity), cutter = Box(new Vector3d(0.3, 0.2, 0.1), new Vector3d(0.7, 0.7, 0.7), Rot());
            var imprint = Run(target, cutter, i => { i.SafeRounding = false; i.ComputeExactVertices = true; });
            var sums = new Dictionary<int, System.Numerics.BigInteger[]>();
            foreach (int pid in imprint.Result.TriangleIndices()) {
                int src = imprint.SourceTriangle[pid];
                Vector3d n = target.GetTriNormal(src);
                int axis = Math.Abs(n.x) >= Math.Abs(n.y) && Math.Abs(n.x) >= Math.Abs(n.z) ? 0 : Math.Abs(n.y) >= Math.Abs(n.z) ? 1 : 2;
                int i1 = (axis + 1) % 3, i2 = (axis + 2) % 3;
                Index3i t = imprint.Result.GetTriangle(pid);
                var v = new[] { imprint.ResultExactVertices[t.a], imprint.ResultExactVertices[t.b], imprint.ResultExactVertices[t.c] };
                // twice the area as a fraction over the product of the denominators: sum with a common denominator of all
                System.Numerics.BigInteger Det(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
                {
                    // (b - a) x (c - a) on coordinates i1, i2, each p = (X/W): multiply through by wa*wb*wc
                    System.Numerics.BigInteger wa = a.W, wb = b.W, wc = c.W;
                    System.Numerics.BigInteger b1 = b[i1] * wa - a[i1] * wb, b2 = b[i2] * wa - a[i2] * wb, c1 = c[i1] * wa - a[i1] * wc, c2 = c[i2] * wa - a[i2] * wc;
                    // = (wa*wb) (b-a)_1 ... : (b-a)_1 = b1 / (wa wb), (c-a)_1 = c1 / (wa wc): det = (b1 c2 - b2 c1) / (wa^2 wb wc)
                    return (b1 * c2 - b2 * c1);
                }
                // normalize to a rational (num, den) and add exactly
                var num = Det(v[0], v[1], v[2]);
                var den = v[0].W * v[0].W * v[1].W * v[2].W;
                if (sums.TryGetValue(src, out var acc) == false) { sums[src] = new[] { num, den }; continue; }
                acc[0] = acc[0] * den + num * acc[1];
                acc[1] = acc[1] * den;
            }
            foreach (var kv in sums) {
                Index3i t = target.GetTriangle(kv.Key);
                Vector3d a = target.GetVertex(t.a), b = target.GetVertex(t.b), c = target.GetVertex(t.c);
                Vector3d n = target.GetTriNormal(kv.Key);
                int axis = Math.Abs(n.x) >= Math.Abs(n.y) && Math.Abs(n.x) >= Math.Abs(n.z) ? 0 : Math.Abs(n.y) >= Math.Abs(n.z) ? 1 : 2;
                int i1 = (axis + 1) % 3, i2 = (axis + 2) % 3;
                double det = (b[i1] - a[i1]) * (c[i2] - a[i2]) - (b[i2] - a[i2]) * (c[i1] - a[i1]);
                // the sum equals det exactly: num / den == det (det is a double, exactly representable here: box corners)
                var d = new System.Numerics.BigInteger(det);
                Assert.Equal(d * kv.Value[1], kv.Value[0]);
            }
            Assert.True(sums.Count > 4);
        }

        // ---- topology cases ----

        static DMesh3 Grid(int n, double size, double z = 0)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.AppendVertex(new Vector3d(i * size / n - size / 2, j * size / n - size / 2, z));
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
                int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
            }
            return m;
        }

        static List<Vector3d> BoundaryPositions(DMesh3 m)
        {
            var set = new HashSet<Vector3d>();
            foreach (int eid in m.BoundaryEdgeIndices()) { Index2i ev = m.GetEdgeV(eid); set.Add(m.GetVertex(ev.a)); set.Add(m.GetVertex(ev.b)); }
            return set.OrderBy(v => v.x).ThenBy(v => v.y).ThenBy(v => v.z).ToList();
        }

        [Fact]
        public void OpenTarget_BoundaryLoopsKept_CutterOpenToo()
        {
            DMesh3 target = Grid(6, 4);
            // an open cutter: a vertical strip (two triangles) crossing the plate, and a self-intersecting pair of them
            var cutter = new DMesh3();
            foreach (var p in new[] { new Vector3d(-1.3, -2.7, -1), new Vector3d(1.7, -2.2, -1), new Vector3d(1.7, 2.9, 1), new Vector3d(-1.3, 2.4, 1) }) cutter.AppendVertex(p);
            cutter.AppendTriangle(0, 1, 2); cutter.AppendTriangle(0, 2, 3);
            var crossing = new DMesh3(cutter);
            MeshTransforms.Rotate(crossing, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 40));
            MeshEditor.Append(cutter, crossing);
            var imprint = Run(target, cutter);
            Assert.True(imprint.Result.TriangleCount > target.TriangleCount);
            Assert.Equal(BoundaryPositions(target), BoundaryPositions(imprint.Result));
            Assert.Equal(target.BoundaryEdgeIndices().Count(), imprint.Result.BoundaryEdgeIndices().Count() - SplitBoundaryEdges(target, imprint));
            AssertKeepsTarget(target, imprint);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(imprint.Result));
            Assert.NotEmpty(imprint.CurveEdges);
        }

        // boundary edges of the target that a curve ends on are split: the result has that many more
        static int SplitBoundaryEdges(DMesh3 target, ExactMeshImprint imprint)
        {
            int extra = 0;
            foreach (int eid in target.BoundaryEdgeIndices()) {
                Index2i ev = target.GetEdgeV(eid);
                Vector3d a = target.GetVertex(ev.a), b = target.GetVertex(ev.b);
                int onEdge = imprint.Result.VertexIndices().Count(v => v >= target.MaxVertexID && new Segment3d(a, b).DistanceSquared(imprint.Result.GetVertex(v)) < 1e-20);
                extra += onEdge;
            }
            return extra;
        }

        [Fact]
        public void UnweldedSeam_StaysASeam()
        {
            // two triangles side by side with duplicated vertices along their common edge (a seam), crossed by a cutter
            var target = new DMesh3();
            int a0 = target.AppendVertex(new Vector3d(0, 0, 0)), b0 = target.AppendVertex(new Vector3d(2, 0, 0)), c0 = target.AppendVertex(new Vector3d(0, 2, 0));
            int a1 = target.AppendVertex(new Vector3d(2, 0, 0)), b1 = target.AppendVertex(new Vector3d(0, 2, 0)), c1 = target.AppendVertex(new Vector3d(2, 2, 0));
            target.AppendTriangle(a0, b0, c0); target.AppendTriangle(a1, c1, b1);
            var cutter = Box(new Vector3d(1, 1, 0), new Vector3d(0.3, 0.3, 1), Matrix3d.Identity);
            var imprint = Run(target, cutter);
            // the seam is still two boundary edges at every point: the mesh stays two sheets that touch
            Assert.True(imprint.Result.TriangleCount > 2);
            int seamVertices = imprint.Result.VertexIndices().Count(v => Math.Abs(imprint.Result.GetVertex(v).x + imprint.Result.GetVertex(v).y - 2) < 1e-12);
            // each new vertex on the seam exists twice (once per sheet): the number is even
            Assert.Equal(0, seamVertices % 2);
            // no edge is shared across the seam: every edge between pieces of different source triangles is... none (the sources are the two sheets)
            foreach (int eid in imprint.Result.EdgeIndices()) {
                Index2i et = imprint.Result.GetEdgeT(eid);
                if (et.b < 0) continue;
                Assert.Equal(imprint.SourceTriangle[et.a], imprint.SourceTriangle[et.b]);
            }
            Assert.True(imprint.Result.BoundaryEdgeIndices().Count() >= 4);
            AssertKeepsTarget(target, imprint);
        }

        [Fact]
        public void TriangleGroups_AreCopiedToThePieces()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            target.EnableTriangleGroups();
            foreach (int t in target.TriangleIndices()) target.SetTriangleGroup(t, 100 + t % 7);
            var imprint = Run(target, cutter);
            Assert.True(imprint.Result.HasTriangleGroups);
            foreach (int p in imprint.Result.TriangleIndices())
                Assert.Equal(target.GetTriangleGroup(imprint.SourceTriangle[p]), imprint.Result.GetTriangleGroup(p));
        }

        [Fact]
        public void DegenerateTargetTriangle_NextToACutEdge_IsKeptAndTheCrackIsCounted()
        {
            // a flat target: t1 = (u, v, x) and t2 = (v, u, y) share the edge u-v; t2 is split at w on that edge and the gap
            // closed by the degenerate triangle (v, u, w). The cutter crosses the edge: the degenerate triangle is kept, not split
            // (the crack is the documented limit), and the result is still a valid mesh with the target's vertices
            var target = new DMesh3();
            int u = target.AppendVertex(new Vector3d(0, 0, 0)), v = target.AppendVertex(new Vector3d(4, 0, 0)), x = target.AppendVertex(new Vector3d(1, 2, 0));
            int y = target.AppendVertex(new Vector3d(3, -2, 0)), w = target.AppendVertex(new Vector3d(2, 0, 0));
            int t1 = target.AppendTriangle(u, v, x), t2a = target.AppendTriangle(v, w, y), t2b = target.AppendTriangle(w, u, y), d = target.AppendTriangle(v, u, w);
            Assert.True(t1 >= 0 && t2a >= 0 && t2b >= 0 && d >= 0);
            Assert.Equal(0, target.BoundaryEdgeIndices().Count(e => target.GetEdgeV(e).a == u && target.GetEdgeV(e).b == v));
            var cutter = Box(new Vector3d(1, 0.2, 0), new Vector3d(0.3, 0.5, 1), Matrix3d.Identity);
            var imprint = Run(target, cutter);
            Assert.True(imprint.HasCracks);
            // the given degenerate triangle left a crack: the pieces touch it, so it stays refused (#3930 T2 F09)
            Assert.Equal(1, imprint.Counts["rounding_given_degenerate"]);
            Assert.False(imprint.RoundingClean);
            var strict = new ExactMeshImprint { Target = target, Cutter = cutter, StrictRounding = true };
            Assert.False(strict.Compute());
            Assert.Equal(ExactMeshImprint.ImprintStatus.RoundingNotClean, strict.Status);
            Assert.True(imprint.Counts["unsplit_degenerate_points"] > 0);
            Assert.True(imprint.Result.IsTriangle(d), "the degenerate triangle is kept");
            Assert.Equal(target.GetTriangle(d), imprint.Result.GetTriangle(d));
            AssertKeepsTarget(target, imprint);
        }

        [Fact]
        public void ContactAndCoplanar_ArePointsAndOutlines()
        {
            // a cutter vertex on a target face (contact), and a cutter face coplanar with it: both imprinted, exactly
            var target = Grid(2, 4);
            var cutter = new DMesh3();
            cutter.AppendVertex(new Vector3d(0.3, 0.3, 0)); cutter.AppendVertex(new Vector3d(2.5, 0.5, 1)); cutter.AppendVertex(new Vector3d(0.5, 2.5, 1));
            cutter.AppendTriangle(0, 1, 2);
            var touch = Run(target, cutter);
            Assert.True(touch.Result.VertexCount > target.VertexCount, "the touching vertex is a vertex of the target");
            Assert.Contains(touch.Result.VertexIndices(), v => touch.Result.GetVertex(v) == new Vector3d(0.3, 0.3, 0));
            AssertKeepsTarget(target, touch);
            var flat = new DMesh3();
            flat.AppendVertex(new Vector3d(-0.7, -0.6, 0)); flat.AppendVertex(new Vector3d(1.3, -0.9, 0)); flat.AppendVertex(new Vector3d(0.2, 1.1, 0));
            flat.AppendTriangle(0, 1, 2);
            var coplanar = Run(target, flat);
            Assert.True(coplanar.Result.TriangleCount > target.TriangleCount);
            // the outline of the flat triangle is on edges of the result
            Assert.True(coplanar.CurveEdges.Count >= 3);
            AssertKeepsTarget(target, coplanar);
        }

        [Fact]
        public void TargetTJunction_StaysATJunction_ResultIsTheTargetsTopology()
        {
            // a vertex of the target on the interior of a neighbour's edge (a crack-free T): the cutter cuts both; no new crack opens
            var target = new DMesh3();
            int a = target.AppendVertex(new Vector3d(0, 0, 0)), b = target.AppendVertex(new Vector3d(4, 0, 0)), c = target.AppendVertex(new Vector3d(0, 4, 0));
            int m = target.AppendVertex(new Vector3d(2, 0, 0)), d = target.AppendVertex(new Vector3d(2, -3, 0));
            target.AppendTriangle(a, b, c);
            target.AppendTriangle(m, d, b);          // touches the long edge a-b at m (a T-junction)
            var cutter = Box(new Vector3d(1, 0.6, 0), new Vector3d(0.4, 0.4, 1), Matrix3d.Identity);
            var imprint = Run(target, cutter);
            Assert.True(imprint.Result.TriangleCount > 2);
            AssertKeepsTarget(target, imprint);
        }

        [Fact]
        public void TargetWithASelfIntersection_IsNotRepaired_AndTheDiagnosisCountsIt()
        {
            // two crossing quads as the target, a cutter elsewhere: the target's crossing stays, counted on request
            var target = Grid(2, 4);
            var cross = Grid(2, 4);
            MeshTransforms.Rotate(cross, Vector3d.Zero, new Quaterniond(Vector3d.AxisX, 90));
            MeshEditor.Append(target, cross);
            int before = MeshRepairMetrics.SelfIntersections(target);
            Assert.True(before > 0);
            var cutter = Box(new Vector3d(1.2, 0.3, 0.2), new Vector3d(0.3, 0.3, 0.3), Matrix3d.Identity);
            var imprint = Run(target, cutter, i => i.CheckTargetSelfIntersections = true);
            Assert.Equal(before, imprint.Counts["target_self_intersections"]);
            AssertKeepsTarget(target, imprint);
            Assert.True(imprint.Result.TriangleCount > target.TriangleCount);
        }

        [Fact]
        public void BudgetCancellationAndStrictRounding()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            var budget = new ExactMeshImprint() { Target = target, Cutter = cutter, MaxPieces = 5 };
            Assert.False(budget.Compute());
            Assert.Equal(ExactMeshImprint.ImprintStatus.BudgetExceeded, budget.Status);
            Assert.Null(budget.Result);
            var cts = new System.Threading.CancellationTokenSource();
            cts.Cancel();
            var cancelled = new ExactMeshImprint() { Target = target, Cutter = cutter, Cancellation = cts.Token };
            Assert.False(cancelled.Compute());
            Assert.Equal(ExactMeshImprint.ImprintStatus.Cancelled, cancelled.Status);
        }

        [Fact]
        public void ApplyTo_ReplacesTheTarget_AndLabelCurvesNumbersThem()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            var imprint = Run(target, cutter, i => i.LabelCurves = true);
            Assert.Equal(imprint.CurveEdges.Count, imprint.CurveId.Count);
            Assert.True(imprint.CurveId.Values.Distinct().Count() >= 1);
            var copy = new DMesh3(target);
            Assert.True(imprint.ApplyTo(copy));
            Assert.True(Same(copy, imprint.Result));
            Assert.Null(ExactMeshImprint.Imprint(null, cutter));
            Assert.NotNull(ExactMeshImprint.Imprint(target, cutter));
        }

        // ---- the failures of MeshMeshCut (docs/ROBUSTNESS_SWEEP.md R6, issue 856): random closed cuts of a cube, at every scale ----

        static DMesh3 RandomCutter(Random rnd, Similarity s)
        {
            Vector3d c = new Vector3d(rnd.NextDouble() * 1.6 - 0.8, rnd.NextDouble() * 1.6 - 0.8, rnd.NextDouble() * 1.6 - 0.8);
            Vector3d h = new Vector3d(0.2 + rnd.NextDouble() * 0.6, 0.2 + rnd.NextDouble() * 0.6, 0.2 + rnd.NextDouble() * 0.6);
            Matrix3d r = Matrix3d.AxisAngleD(Vector3d.AxisZ, rnd.NextDouble() * 90) * Matrix3d.AxisAngleD(Vector3d.AxisX, rnd.NextDouble() * 90);
            return Box(s.Apply(c), s.ApplyLength(1) * h, s.Rotation * r);
        }

        [Fact]
        public void RandomClosedCutsOfACube_AreCleanAndScaleInvariant()
        {
            var rnd = new Random(856);
            var scalings = new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Millimetre,
                new Similarity("2^-24", Math.Pow(2, -24), Matrix3d.Identity, Vector3d.Zero), Similarity.RotatedUtmMillimetre };
            for (int seed = 0; seed < 40; ++seed) {
                var local = new Random(rnd.Next());
                int state = local.Next();
                long pieces = -1;
                foreach (var s in scalings) {
                    var one = new Random(state);
                    DMesh3 target = Box(s.Apply(Vector3d.Zero), s.ApplyLength(1) * Vector3d.One, s.Rotation);
                    DMesh3 cutter = RandomCutter(one, s);
                    var imprint = Run(target, cutter);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(imprint.Result, true));
                    Assert.True(imprint.Result.IsClosed(), "seed " + seed + " " + s.Name);
                    if (pieces < 0) pieces = imprint.Counts["pieces"];
                    Assert.True(imprint.Counts["pieces"] == pieces, "seed " + seed + " " + s.Name + ": " + imprint.Counts["pieces"] + " vs " + pieces);
                }
            }
        }

        [Fact]
        public void PlaneThroughATargetVertex_AndACutterVertexOnAFace_AreExact()
        {
            // the contact class that RefuseContact refuses: exact here, at every scaling
            foreach (var s in Similarity.All().Where(x => x.IsRotated == false)) {
                DMesh3 target = Box(s.Apply(Vector3d.Zero), s.ApplyLength(1) * Vector3d.One, Matrix3d.Identity);
                var cutter = new DMesh3();
                // a tetrahedron with a vertex on the face x = 1 of the cube and the rest outside
                cutter.AppendVertex(s.Apply(new Vector3d(1, 0.2, 0.3)));
                cutter.AppendVertex(s.Apply(new Vector3d(2, 0.5, 0.1)));
                cutter.AppendVertex(s.Apply(new Vector3d(2, -0.3, 0.6)));
                cutter.AppendVertex(s.Apply(new Vector3d(2.3, 0.1, -0.4)));
                foreach (var t in new[] { (0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3) }) cutter.AppendTriangle(t.Item1, t.Item2, t.Item3);
                var imprint = Run(target, cutter);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(imprint.Result, true));
                Assert.Equal(target.VertexCount + 1, imprint.Result.VertexCount);
            }
        }

        [Fact]
        public void SourceTriangle_AfterRoundingEdits_StaysRight()
        {
            // a cutter edge that passes 1e-12 from a vertex of the target: needles that the repair contracts (edits reuse and free triangle ids)
            var target = Grid(4, 4);
            var cutter = new DMesh3();
            cutter.AppendVertex(new Vector3d(-0.5, 0.5, -1)); cutter.AppendVertex(new Vector3d(0.5 + 1e-12, 0.5, 1)); cutter.AppendVertex(new Vector3d(0.5, -1.5, 0.3));
            cutter.AppendTriangle(0, 1, 2);
            var imprint = Run(target, cutter);
            AssertKeepsTarget(target, imprint);
            Assert.True(imprint.Counts["rounding_edits"] > 0, "the case must make the repair edit");
        }

        [Fact]
        public void CurveAlongATargetEdge_IsACurveEdgeWithoutASplit()
        {
            // a cutter triangle that meets the grid along one of its edges (the edge from (-1, 0, 0) to (0, 0, 0)), nothing else
            var target = Grid(4, 4);
            var cutter = new DMesh3();
            cutter.AppendVertex(new Vector3d(-1, 0, 0)); cutter.AppendVertex(new Vector3d(0, 0, 0)); cutter.AppendVertex(new Vector3d(-0.5, 0, 1));
            cutter.AppendTriangle(0, 1, 2);
            var imprint = Run(target, cutter, i => i.LabelCurves = true);
            int a = target.VertexIndices().First(v => target.GetVertex(v) == new Vector3d(-1, 0, 0)), b = target.VertexIndices().First(v => target.GetVertex(v) == new Vector3d(0, 0, 0));
            Assert.Contains(ExactMeshArrangement.EdgeKey(a, b), imprint.CurveEdges);
            Assert.Equal(imprint.CurveEdges.Count, imprint.CurveId.Count);
            Assert.Equal(target.TriangleCount, imprint.Result.TriangleCount);
        }

        [Fact]
        public void TargetVertexOnTheEdgeOfASplitTriangle_IsReused_NoDuplicateVertex()
        {
            // vertex m of one triangle lies on the long edge a-b of another; the cutter crosses the long triangle: the piece corner at m is m itself
            var target = new DMesh3();
            int a = target.AppendVertex(new Vector3d(0, 0, 0)), b = target.AppendVertex(new Vector3d(4, 0, 0)), c = target.AppendVertex(new Vector3d(0, 4, 0));
            int m = target.AppendVertex(new Vector3d(2, 0, 0)), d = target.AppendVertex(new Vector3d(2, -3, 0));
            target.AppendTriangle(a, b, c);
            target.AppendTriangle(m, d, b);
            // a cutter that passes exactly through m and across the first triangle
            var cutter = new DMesh3();
            cutter.AppendVertex(new Vector3d(2, 0, -1)); cutter.AppendVertex(new Vector3d(2, 0, 1)); cutter.AppendVertex(new Vector3d(1, 3, 0));
            cutter.AppendTriangle(0, 1, 2);
            var imprint = Run(target, cutter);
            Assert.True(imprint.Counts["target_vertex_points"] > 0);
            var positions = imprint.Result.VertexIndices().Select(v => imprint.Result.GetVertex(v)).ToList();
            Assert.Equal(positions.Count, positions.Distinct().Count());
        }

        [Fact]
        public void TargetWithHolesInItsIds_KeepsIdsAndSources()
        {
            var target = Grid(5, 4);
            // remove a few triangles and their isolated vertices so that ids have holes, then cut
            foreach (int t in new[] { 3, 17, 22 }) target.RemoveTriangle(t, true);
            Assert.True(target.MaxTriangleID > target.TriangleCount);
            var cutter = Box(new Vector3d(0.1, 0.2, 0), new Vector3d(1.1, 0.9, 1), Rot());
            var imprint = Run(target, cutter);
            AssertKeepsTarget(target, imprint);
            Assert.Equal(BoundaryPositions(target).Count <= BoundaryPositions(imprint.Result).Count, true);
        }

        [Fact]
        public void Invariance_PowerOfTwoScalings_WithTheDefaults_AreBitIdentical()
        {
            // SafeRounding on: the vertices, the triangles, the curve edges and the sources are the same bit for bit (the scaling by 2^k is exact)
            foreach (var s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 t0, c0, t1, c1;
                Pair(Similarity.Identity, out t0, out c0);
                Pair(s, out t1, out c1);
                var a = Run(t0, c0);
                var b = Run(t1, c1);
                Assert.Equal(a.Result.MaxVertexID, b.Result.MaxVertexID);
                foreach (int v in a.Result.VertexIndices())
                    Assert.Equal(s.Apply(a.Result.GetVertex(v)), b.Result.GetVertex(v));
                Assert.Equal(a.Result.MaxTriangleID, b.Result.MaxTriangleID);
                foreach (int t in a.Result.TriangleIndices())
                    Assert.Equal(a.Result.GetTriangle(t), b.Result.GetTriangle(t));
                Assert.Equal(a.CurveEdges.OrderBy(x => x), b.CurveEdges.OrderBy(x => x));
                Assert.Equal(a.SourceTriangle, b.SourceTriangle);
                Assert.Equal(a.Counts["rounding_edits"], b.Counts["rounding_edits"]);
            }
        }

        [Fact]
        public void TouchingComponent_IsNotJoinedToTheCutOne()
        {
            // two components in one target: a cube, and a tetrahedron above it whose apex touches the cube's top face; a cutter plane through the apex
            var target = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity);
            int firstTetVertex = target.MaxVertexID;
            int apex = target.AppendVertex(new Vector3d(0.1, 0.2, 1));
            int p = target.AppendVertex(new Vector3d(0.6, 0.2, 1.8)), q = target.AppendVertex(new Vector3d(-0.3, 0.7, 1.8)), r = target.AppendVertex(new Vector3d(-0.2, -0.4, 1.9));
            int firstTetTriangle = target.MaxTriangleID;
            target.AppendTriangle(apex, q, p); target.AppendTriangle(apex, p, r); target.AppendTriangle(apex, r, q); target.AppendTriangle(p, q, r);
            var cutter = new DMesh3();
            foreach (var v in new[] { new Vector3d(0.1, -3, -3), new Vector3d(0.1, 3, -3), new Vector3d(0.1, 3, 3), new Vector3d(0.1, -3, 3) }) cutter.AppendVertex(v);
            cutter.AppendTriangle(0, 1, 2); cutter.AppendTriangle(0, 2, 3);
            var imprint = Run(target, cutter);
            // every triangle at the apex belongs to the tetrahedron (a vertex of the cube at that position would join the components)
            foreach (int tid in imprint.Result.VtxTrianglesItr(apex))
                Assert.True(imprint.SourceTriangle[tid] >= firstTetTriangle, "the apex is shared with a triangle of the cube");
            Assert.Equal(1, imprint.Result.VertexIndices().Count(v => imprint.Result.GetVertex(v) == new Vector3d(0.1, 0.2, 1) && imprint.Result.VtxTrianglesItr(v).Any(t => imprint.SourceTriangle[t] >= firstTetTriangle)));
            AssertKeepsTarget(target, imprint);
        }

        [Fact]
        public void LabelCurves_NumbersChainsAndSplitsAtAJunction()
        {
            var target = Grid(4, 4);
            DMesh3 Quad(Vector3d a, Vector3d b)
            {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(a.x, a.y, -1)); m.AppendVertex(new Vector3d(b.x, b.y, -1)); m.AppendVertex(new Vector3d(b.x, b.y, 1)); m.AppendVertex(new Vector3d(a.x, a.y, 1));
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
                return m;
            }
            // a long curve along y = 0.3, a branch from its point x = 0.5 (ends on it: a T), and a separate curve at x = -1.2
            var imprint = new ExactMeshImprint() { Target = target, LabelCurves = true,
                Cutters = new List<DMesh3> { Quad(new Vector3d(-1.7, 0.3, 0), new Vector3d(1.7, 0.3, 0)), Quad(new Vector3d(0.5, 0.3, 0), new Vector3d(0.5, 1.6, 0)), Quad(new Vector3d(-1.2, -1.5, 0), new Vector3d(-1.2, -0.9, 0)) } };
            Assert.True(imprint.Compute(), imprint.Error);
            // the long curve is cut in two at the T, plus the branch, plus the separate curve
            Assert.Equal(imprint.CurveEdges.Count, imprint.CurveId.Count);
            Assert.Equal(new[] { 0, 1, 2, 3 }, imprint.CurveId.Values.Distinct().OrderBy(x => x));
        }

        [Fact]
        public void StrictRounding_FailsWithTheDefectsInTheMessage_WhenTheRepairMayNotEdit()
        {
            // the needle case with no effort left for the repair: the defects stay, StrictRounding refuses the result
            var target = Grid(4, 4);
            var cutter = new DMesh3();
            cutter.AppendVertex(new Vector3d(-0.5, 0.5, -1)); cutter.AppendVertex(new Vector3d(0.5 + 1e-12, 0.5, 1)); cutter.AppendVertex(new Vector3d(0.5, -1.5, 0.3));
            cutter.AppendTriangle(0, 1, 2);
            var imprint = new ExactMeshImprint() { Target = target, Cutter = cutter, StrictRounding = true, RoundingMaxDisplacement = 1e-30 };
            Assert.False(imprint.Compute());
            Assert.Equal(ExactMeshImprint.ImprintStatus.RoundingNotClean, imprint.Status);
            Assert.Contains("rounding not clean", imprint.Error);
            Assert.Contains("degenerate", imprint.Error);
            Assert.Null(imprint.Result);
            Assert.Null(imprint.SourceTriangle);
            Assert.Empty(imprint.CurveEdges);
        }

        [Fact]
        public void ErrorMessagesAndCounts_AreSet()
        {
            DMesh3 target, cutter;
            Pair(Similarity.Identity, out target, out cutter);
            var budget = new ExactMeshImprint() { Target = target, Cutter = cutter, MaxPieces = 5 };
            Assert.False(budget.Compute());
            Assert.Contains("MaxPieces = 5", budget.Error);
            Assert.False(new ExactMeshImprint().Compute());
            var none = new ExactMeshImprint();
            none.Compute();
            Assert.Equal("no target", none.Error);
            Assert.Equal("a cutter is null", new ExactMeshImprint() { Target = target, Cutters = new List<DMesh3> { null } }.Run().Error);
            var bad = new DMesh3(cutter);
            bad.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0));
            Assert.Equal("a vertex is not finite", new ExactMeshImprint() { Target = target, Cutter = bad }.Run().Error);
            var ok = Run(target, cutter);
            Assert.Equal(ok.Counts["rounding_edits"], ok.Rounding.Collapses + ok.Rounding.Flips + ok.Rounding.Moves + ok.Rounding.Zips + ok.Rounding.VertexRemovals);
            Assert.Equal(ok.Rounding.InitialIntersections, ok.Counts["rounding_intersections"]);
            Assert.Equal(ok.Rounding.InitialDegenerate, ok.Counts["rounding_degenerate"]);
            Assert.Equal(ok.Rounding.InitialFalseContacts, ok.Counts["rounding_false_contacts"]);
            Assert.True(ok.Counts["intersecting_pairs"] > 0 && ok.Counts["points"] > 0 && ok.Counts["new_vertices"] > 0);
            Assert.Equal(ok.Rounding.LockedContractions, ok.Counts["curve_edges_contracted"]);
        }

        // a box [0,2]^3 and, far from it, three points on a line as a triangle of their own
        static DMesh3 BoxWithAFarNeedle(out int needle)
        {
            DMesh3 m = Box(Vector3d.One, Vector3d.One, Matrix3d.Identity);
            int a = m.AppendVertex(new Vector3d(10, 0, 0)), b = m.AppendVertex(new Vector3d(11, 0, 0)), c = m.AppendVertex(new Vector3d(12, 0, 0));
            needle = m.AppendTriangle(a, b, c);
            return m;
        }

        // #3930 T2 F09: a degenerate triangle the cut never touched blamed the cut: RoundingClean false and StrictRounding refused
        [Fact]
        public void DegenerateTriangleTheTargetHad_IsNoDefectOfTheCut()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 target = Invariance.Transformed(BoxWithAFarNeedle(out int needle), sim);
                DMesh3 cutter = Invariance.Transformed(Box(Vector3d.One, 0.5 * Vector3d.One, Matrix3d.Identity), sim);
                var imprint = new ExactMeshImprint { Target = target, Cutter = cutter, StrictRounding = true };
                Assert.True(imprint.Compute(), sim + " " + imprint.Status + " " + imprint.Error);
                Assert.True(imprint.RoundingClean, sim.ToString());
                Assert.True(imprint.Result.IsTriangle(needle));
                // (rounding of a turned similarity far from the origin can lift the three points off their line: then there is nothing to excuse)
                if (sim.IsExact)
                    Assert.False(imprint.Rounding.IsClean);      // it still counts what is there
                if (imprint.Rounding.IsClean == false)
                    Assert.Equal(1, imprint.Counts["rounding_given_degenerate"]);
                // the same instance on a target without one: clean the plain way
                imprint.Target = Invariance.Transformed(Box(Vector3d.One, Vector3d.One, Matrix3d.Identity), sim);
                Assert.True(imprint.Compute(), sim + " " + imprint.Error);
                Assert.True(imprint.RoundingClean && imprint.Rounding.IsClean);
                Assert.False(imprint.Counts.ContainsKey("rounding_given_degenerate"));
            }
        }

        [Fact]
        public void DegenerateLeftAsGiven_CountsOnlyTheTrianglesOfThatMesh()
        {
            static int Needle(DMesh3 m, double x) => m.AppendTriangle(m.AppendVertex(new Vector3d(x, 0, 0)), m.AppendVertex(new Vector3d(x + 1, 0, 0)), m.AppendVertex(new Vector3d(x + 2, 0, 0)));
            static MeshRoundingRepair Fixed(DMesh3 m)
            {
                var repair = new MeshRoundingRepair(new DMesh3(m)) { FixedVertexF = v => true, FixedHard = true };
                Assert.False(repair.Apply());
                return repair;
            }

            // two needles at different places
            DMesh3 both = BoxWithAFarNeedle(out int needle);
            int second = Needle(both, 20);
            MeshRoundingRepair two = Fixed(both);
            Assert.Equal(2, two.RemainingDegenerate);
            Assert.True(two.CleanExceptAsGiven(both, out int found));
            Assert.Equal(2, found);
            DMesh3 one = new DMesh3(both);
            one.RemoveTriangle(second);
            Assert.False(two.CleanExceptAsGiven(one, out found));
            Assert.Equal(1, found);
            one.RemoveTriangle(needle);
            Assert.Equal(0, two.DegenerateLeftAsGiven(one));
            Assert.False(two.CleanExceptAsGiven(one, out _));

            // two needles at the same place count twice, and only as often as the given mesh has them
            DMesh3 stacked = BoxWithAFarNeedle(out _);
            Needle(stacked, 10);
            Assert.Equal(2, Fixed(stacked).DegenerateLeftAsGiven(stacked));
            Assert.Equal(1, Fixed(BoxWithAFarNeedle(out _)).DegenerateLeftAsGiven(stacked));

            // another defect next to the needle: not excused
            DMesh3 crossing = BoxWithAFarNeedle(out _);
            crossing.AppendTriangle(crossing.AppendVertex(new Vector3d(30, 0, 0)), crossing.AppendVertex(new Vector3d(32, 0, 0)), crossing.AppendVertex(new Vector3d(31, 2, 0)));
            crossing.AppendTriangle(crossing.AppendVertex(new Vector3d(31, 1, -1)), crossing.AppendVertex(new Vector3d(31, 1, 1)), crossing.AppendVertex(new Vector3d(31, -1, 0)));
            MeshRoundingRepair crossed = Fixed(crossing);
            Assert.True(crossed.RemainingIntersections > 0);
            Assert.False(crossed.CleanExceptAsGiven(crossing, out found));
            Assert.Equal(1, found);
        }

        // two corners of the degenerate triangle at one place: no intersecting pair is counted for the crack, which must not be excused (review of PR 4079)
        [Fact]
        public void CrackAtADegenerateTriangleWithTwoCornersAtOnePlace_StaysRefused()
        {
            DMesh3 target = Box(Vector3d.Zero, Vector3d.One, Matrix3d.Identity);
            // a triangle (a, b, c) with an upright edge a-b
            bool Upright(int u, int v) { Vector3d d = target.GetVertex(u) - target.GetVertex(v); return d.x == 0 && d.y == 0 && d.z != 0; }
            int tid = -1; Index3i f = default;
            foreach (int t in target.TriangleIndices()) {
                Index3i i = target.GetTriangle(t);
                for (int k = 0; k < 3 && tid < 0; ++k)
                    if (Upright(i[k], i[(k + 1) % 3])) { tid = t; f = new Index3i(i[k], i[(k + 1) % 3], i[(k + 2) % 3]); }
            }
            Vector3d at = target.GetVertex(f.a), other = target.GetVertex(f.b);
            target.RemoveTriangle(tid, false);
            int n = target.AppendVertex(at);
            Assert.True(target.AppendTriangle(f.a, n, f.c) >= 0 && target.AppendTriangle(n, f.b, f.c) >= 0 && target.AppendTriangle(f.a, f.b, n) >= 0);
            Assert.True(target.IsClosed());

            foreach (double height in new[] { 0.0, 0.2, -0.3, 0.4 }) {
                DMesh3 cutter = Box(new Vector3d(at.x, at.y, height), 0.5 * Vector3d.One, Matrix3d.Identity);
                var imprint = Run(target, cutter);
                Assert.True(imprint.HasCracks, height.ToString());
                Assert.False(imprint.RoundingClean, height.ToString());
                var strict = new ExactMeshImprint { Target = target, Cutter = cutter, StrictRounding = true };
                Assert.False(strict.Compute(), height.ToString());
                Assert.Equal(ExactMeshImprint.ImprintStatus.RoundingNotClean, strict.Status);
                Assert.Contains("crack", strict.Error);
            }
        }

        // #3930 T2 F10: without a cutter the outputs that were asked for were left out
        [Fact]
        public void NoCutter_GivesTheExactVerticesAndTheCountThatWereAskedFor()
        {
            DMesh3 target = Box(Vector3d.One, Vector3d.One, Matrix3d.Identity);
            target.SetVertex(0, new Vector3d(-0.1, 1e-300, -3.5e200));
            int spare = target.AppendVertex(new Vector3d(5, 5, 5));
            int last = target.AppendVertex(new Vector3d(6, 6, 6));
            target.RemoveVertex(spare);
            var imprint = new ExactMeshImprint { Target = target, Cutters = new List<DMesh3>(), ComputeExactVertices = true, CheckTargetSelfIntersections = true };
            Assert.True(imprint.Compute(), imprint.Error);
            Assert.True(imprint.Counts.ContainsKey("target_self_intersections"));
            Assert.Equal(target.MaxVertexID, imprint.ResultExactVertices.Length);
            Assert.True(imprint.ResultExactVertices[spare].W.IsZero);
            foreach (int vid in imprint.Result.VertexIndices()) {
                Assert.True(imprint.ResultExactVertices[vid].W.Sign > 0);
                Assert.Equal(target.GetVertex(vid), imprint.ResultExactVertices[vid].ToVector3d());
            }
            Assert.False(imprint.RoundingClean);      // nothing was rounded
            // the same values as on the path that runs the arrangement (a cutter inside the box cuts nothing)
            DMesh3 turned = Box(new Vector3d(0.1, -0.2, 0.3), Vector3d.One, Rot());
            var none = new ExactMeshImprint { Target = turned, Cutters = new List<DMesh3>(), ComputeExactVertices = true };
            var inside = new ExactMeshImprint { Target = turned, Cutter = Box(new Vector3d(0.1, -0.2, 0.3), 0.3 * Vector3d.One, Matrix3d.Identity), ComputeExactVertices = true };
            Assert.True(none.Compute() && inside.Compute());
            foreach (int vid in turned.VertexIndices())
                Assert.Equal(inside.ResultExactVertices[vid], none.ResultExactVertices[vid]);
            // without the options the outputs stay empty
            imprint.ComputeExactVertices = false; imprint.CheckTargetSelfIntersections = false;
            Assert.True(imprint.Compute());
            Assert.Null(imprint.ResultExactVertices);
            Assert.False(imprint.Counts.ContainsKey("target_self_intersections"));
        }
    }
}namespace geometry3Sharp.Tests
{
    static class ExactMeshImprintTestExtensions
    {
        public static g3.ExactMeshImprint Run(this g3.ExactMeshImprint imprint) { imprint.Compute(); return imprint; }
    }
}

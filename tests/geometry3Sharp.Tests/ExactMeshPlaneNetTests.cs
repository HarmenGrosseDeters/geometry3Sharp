using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="ExactMeshPlaneNet"/> (one net triangulation per plane of a cycle that is normal to an axis or along one) and its use in <see cref="ExactMeshSweptVolume.MergePlanes"/>:
    /// the winding number of the cycle off the planes stays, and the sweep has the same solid with less work.
    /// </summary>
    public class ExactMeshPlaneNetTests
    {
        /// <summary> a prism over a polygon with many sides between z0 and z1, with a square hole through it or a cavity inside, about the origin </summary>
        static DMesh3 Gear(int teeth, bool cavity)
        {
            var points = new List<Vector2d>();
            for (int i = 0; i < 4 * teeth; ++i) {
                double a = 2 * Math.PI * i / (4 * teeth), r = i % 4 < 2 ? 1.0 : 0.75;
                points.Add(new Vector2d(Math.Round(r * Math.Cos(a) * 256) / 256, Math.Round(r * Math.Sin(a) * 256) / 256));
            }
            var m = new DMesh3();
            int n = points.Count;
            foreach (double z in new[] { 0.0, 1.0 }) {
                foreach (Vector2d p in points) m.AppendVertex(new Vector3d(p.x, p.y, z));
                m.AppendVertex(new Vector3d(0, 0, z));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(j, i, n);
                m.AppendTriangle(i + n + 1, j + n + 1, 2 * n + 1);
                m.AppendTriangle(i, j, j + n + 1);
                m.AppendTriangle(i, j + n + 1, i + n + 1);
            }
            if (cavity) {
                var g = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0, 0, 0.5), 0.25 * Vector3d.One), NoSharedVertices = false };
                g.Generate();
                DMesh3 inner = g.MakeDMesh();
                inner.ReverseOrientation();
                MeshEditor.Append(m, inner);
            }
            Assert.True(m.IsClosed());
            return m;
        }

        static readonly Vector3d[] stairs = { Vector3d.Zero, new Vector3d(0.5, 0, 0), new Vector3d(0.5, 0.5, 0), new Vector3d(1, 0.5, 0), new Vector3d(1, 1, 0) };

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static double Winding(DMesh3 m, Vector3d x, int[] weights = null)
        {
            double sum = 0;
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(t, ref a, ref b, ref c);
                sum += (weights == null ? 1 : weights[t]) * MathUtil.TriSolidAngle(a, b, c, ref x);
            }
            return sum / (4 * Math.PI);
        }

        static ExactMeshSweptVolume Sweep(DMesh3 tool, Vector3d[] path, bool merge)
        {
            var op = new ExactMeshSweptVolume(tool, path) { MergePlanes = merge };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.True(ExactMeshBoolean.IsWindingClosed(op.Result));
            Assert.Equal(merge, op.LastPlaneNet != null);
            return op;
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.Vertices().ToArray(), b.Vertices().ToArray());
            Assert.Equal(a.Triangles().ToArray(), b.Triangles().ToArray());
        }

        static Vector3d[] Probes(AxisAlignedBox3d box, int n)
        {
            var rand = new Random(3);
            return Enumerable.Range(0, n).Select(i => new Vector3d(box.Min.x + rand.NextDouble() * box.Width, box.Min.y + rand.NextDouble() * box.Height,
                box.Min.z + rand.NextDouble() * box.Depth)).ToArray();
        }

        /// <summary> the cycle with random stacks of triangles in one plane: every point off the plane keeps its winding number, and the cycle stays closed </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Apply_KeepsTheWindingNumberOffThePlane(int axis)
        {
            var rand = new Random(11 + axis);
            var cycle = new DMesh3();
            Func<double, double, double, Vector3d> at = (h, x, y) => {
                Vector3d p = Vector3d.Zero;
                p[axis] = h; p[(axis + 1) % 3] = x; p[(axis + 2) % 3] = y;
                return p;
            };
            // tetrahedra with their bases in the plane 0, up and down, and two of them over the same base (their bases cancel);
            // some twice, whose edges and slivers count twice
            for (int i = 0; i < 24; ++i) {
                Vector3d a = at(0, rand.NextDouble(), rand.NextDouble()), b = at(0, rand.NextDouble(), rand.NextDouble()), c = at(0, rand.NextDouble(), rand.NextDouble());
                for (int k = 0; k < (i < 8 ? 2 : 1); ++k) {
                    Vector3d d = at((i + (i < 4 ? k : 0)) % 2 == 0 ? 0.5 : -0.5, 0.5, 0.5);
                    bool turn = ((b - a).Cross(c - a).Dot(d - a) < 0) == (i % 5 != 0);
                    Vector3d p = turn ? c : b, q = turn ? b : c;
                    foreach (var t in new[] { (a, p, q), (a, d, p), (p, d, q), (q, d, a) })
                        cycle.AppendTriangle(cycle.AppendVertex(t.Item1), cycle.AppendVertex(t.Item2), cycle.AppendVertex(t.Item3));
                }
            }
            var net = new ExactMeshPlaneNet() { MinTrianglesPerSliver = 0 };
            DMesh3 r = net.Apply(cycle);
            Assert.Equal(1, net.PlanesReplaced);
            Assert.Equal(0, net.PlanesFailed);
            Assert.True(ExactMeshBoolean.IsWindingClosed(r, net.Weights));
            Assert.Equal(r.MaxVertexID, net.AddedVertices.Length);
            var given = new HashSet<Vector3d>(cycle.Vertices());
            foreach (int v in r.VertexIndices())
                Assert.Equal(given.Contains(r.GetVertex(v)) == false, net.AddedVertices[v]);
            double most = 0;
            foreach (Vector3d x in Probes(cycle.GetBounds(), 300)) {
                if (Math.Abs(x[axis]) < 1e-3) continue;
                double w = Winding(cycle, x);
                Assert.True(Math.Abs(Winding(r, x, net.Weights) - w) < 1e-6, $"{x}: {Winding(r, x, net.Weights)} and {w}");
                most = Math.Max(most, Math.Abs(w));
            }
            Assert.True(most > 1.5, "the case must have overlaps");
        }

        /// <summary>
        /// stacks of pyramids over parallelograms in a slanted plane along an axis: the same, with the given vertices only.
        /// If edges cross between the lines that hold the vertices, the plane keeps its triangles
        /// </summary>
        [Theory]
        [InlineData(0, 0.5, false)]
        [InlineData(1, 0.5, false)]
        [InlineData(2, 0.5, false)]
        [InlineData(0, 3.0, false)]
        [InlineData(1, 3.0, false)]
        [InlineData(2, 3.0, false)]
        [InlineData(2, 0.5, true)]
        public void Apply_SlantedPlaneAlongAnAxis(int axis, double slope, bool crossing)
        {
            var rand = new Random(5 + axis);
            var cycle = new DMesh3();
            // (h off the plane, u across the axis, v along it)
            Func<double, double, double, Vector3d> at = (h, u, v) => {
                Vector3d p = Vector3d.Zero;
                p[axis] = v; p[(axis + 1) % 3] = u - slope * h; p[(axis + 2) % 3] = slope * u + h;
                return p;
            };
            Action<Vector3d, Vector3d, Vector3d> add = (a, b, c) => cycle.AppendTriangle(cycle.AppendVertex(a), cycle.AppendVertex(b), cycle.AppendVertex(c));
            for (int i = 0; i < 16; ++i) {
                double v0 = rand.NextDouble(), v1 = v0 + 0.1 + rand.NextDouble();
                bool turn = i % 5 == 0;
                // (parallel cross edges, or one that crosses the others)
                var corners = new List<Vector3d>() { at(0, 0, v0), at(0, 1, v0 + 0.25), at(0, 1, v1 + 0.25 + (crossing && i == 3 ? 3 : 0)), at(0, 0, v1) };
                if (turn) corners.Reverse();
                Vector3d d = at(i % 2 == 0 ? 0.5 : -0.5, 0.5, 0.5);
                for (int k = 2; k < corners.Count; ++k) add(corners[0], corners[k - 1], corners[k]);
                for (int k = 0; k < corners.Count; ++k) add(corners[(k + 1) % corners.Count], corners[k], d);
            }
            Assert.True(ExactMeshBoolean.IsWindingClosed(cycle));
            var net = new ExactMeshPlaneNet() { MinTrianglesPerSliver = 0 };
            DMesh3 r = net.Apply(cycle);
            Assert.Equal(1, net.Planes);
            if (crossing) {
                Assert.Equal(1, net.PlanesFailed);
                Assert.Same(cycle, r);
                return;
            }
            Assert.Equal(1, net.PlanesReplaced);
            Assert.Equal(0, net.PlanesFailed);
            Assert.True(ExactMeshBoolean.IsWindingClosed(r, net.Weights));
            Assert.DoesNotContain(true, net.AddedVertices);
            var given = new HashSet<Vector3d>(cycle.Vertices());
            Assert.All(r.Vertices(), v => Assert.Contains(v, given));
            double most = 0;
            foreach (Vector3d x in Probes(cycle.GetBounds(), 300)) {
                if (Math.Abs(slope * x[(axis + 1) % 3] - x[(axis + 2) % 3]) < 1e-3) continue;
                double w = Winding(cycle, x);
                Assert.True(Math.Abs(Winding(r, x, net.Weights) - w) < 1e-6, $"{x}: {Winding(r, x, net.Weights)} and {w}");
                most = Math.Max(most, Math.Abs(w));
            }
            Assert.True(most > 1.5, "the case must have overlaps");
        }

        /// <summary> a comb whose front and back are slanted walls along z, moved along its teeth: the nested walls of the teeth are merged </summary>
        [Fact]
        public void Sweep_SlantedWallsAlongTheWay_AreMerged()
        {
            const int teeth = 12;
            var profile = new List<Vector2d>() { new Vector2d(0, 0) };
            for (int i = 0; i < teeth; ++i) {
                profile.Add(new Vector2d(1, 2 * i));
                profile.Add(new Vector2d(1, 2 * i + 1));
                if (i + 1 == teeth) break;
                profile.Add(new Vector2d(0.25, 2 * i + 1));
                profile.Add(new Vector2d(0.25, 2 * i + 2));
            }
            profile.Add(new Vector2d(0, 2 * teeth - 1));
            var gpg = new TriangulatedPolygonGenerator() { Polygon = new GeneralPolygon2d(new Polygon2d(profile)) };
            DMesh3 flat = gpg.Generate().MakeDMesh();
            var tool = new DMesh3();
            int n = flat.MaxVertexID;
            foreach (double w in new[] { 0.0, 1.0 })
                foreach (int v in flat.VertexIndices()) {
                    Vector3d p = flat.GetVertex(v);
                    tool.AppendVertex(new Vector3d(p.x - 0.5 * w, 0.5 * p.x + w, p.y));
                }
            foreach (Index3i t in flat.Triangles()) {
                tool.AppendTriangle(t.a, t.b, t.c);
                tool.AppendTriangle(t.a + n, t.c + n, t.b + n);
            }
            foreach (int e in flat.BoundaryEdgeIndices()) {
                Index2i ev = flat.GetOrientedBoundaryEdgeV(e);
                tool.AppendTriangle(ev.b, ev.a, ev.a + n);
                tool.AppendTriangle(ev.b, ev.a + n, ev.b + n);
            }
            Assert.True(tool.IsClosed());
            if (Volume(tool) < 0) tool.ReverseOrientation();
            var path = new[] { Vector3d.Zero, new Vector3d(0, 0, 30), new Vector3d(1.5, 0, 30), new Vector3d(1.5, 0, 0) };
            var ops = new List<ExactMeshBoolean>();
            var plain = new ExactMeshSweptVolume(tool, path) { MergePlanes = false, BooleanCreatedHook = b => { lock (ops) ops.Add(b); } };
            Assert.True(plain.Compute(), plain.Error);
            long before = ops.Sum(b => b.Counts["points"]);
            ops.Clear();
            var op = new ExactMeshSweptVolume(tool, path) { MergePlanes = true, BooleanCreatedHook = b => { lock (ops) ops.Add(b); } };
            Assert.True(op.Compute(), op.Error);
            long points = ops.Sum(b => b.Counts["points"]);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.True(2 * points < before, $"{points} points, {before} without the merge");
            Assert.Equal(0, op.LastPlaneNet.PlanesFailed);
            Assert.Equal(Volume(plain.Result), Volume(op.Result), 9);
            foreach (Vector3d x in Probes(plain.Result.GetBounds(), 300))
                Assert.True(Math.Abs(Winding(plain.Result, x) - Winding(op.Result, x)) < 1e-6, x.ToString());
        }

        /// <summary>
        /// vertices of the plane that are an ulp apart, which the triangulation joins: the ends of the edges are tied to the joined vertex
        /// </summary>
        [Fact]
        public void Apply_VerticesAnUlpApart_StaysClosed()
        {
            var cycle = new DMesh3();
            Action<Vector3d, Vector3d, Vector3d> add = (a, b, c) => cycle.AppendTriangle(cycle.AppendVertex(a), cycle.AppendVertex(b), cycle.AppendVertex(c));
            for (int i = 0; i < 16; ++i) {
                double x = 0.3, y = 0.7;
                for (int k = 0; k < i % 4; ++k) x += Math.Pow(2, -54);
                for (int k = 0; k < i / 4; ++k) y += Math.Pow(2, -53);
                Vector3d p = new Vector3d(x, y, 0), q = new Vector3d(1 + x, y, 0), r = new Vector3d(x, 1 + y + 0.01 * i, 0), d = new Vector3d(0.5, 0.9, i % 2 == 0 ? 0.5 : -0.5);
                add(p, q, r); add(q, p, d); add(r, q, d); add(p, r, d);
            }
            Assert.True(ExactMeshBoolean.IsWindingClosed(cycle));
            var net = new ExactMeshPlaneNet() { MinTrianglesPerSliver = 0 };
            DMesh3 m = net.Apply(cycle);
            Assert.Equal(1, net.PlanesReplaced);
            Assert.True(ExactMeshBoolean.IsWindingClosed(m, net.Weights));
            foreach (Vector3d x in Probes(cycle.GetBounds(), 100))
                if (Math.Abs(x.z) > 1e-3)
                    Assert.True(Math.Abs(Winding(m, x, net.Weights) - Winding(cycle, x)) < 1e-6, x.ToString());
        }

        /// <summary>
        /// coordinates whose products underflow (2^-540): the tests in the plane are still exact, so the net is the scaled net of the case near 1,
        /// and a plane with too many slivers with an area keeps its triangles at both sizes
        /// </summary>
        [Theory]
        [InlineData(0, 0)]
        [InlineData(211, 0)]
        [InlineData(211, 2)]
        public void Apply_ProductsUnderflow_IsTheScaledNet(double angleDeg, int tooOblique)
        {
            DMesh3 stack = TurnedComb(8, angleDeg);
            for (int i = 1; i < 4; ++i) {
                DMesh3 moved = TurnedComb(8, angleDeg);
                MeshTransforms.Translate(moved, new Vector3d(0.25 * i, 0.125 * i, 0));
                MeshEditor.Append(stack, moved);
            }
            double s = Math.Pow(2, -540);
            var small = new DMesh3(stack);
            MeshTransforms.Scale(small, s);
            var nets = new[] { new ExactMeshPlaneNet(), new ExactMeshPlaneNet() };
            if (tooOblique == 0) nets[0].MinTrianglesPerSliver = nets[1].MinTrianglesPerSliver = 0;
            DMesh3 a = nets[0].Apply(stack), b = nets[1].Apply(small);
            Assert.Equal(tooOblique, nets[0].PlanesTooOblique);
            Assert.True(nets[0].PlanesReplaced >= (tooOblique == 0 ? 2 : 0));
            Assert.Equal(nets[0].Planes, nets[1].Planes);
            Assert.Equal(nets[0].PlanesReplaced, nets[1].PlanesReplaced);
            Assert.Equal(nets[0].PlanesTooOblique, nets[1].PlanesTooOblique);
            Assert.Equal(nets[0].Weights, nets[1].Weights);
            var back = new DMesh3(b);
            MeshTransforms.Scale(back, 1 / s);
            AssertSameMesh(a, back);
        }

        /// <summary> faces along no axis are not taken for walls along one, also where the products of the coordinates underflow </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(-540)]
        public void Apply_FacesAlongNoAxis_AreNoWalls(int exponent)
        {
            double s = Math.Pow(2, exponent);
            Vector3d a = Vector3d.Zero, b = new Vector3d(s, 0.25 * s, 0), c = new Vector3d(0.25 * s, s, 0), d = new Vector3d(0.375 * s, 0.4375 * s, s);
            var cycle = new DMesh3();
            for (int i = 0; i < 20; ++i)
                foreach (var t in new[] { (a, c, b), (a, b, d), (b, c, d), (c, a, d) })
                    cycle.AppendTriangle(cycle.AppendVertex(t.Item1), cycle.AppendVertex(t.Item2), cycle.AppendVertex(t.Item3));
            var net = new ExactMeshPlaneNet();
            DMesh3 m = net.Apply(cycle);
            Assert.Equal(1, net.Planes);        // (the base)
            Assert.Equal(1, net.PlanesReplaced);
            Assert.Equal(61, m.TriangleCount);
            Assert.True(ExactMeshBoolean.IsWindingClosed(m, net.Weights));
        }

        [Fact]
        public void Apply_IsCancelled()
        {
            DMesh3 twice = Gear(8, false);
            MeshEditor.Append(twice, Gear(8, false));
            var net = new ExactMeshPlaneNet() { Cancellation = new System.Threading.CancellationToken(true) };
            Assert.Throws<OperationCanceledException>(() => net.Apply(twice));
        }

        /// <summary> a comb with the given number of teeth turned about the axis of its prism, which is z </summary>
        static DMesh3 TurnedComb(int teeth, double angleDeg)
        {
            var profile = new List<Vector2d>();
            double w = 2.0 / (2 * teeth - 1);
            for (int i = 0; i < teeth; ++i)
                foreach (var p in new[] { (0.0, 0.0), (0.0, 0.5), (w, 0.5), (w, 0.0) })
                    profile.Add(new Vector2d(2 * i * w + p.Item1, p.Item2));
            profile.Add(new Vector2d(2, -0.1));
            profile.Add(new Vector2d(0, -0.1));
            int n = profile.Count;
            double c = Math.Cos(angleDeg * MathUtil.Deg2Rad), s = Math.Sin(angleDeg * MathUtil.Deg2Rad);
            var m = new DMesh3();
            foreach (double z in new[] { 0.0, 0.5 })
                foreach (Vector2d p in profile) m.AppendVertex(new Vector3d(p.x * c - p.y * s, p.x * s + p.y * c, z));
            Action<int, int, int> cap = (a, b, d) => {
                m.AppendTriangle(a, b, d);
                m.AppendTriangle(a + n, d + n, b + n);
            };
            for (int i = 0; i < teeth; ++i) {
                int b = 4 * i;
                cap(b, b + 1, b + 2);
                cap(b, b + 2, b + 3);
                cap(n - 1, b, b + 3);
                cap(n - 1, b + 3, i + 1 < teeth ? b + 4 : n - 2);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(j, i, i + n);
                m.AppendTriangle(j, i + n, j + n);
            }
            Assert.True(m.IsClosed());
            if (Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary>
        /// caps with many oblique edges, up to eight deep: the rounded crossings leave many slivers, which cost more than the net saves, so the planes keep
        /// their triangles. The same comb with its edges along the axes is merged, and every cell is cut once, not once per layer
        /// </summary>
        [Theory]
        [InlineData(0, 7, true)]
        [InlineData(45, 5, true)]       // (12 % slivers: still faster)
        [InlineData(211, 7, false)]
        public void Sweep_DeepCaps_AreMergedUnlessTheirEdgesAreOblique(double angleDeg, int ways, bool merged)
        {
            DMesh3 tool = TurnedComb(12, angleDeg);
            var path = new List<Vector3d>() { Vector3d.Zero };
            for (int i = 0; i < ways; ++i) path.Add(path[i] + (i % 2 == 0 ? new Vector3d(0.25, 0, 0) : new Vector3d(0, 0.25, 0)));
            var plain = new ExactMeshSweptVolume(tool, path.ToArray()) { MergePlanes = false };
            var op = new ExactMeshSweptVolume(tool, path.ToArray()) { MergePlanes = true };
            long[] pieces = new long[2];
            for (int k = 0; k < 2; ++k) {
                var ops = new List<ExactMeshBoolean>();
                var sweep = k == 0 ? plain : op;
                sweep.BooleanCreatedHook = b => { lock (ops) ops.Add(b); };
                Assert.True(sweep.Compute(), sweep.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(sweep.Result));
                pieces[k] = ops.Sum(b => b.Counts["pieces"]);
            }
            Assert.Equal(0, op.LastPlaneNet.PlanesFailed);
            if (merged == false) {
                Assert.Equal(2, op.LastPlaneNet.PlanesTooOblique);
                Assert.Equal(0, op.LastPlaneNet.PlanesReplaced);
                AssertSameMesh(plain.Result, op.Result);
                return;
            }
            Assert.Equal(0, op.LastPlaneNet.PlanesTooOblique);
            Assert.True(op.LastPlaneNet.PlanesReplaced >= 2);
            Assert.True(3 * pieces[1] < pieces[0], $"{pieces[1]} pieces, {pieces[0]} without the merge");
            Assert.Equal(Volume(plain.Result), Volume(op.Result), 9);
            foreach (Vector3d x in Probes(plain.Result.GetBounds(), 300))
                Assert.True(Math.Abs(Winding(plain.Result, x) - Winding(op.Result, x)) < 1e-6, x.ToString());
        }

        /// <summary> a long way in batches: the weights and the marks belong to one batch, not to the meshes that are joined afterwards; the counts are those of all batches </summary>
        [Fact]
        public void Sweep_InBatches_IsTheSameSolid()
        {
            DMesh3 tool = Gear(5, false);
            var plain = new ExactMeshSweptVolume(tool, stairs) { BatchSegments = 1, MergePlanes = false };
            var op = new ExactMeshSweptVolume(tool, stairs) { BatchSegments = 1, MergePlanes = true };
            var ops = new List<ExactMeshBoolean>();
            op.BooleanCreatedHook = b => ops.Add(b);
            Assert.True(plain.Compute(), plain.Error);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedBatchedTree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal(Volume(plain.Result), Volume(op.Result), 11);
            Assert.All(ops.Where(b => b.MeshB != null && b.MeshB.TriangleCount > 0), b => { Assert.Null(b.AddedVertices); Assert.Null(b.TriangleWeights); });
            var merged = ops.Where(b => b.TriangleWeights != null).ToArray();
            Assert.True(merged.Length > 1, "more than one batch must have a net");
            var last = new ExactMeshSweptVolume(tool, new[] { stairs[3], stairs[4] }) { MergePlanes = true };
            Assert.True(last.Compute(), last.Error);
            Assert.True(op.LastPlaneNet.TrianglesBefore > last.LastPlaneNet.TrianglesBefore, "the counts of all batches");
        }

        static DMesh3 BoxMesh(Vector3d center, double half)
        {
            var g = new TrivialBox3Generator() { Box = new Box3d(center, half * Vector3d.One), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        /// <summary>
        /// a first mesh of two boxes that overlap and share a plane, the first counted twice, and a second mesh: every winding number is that of the
        /// boxes as copies, with and without the cell graph, for pieces alone and for stacks
        /// </summary>
        [Theory]
        [InlineData(2)]
        [InlineData(int.MaxValue)]
        public void Boolean_TriangleWeights_CountLikeCopies(int cellGraphMinMeshes)
        {
            DMesh3 a = BoxMesh(Vector3d.Zero, 1), b = BoxMesh(new Vector3d(1, 0.5, 0), 1), c = BoxMesh(new Vector3d(0.5, 1.5, 0.25), 0.75);
            var two = new DMesh3(a);
            var weights = new List<int>(Enumerable.Repeat(2, a.TriangleCount));
            MeshEditor.Append(two, b);
            weights.AddRange(Enumerable.Repeat(1, b.TriangleCount));
            var copies = new DMesh3(a);
            MeshEditor.Append(copies, a);
            MeshEditor.Append(copies, b);
            foreach (Func<int[], bool> rule in new Func<int[], bool>[] { w => w[0] > 0, w => w[0] == 1, w => w[0] == 2, w => w[0] == 3, w => w[0] + w[1] >= 3, w => w[0] == 2 && w[1] == 0 }) {
                var op = new ExactMeshBoolean(new[] { two, c }, rule) { TriangleWeights = weights.ToArray(), CellGraphMinMeshes = cellGraphMinMeshes, CellGraphMinPatches = 1 };
                var plain = new ExactMeshBoolean(new[] { copies, c }, rule);
                Assert.True(op.Compute(), op.Error);
                Assert.True(plain.Compute(), plain.Error);
                Assert.Equal(cellGraphMinMeshes == 2, op.UsedCellGraph);
                Assert.True(ExactMeshBoolean.IsWindingClosed(op.Result));
                Assert.True(Volume(plain.Result) > 0.1);
                Assert.Equal(Volume(plain.Result), Volume(op.Result), 12);
                foreach (Vector3d x in Probes(copies.GetBounds(), 100))
                    Assert.True(Math.Abs(Winding(plain.Result, x) - Winding(op.Result, x)) < 1e-6, x.ToString());
            }
        }

        /// <summary> the cell inside is behind stacks only: two boxes at the same place, counted twice and once </summary>
        [Theory]
        [InlineData(2)]
        [InlineData(int.MaxValue)]
        public void Boolean_TriangleWeights_InStacks(int cellGraphMinMeshes)
        {
            DMesh3 a = BoxMesh(Vector3d.Zero, 1);
            var two = new DMesh3(a);
            MeshEditor.Append(two, a);
            int[] weights = Enumerable.Range(0, two.TriangleCount).Select(t => t < a.TriangleCount ? 2 : 1).ToArray();
            // (the walls inside of a small box that is half in the first one: the winding number in front of them is reached through a stack)
            foreach (int n in new[] { 1, 2, 3 }) {
                int most = 0;
                var op = new ExactMeshBoolean(new[] { two, BoxMesh(new Vector3d(1, 0, 0), 0.5) }, w => { lock (weights) most = Math.Max(most, w[0]); return w[1] == 0 ? w[0] == n : w[0] == 0; })
                    { TriangleWeights = weights, CellGraphMinMeshes = cellGraphMinMeshes, CellGraphMinPatches = 1 };
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(cellGraphMinMeshes == 2, op.UsedCellGraph);
                Assert.Equal(3, most);
                Assert.Equal(n == 3 ? 8 : 0.5, Volume(op.Result), 12);
            }
        }

        /// <summary> two boxes that share a wall with opposite sides, counted differently: the stack of the wall adds one weight and takes off the other </summary>
        [Theory]
        [InlineData(2)]
        [InlineData(int.MaxValue)]
        public void Boolean_TriangleWeights_InOppositeStacks(int cellGraphMinMeshes)
        {
            DMesh3 a = BoxMesh(Vector3d.Zero, 1), b = BoxMesh(new Vector3d(2, 0, 0), 1);
            foreach (var (often, other) in new[] { (3, 1), (1, 3) }) {
                var two = new DMesh3(a);
                MeshEditor.Append(two, b);
                int[] weights = Enumerable.Range(0, two.TriangleCount).Select(t => t < a.TriangleCount ? often : other).ToArray();
                foreach (int n in new[] { 1, 2, 3 }) {
                    var op = new ExactMeshBoolean(new[] { two, BoxMesh(new Vector3d(1, 0, 0), 0.5) }, w => w[0] == n)
                        { TriangleWeights = weights, CellGraphMinMeshes = cellGraphMinMeshes, CellGraphMinPatches = 1 };
                    Assert.True(op.Compute(), op.Error);
                    Assert.Equal(cellGraphMinMeshes == 2, op.UsedCellGraph);
                    Assert.Equal(n == 2 ? 0 : 8, Volume(op.Result), 12);
                }
            }
        }

        [Fact]
        public void Boolean_TriangleWeights_AreCheckedAndNeverReorient()
        {
            DMesh3 a = BoxMesh(Vector3d.Zero, 1), empty = new DMesh3();
            Func<int[], ExactMeshBoolean> make = w => new ExactMeshBoolean(a, empty, ExactMeshBoolean.Operations.Union) { TriangleWeights = w };
            int[] ones = Enumerable.Repeat(1, a.MaxTriangleID).ToArray();
            var ok = make(ones);
            Assert.True(ok.Compute(), ok.Error);
            // (closed as a mesh, not with these numbers, also where open meshes are allowed)
            int[] w2 = (int[])ones.Clone();
            w2[3] = 2;
            foreach (bool open in new[] { false, true }) {
                var op = make(w2);
                op.AllowOpenMeshes = open;
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.OpenInput, op.Status);
                Assert.Null(op.Result);
            }
            var bad = new List<ExactMeshBoolean>() { make(new int[3]), make(new int[ones.Length]), make(ones), make(ones), make(ones), make(ones) };
            bad[2].RetainClassification = true;
            bad[3].Orientation = ExactMeshBoolean.OrientationModes.ByNesting;
            bad[4].ForceGeneralizedWinding = true;
            bad[5].Operation = ExactMeshBoolean.Operations.Difference;
            bad[5].Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
            foreach (var op in bad) {
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.InvalidInput, op.Status);
            }
        }

        [Fact]
        public void Apply_LeavesPlanesWithoutOverlapAndFewTrianglesAlone()
        {
            DMesh3 gear = Gear(8, false);
            var net = new ExactMeshPlaneNet();
            Assert.Same(gear, net.Apply(gear));
            Assert.Equal(0, net.PlanesReplaced);
            Assert.Null(net.AddedVertices);
            DMesh3 twice = new DMesh3(gear);
            MeshEditor.Append(twice, gear);
            net = new ExactMeshPlaneNet() { MinTriangles = 1000 };
            Assert.Same(twice, net.Apply(twice));
            Assert.Equal(0, net.Planes);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Sweep_HasTheSameSolidWithLessWork(bool cavity)
        {
            DMesh3 tool = Gear(10, false);
            if (cavity) {
                // (a hollow block, and a comb beside it, whose caps and walls overlap)
                tool = BoxMesh(new Vector3d(0, 0, 0.5), 1);
                DMesh3 inner = BoxMesh(new Vector3d(0, 0, 0.5), 0.25), comb = TurnedComb(12, 0);
                inner.ReverseOrientation();
                MeshEditor.Append(tool, inner);
                MeshTransforms.Translate(comb, new Vector3d(3, 0, 0));
                MeshEditor.Append(tool, comb);
            }
            // (a short path keeps a part of the cavity)
            Vector3d[] path = cavity ? stairs.Take(3).Select(p => 0.25 * p).ToArray() : stairs;
            var plain = new ExactMeshSweptVolume(tool, path) { MergePlanes = false };
            var ops = new List<ExactMeshBoolean>();
            plain.BooleanCreatedHook = b => { lock (ops) ops.Add(b); };
            Assert.True(plain.Compute(), plain.Error);
            long before = ops.Sum(b => b.Counts["points"]);
            ops.Clear();
            var op = new ExactMeshSweptVolume(tool, path) { MergePlanes = true };
            op.BooleanCreatedHook = b => { lock (ops) ops.Add(b); };
            Assert.True(op.Compute(), op.Error);
            long points = ops.Sum(b => b.Counts["points"]);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.True(op.LastPlaneNet.PlanesReplaced >= 2);
            Assert.Equal(0, op.LastPlaneNet.PlanesFailed);
            // (the points of the arrangement; the short path of the hollow block and the comb has few strips that overlap)
            Assert.True((cavity ? 1.2 : 2.5) * points < before, $"{points} points, {before} without the merge");
            Assert.True(op.Result.TriangleCount <= plain.Result.TriangleCount, $"{op.Result.TriangleCount} triangles, {plain.Result.TriangleCount} without the merge");
            Assert.Equal(Volume(plain.Result), Volume(op.Result), 11);
            foreach (Vector3d x in Probes(plain.Result.GetBounds(), 300))
                Assert.True(Math.Abs(Winding(plain.Result, x) - Winding(op.Result, x)) < 1e-6, x.ToString());
            if (cavity) {
                // the cavity of 0.5^3 loses 0.125 in x and in y
                Assert.True(Math.Abs(Winding(op.Result, new Vector3d(0.0625, 0.0625, 0.5))) < 1e-6);
                var shells = new MeshConnectedComponents(op.Result);
                shells.FindConnectedT();
                Assert.Equal(3, shells.Count);
            }
        }

        /// <summary> of two corners inside flat faces of the input only the one marked as added goes </summary>
        [Fact]
        public void Boolean_RemovesTheAddedVerticesOnly()
        {
            var g = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), NoSharedVertices = false };
            g.Generate();
            DMesh3 box = g.MakeDMesh();
            DMesh3.PokeTriangleInfo first, second;
            int t0 = box.TriangleIndices().First(t => box.GetTriNormal(t).z > 0.5), t1 = box.TriangleIndices().First(t => box.GetTriNormal(t).x > 0.5);
            Assert.Equal(MeshResult.Ok, box.PokeTriangle(t0, out first));
            Assert.Equal(MeshResult.Ok, box.PokeTriangle(t1, out second));
            Vector3d added = box.GetVertex(first.new_vid), own = box.GetVertex(second.new_vid);
            var marks = new bool[box.MaxVertexID];
            marks[first.new_vid] = true;
            var op = new ExactMeshBoolean(box, new DMesh3(), ExactMeshBoolean.Operations.Union) { SimplifyFlatRegions = true, AddedVertices = marks };
            Assert.True(op.Compute(), op.Error);
            var kept = new HashSet<Vector3d>(op.Result.Vertices());
            Assert.Contains(own, kept);
            Assert.DoesNotContain(added, kept);
            Assert.Equal(9, op.Result.VertexCount);
        }

        [Fact]
        public void Sweep_OffTheAxes_IsTheSameMesh()
        {
            DMesh3 tool = Gear(6, false);
            MeshTransforms.Rotate(tool, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 31));
            var path = new[] { Vector3d.Zero, new Vector3d(0.4, 0.1, 0.05), new Vector3d(0.5, 0.6, 0.2) };
            var op = Sweep(tool, path, true);
            Assert.Equal(0, op.LastPlaneNet.PlanesReplaced);
            AssertSameMesh(Sweep(tool, path, false).Result, op.Result);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Sweep_SimilarityAll(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 tool = Gear(5, false);
            DMesh3 reference = Sweep(tool, stairs, true).Result;
            var op = Sweep(Invariance.Transformed(tool, s), stairs.Select(p => s.ApplyDirection(p) * s.Scale).ToArray(), true);
            DMesh3 back = Invariance.MappedBack(op.Result, s);
            if (s.IsExact) {
                AssertSameMesh(reference, back);
                return;
            }
            Assert.True(Invariance.VertexDistance(reference, back) <= s.DistanceResolution(4), simName);
            double v = Volume(op.Result) / (s.Scale * s.Scale * s.Scale), v0 = Volume(reference);
            Assert.True(Math.Abs(v - v0) <= Math.Max(1e-6 * v0, 16 * s.Resolution(4) * Invariance.Area(reference)), $"{simName}: {v:R} and {v0:R}");
        }

        [Fact]
        public void Sweep_ReuseAndSchedule_GiveTheSameMesh()
        {
            DMesh3 tool = Gear(8, true);
            var op = Sweep(tool, stairs, true);
            DMesh3 first = op.Result;
            // the same instance on a tilted path (nothing to merge), without the merge, and again
            op.Waypoints = new[] { Vector3d.Zero, new Vector3d(0.3, 0.2, 0.1) };
            Assert.True(op.Compute(), op.Error);
            op.Waypoints = stairs;
            op.MergePlanes = false;
            Assert.True(op.Compute(), op.Error);
            Assert.Null(op.LastPlaneNet);
            AssertSameMesh(Sweep(tool, stairs, false).Result, op.Result);
            op.MergePlanes = true;
            Assert.True(op.Compute(), op.Error);
            AssertSameMesh(first, op.Result);
            int chunk = gParallel.ChunkForTestsOnThisThread;
            try {
                foreach (int k in new[] { 1, 1000000 }) {
                    gParallel.ChunkForTestsOnThisThread = k;
                    AssertSameMesh(first, Sweep(tool, stairs, true).Result);
                }
            } finally {
                gParallel.ChunkForTestsOnThisThread = chunk;
            }
        }

        [Fact]
        public void Sweep_WithGroups_IsNotMerged_AndTheMergeIsOnByDefault()
        {
            DMesh3 tool = Gear(5, false);
            Assert.True(new ExactMeshSweptVolume().MergePlanes);
            var plain = new ExactMeshSweptVolume(tool, stairs) { TrackSegmentGroups = true, MergePlanes = false };
            var op = new ExactMeshSweptVolume(tool, stairs) { TrackSegmentGroups = true, MergePlanes = true };
            Assert.True(plain.Compute(), plain.Error);
            Assert.True(op.Compute(), op.Error);
            Assert.Null(op.LastPlaneNet);
            AssertSameMesh(plain.Result, op.Result);
        }
    }
}

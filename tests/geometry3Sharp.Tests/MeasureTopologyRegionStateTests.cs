using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Mass properties, genus, a cancelled Hausdorff distance, MeshTopology, RegionOperator, ParallelStream (#3898, package 13) </summary>
    public class MeasureTopologyRegionStateTests
    {
        static DMesh3 Box(Vector3d center, Vector3d extents, int edgeVertices = 3)
        {
            return new GridBox3Generator() { Box = new Box3d(center, extents), EdgeVertices = edgeVertices, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Grid(int n)
        {
            return new GriddedRectGenerator() { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();
        }

        // ---- MassProperties ----

        // the tensor of a box of 20 x 10 x 8 around its center, and a second box beside it, so that no product of inertia is 0
        static DMesh3 Building()
        {
            DMesh3 m = Box(new Vector3d(1, 2, 3), new Vector3d(10, 5, 4));
            MeshEditor.Append(m, Box(new Vector3d(14, 9, 9), new Vector3d(2, 1, 1)));
            return m;
        }

        static Matrix3d Exact(out double mass, out Vector3d center)
        {
            double m0 = 1600, m1 = 16;
            Vector3d c0 = new Vector3d(1, 2, 3), c1 = new Vector3d(14, 9, 9);
            mass = m0 + m1;
            center = (m0 * c0 + m1 * c1) / mass;
            Vector3d mean = center;
            Func<double, Vector3d, Vector3d, Matrix3d> box = (m, c, size) => {
                Vector3d d = c - mean, q = new Vector3d(size.x * size.x, size.y * size.y, size.z * size.z) / 12;
                return new Matrix3d(m * (q.y + q.z + d.y * d.y + d.z * d.z), -m * d.x * d.y, -m * d.x * d.z,
                    -m * d.x * d.y, m * (q.x + q.z + d.x * d.x + d.z * d.z), -m * d.y * d.z,
                    -m * d.x * d.z, -m * d.y * d.z, m * (q.x + q.y + d.x * d.x + d.y * d.y));
            };
            return box(m0, c0, new Vector3d(20, 10, 8)) + box(m1, c1, new Vector3d(4, 2, 2));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MassProperties_InBodyCoordinates_Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            Matrix3d expected = Exact(out double mass, out Vector3d center);
            MeshMeasurements.MassProperties(Invariance.Transformed(Building(), s), out double m, out Vector3d c, out double[,] tensor, true);
            double s3 = s.Scale * s.Scale * s.Scale, resolution = s.Resolution(20);
            Assert.True(Math.Abs(m / s3 - mass) < 1e-9 * mass + 4000 * resolution, m / s3 + ", " + mass + ", " + resolution);
            Assert.True((s.Inverse(c) - center).Length < 1e-9 + 4 * resolution, s.Inverse(c) + ", " + center);
            Matrix3d back = s.Rotation.Transpose() * new Matrix3d(tensor[0, 0], tensor[0, 1], tensor[0, 2], tensor[1, 0], tensor[1, 1], tensor[1, 2], tensor[2, 0], tensor[2, 1], tensor[2, 2]) * s.Rotation;
            for (int i = 0; i < 9; ++i)
                Assert.True(Math.Abs(back[i / 3, i % 3] / (s3 * s.Scale * s.Scale) - expected[i / 3, i % 3]) < 1e-8 * expected[2, 2] + 4 * resolution * expected[2, 2] / 2,
                    i + ": " + back[i / 3, i % 3] + ", " + expected[i / 3, i % 3]);
            if (s.IsExact) {
                MeshMeasurements.MassProperties(Building(), out double m1, out Vector3d c1, out double[,] tensor1, true);
                Assert.Equal(m1 * s3, m);
                Assert.Equal(c1 * s.Scale, c);
                for (int i = 0; i < 9; ++i)
                    Assert.Equal(tensor1[i / 3, i % 3] * s3 * s.Scale * s.Scale, tensor[i / 3, i % 3]);
            }
        }

        [Fact]
        public void MassProperties_InWorldAndBodyCoordinates_DifferByTheSteinerTerm()
        {
            DMesh3 mesh = Building();
            int read = 0;
            Func<bool, double[,]> tensor = body => {
                read = 0;
                MeshMeasurements.MassProperties(mesh.Triangles().Select(t => { ++read; return t; }), mesh.GetVertex, out double m, out Vector3d c, out double[,] result, body);
                Assert.Equal(1616.0, m, 8);
                return result;
            };
            double[,] world = tensor(false), local = tensor(true);
            Assert.Equal(mesh.TriangleCount, read);     // (read once)
            Exact(out double mass, out Vector3d center);
            Matrix3d exact = Exact(out _, out _);
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    double steiner = mass * ((i == j ? center.LengthSquared : 0) - center[i] * center[j]);
                    Assert.True(Math.Abs(local[i, j] - exact[i, j]) < 1e-10 * exact[2, 2]);
                    Assert.True(Math.Abs(world[i, j] - exact[i, j] - steiner) < 1e-10 * exact[2, 2]);
                }
            }
        }

        // a box and the same box turned inside out: no mass, but the tensor about the world origin is that of the difference
        [Fact]
        public void MassProperties_WithoutMass_WorldTensorIsFinite()
        {
            Vector3d p = new Vector3d(1, 2, 3), q = new Vector3d(4, 6, 3);
            DMesh3 m = Box(p, Vector3d.One), other = Box(q, Vector3d.One);
            other.ReverseOrientation();
            MeshEditor.Append(m, other);
            MeshMeasurements.MassProperties(m, out double mass, out _, out double[,] tensor);
            Assert.Equal(0.0, mass, 12);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    Assert.Equal(8 * ((i == j ? p.LengthSquared - q.LengthSquared : 0) - p[i] * p[j] + q[i] * q[j]), tensor[i, j], 9);
        }

        // ---- Genus ----

        // a surface of n x n cells whose sides are glued: a torus, or with a twist a Klein bottle
        static DMesh3 Glued(int n, bool twist)
        {
            var rand = new Random(1);
            var m = new DMesh3();
            for (int i = 0; i < n * n; ++i)
                m.AppendVertex(new Vector3d(rand.NextDouble(), rand.NextDouble(), rand.NextDouble()));
            Func<int, int, int> id = (i, j) => {
                if (j >= n) {
                    j -= n;
                    if (twist) i = 2 * n - i;
                }
                return j * n + i % n;
            };
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    Assert.True(m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1)) >= 0);
                    Assert.True(m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1)) >= 0);
                }
            }
            return m;
        }

        [Fact]
        public void Genus_OfOneSidedSurfaces_IsNotValid()
        {
            var plane = new DMesh3();       // the projective plane with 6 vertices
            for (int i = 0; i < 6; ++i) plane.AppendVertex(new Vector3d(i, i * i, i * i * i));
            foreach (var (a, b, c) in new[] { (0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5), (0, 5, 1), (1, 2, 4), (2, 3, 5), (3, 4, 1), (4, 5, 2), (5, 1, 3) })
                Assert.True(plane.AppendTriangle(a, b, c) >= 0);
            foreach (DMesh3 m in new[] { plane, Glued(5, true), Glued(8, true) }) {
                Assert.True(m.IsClosed());
                var g = MeshMeasurements.Genus(m);
                Assert.Equal((false, true, -1), (g.Valid, g.IsNotOrientable, g.Genus));
                Assert.False(g.HasBoundary || g.HasBowtieVertices || g.MultipleConnectedComponents);
            }
        }

        [Fact]
        public void Genus_IgnoresTheOrientationOfTheTriangles()
        {
            var rand = new Random(2);
            foreach (var (mesh, genus) in new[] { (Glued(5, false), 1), (Glued(9, false), 1), (Box(Vector3d.Zero, Vector3d.One, 4), 0) }) {
                for (int k = 0; k < 20; ++k) {
                    var m = new DMesh3(mesh);
                    foreach (int t in m.TriangleIndices().ToArray())
                        if (k > 0 && rand.Next(20) < k) m.ReverseTriOrientation(t);
                    var g = MeshMeasurements.Genus(m);
                    Assert.Equal((true, false, genus), (g.Valid, g.IsNotOrientable, g.Genus));
                }
            }
        }

        // ---- MeshHausdorffDistance: cancelled ----

        [Fact]
        public void Hausdorff_CancelledAtAnyPoll_ClaimsNothingItDoesNotKnow()
        {
            // A is a part of B: the first direction measures 0, the second one about 5
            DMesh3 a = new Sphere3Generator_NormalizedCube() { EdgeVertices = 4 }.Generate().MakeDMesh(), b = new DMesh3(a);
            DMesh3 far = new Sphere3Generator_NormalizedCube() { EdgeVertices = 3 }.Generate().MakeDMesh();
            MeshTransforms.Translate(far, new Vector3d(5, 0.3, 0));
            MeshEditor.Append(b, far);
            int all = 0;
            var full = new MeshHausdorffDistance(a, b) { Tolerance = 1e-3, PatchBound = false, CancelF = () => { ++all; return false; } };
            Assert.True(full.Compute());
            Assert.True(full.Converged && full.LowerBound > 4.9);
            Assert.True(all > 2);
            for (int stop = 1; stop <= all; ++stop) {
                int polls = 0;
                var h = new MeshHausdorffDistance(a, b) { Tolerance = 1e-3, PatchBound = false, CancelF = () => ++polls >= stop };
                Assert.False(h.Compute());
                Assert.False(h.Converged && h.UpperBound < full.LowerBound);
                Assert.True(double.IsNaN(h.UpperBound) || h.UpperBound >= full.LowerBound, "poll " + stop + ": " + h.LowerBound + " to " + h.UpperBound);
                Assert.True(double.IsNaN(h.LowerBound) || h.LowerBound <= full.UpperBound);
            }
        }

        // ---- MeshTopology ----

        [Fact]
        public void Topology_OfAnotherMeshWithTheSameTimeStamp()
        {
            DMesh3 a = Box(Vector3d.Zero, Vector3d.One), b = Grid(3);
            while (b.ShapeTimestamp < a.ShapeTimestamp) b.SetVertex(0, b.GetVertex(0));
            while (a.ShapeTimestamp < b.ShapeTimestamp) a.SetVertex(0, a.GetVertex(0));
            foreach (bool ignore in new[] { false, true }) {
                var t = new MeshTopology(a) { IgnoreTimestamp = ignore };
                t.Compute();
                Assert.Equal((24, 0), (t.CreaseEdges.Count, t.BoundaryEdges.Count));
                t.Mesh = b;
                t.Compute();
                Assert.Equal((0, 8), (t.CreaseEdges.Count, t.BoundaryEdges.Count));
            }
        }

        [Fact]
        public void Topology_IgnoreTimestamp_KeepsTheElementsWhenTheMeshChanges()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            foreach (bool ignore in new[] { false, true }) {
                var t = new MeshTopology(m) { CreaseAngle = 30, IgnoreTimestamp = ignore };
                t.Compute();
                var creases = t.CreaseEdges;
                Assert.Equal(24, creases.Count);
                t.Compute();
                Assert.Same(creases, t.CreaseEdges);
                m.SetVertex(0, m.GetVertex(0));
                t.Compute();
                Assert.Equal(ignore, ReferenceEquals(creases, t.CreaseEdges));
                t.CreaseAngle = 100;                // (another question about the same mesh)
                t.Compute();
                Assert.Empty(t.CreaseEdges);
            }
        }

        [Fact]
        public void Topology_IgnoreTimestamp_KeepsElementsFilledInByTheCaller()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            var mine = new HashSet<int>() { m.EdgeIndices().First() };
            foreach (bool ignore in new[] { false, true }) {
                var t = new MeshTopology(m) { IgnoreTimestamp = ignore, CreaseEdges = mine, AllEdges = mine };
                t.CreaseAngle = 40;
                t.Compute();
                Assert.Equal(ignore, ReferenceEquals(mine, t.AllEdges));
                Assert.Equal(ignore ? 1 : 24, t.CreaseEdges.Count);
                t.IgnoreTimestamp = false;          // (computed from now on)
                t.Compute();
                Assert.Equal(24, t.CreaseEdges.Count);
                t.IgnoreTimestamp = true;
                t.CreaseAngle = 100;
                t.Compute();
                Assert.Empty(t.CreaseEdges);
            }
        }

        [Fact]
        public void Topology_FoldsOfTrianglesTurnedTheWrongWay()
        {
            foreach (bool turned in new[] { false, true }) {
                for (int angle = 0; angle <= 180; angle += 5) {
                    if (angle == 30) continue;
                    double w = angle * MathUtil.Deg2Rad;
                    var m = new DMesh3();
                    foreach (var v in new[] { Vector3d.Zero, Vector3d.AxisY, new Vector3d(-1, 0.5, 0), new Vector3d(Math.Cos(w), 0.5, Math.Sin(w)) })
                        m.AppendVertex(v);
                    m.AppendTriangle(0, 1, 2);
                    if (turned) m.AppendTriangle(0, 1, 3); else m.AppendTriangle(1, 0, 3);
                    var t = new MeshTopology(m) { CreaseAngle = 30 };
                    t.Compute();
                    Assert.True(t.CreaseEdges.Contains(m.FindEdge(0, 1)) == (angle > 30), angle + " degrees, turned: " + turned);
                }
            }
        }

        // ---- RegionOperator ----

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Region_VerticesBack_AfterTheTrianglesWentBack(bool split)
        {
            DMesh3 m = Grid(8);
            m.EnableVertexNormals(Vector3f.AxisY);
            int[] patch = m.TriangleIndices().Where(t => Math.Abs(m.GetTriCentroid(t).x) < 2 && Math.Abs(m.GetTriCentroid(t).z) < 2).ToArray();
            var op = new RegionOperator(m, patch);
            DMesh3 sub = op.Region.SubMesh;
            if (split)
                Assert.Equal(MeshResult.Ok, sub.SplitEdge(sub.EdgeIndices().First(e => !sub.IsBoundaryEdge(e)), out _));
            Assert.True(op.BackPropropagate());
            var expected = m.VertexIndices().ToDictionary(v => v, v => m.GetVertex(v));
            foreach (int v in sub.VertexIndices().ToArray()) {
                if (sub.IsBoundaryVertex(v)) continue;
                sub.SetVertex(v, sub.GetVertex(v) + new Vector3d(0, 1 + v, 0));
                sub.SetVertexNormal(v, new Vector3f(v, 0, 0));
                expected[op.ReinsertSubToBaseMapV[v]] = sub.GetVertex(v);
            }
            Assert.True(op.BackPropropagateVertices());
            foreach (int v in m.VertexIndices())
                Assert.Equal(expected[v], m.GetVertex(v));
            foreach (int v in sub.VertexIndices())
                Assert.Equal(sub.GetVertexNormal(v), m.GetVertexNormal(op.ReinsertSubToBaseMapV[v]));

            // a vertex the base mesh does not have: the others go back, and the answer is false
            sub.SplitEdge(sub.EdgeIndices().First(e => !sub.IsBoundaryEdge(e)), out DMesh3.EdgeSplitInfo added);
            Assert.False(op.ReinsertSubToBaseMapV.Contains(added.vNew));
            Assert.False(op.BackPropropagateVertices());
            foreach (int v in m.VertexIndices())
                Assert.Equal(expected[v], m.GetVertex(v));
        }

        [Fact]
        public void Region_VerticesBack_WithoutTheTriangles()
        {
            DMesh3 m = Grid(8);
            int[] patch = m.TriangleIndices().Where(t => Math.Abs(m.GetTriCentroid(t).x) < 2 && Math.Abs(m.GetTriCentroid(t).z) < 2).ToArray();
            var op = new RegionOperator(m, patch);
            DMesh3 sub = op.Region.SubMesh;
            var expected = m.VertexIndices().ToDictionary(v => v, v => m.GetVertex(v));
            foreach (int v in sub.VertexIndices().ToArray()) {
                sub.SetVertex(v, sub.GetVertex(v) + new Vector3d(0, 1 + v, 0));
                expected[op.Region.SubToBaseV[v]] = sub.GetVertex(v);
            }
            Assert.True(op.BackPropropagateVertices());
            foreach (int v in m.VertexIndices())
                Assert.Equal(expected[v], m.GetVertex(v));
            sub.SplitEdge(sub.EdgeIndices().First(e => !sub.IsBoundaryEdge(e)), out _);
            Assert.False(op.BackPropropagateVertices());
            foreach (int v in m.VertexIndices())
                Assert.Equal(expected[v], m.GetVertex(v));
        }

        // ---- ParallelStream ----

        [Fact]
        public void ParallelStream_RunsAgainAfterAFailure()
        {
            bool fail = true;
            int made = 0;
            var got = new List<int>();
            var stream = new ParallelStream<int, int>();
            stream.ProducerF = i => { Interlocked.Increment(ref made); return i; };
            stream.ConsumerF = i => {
                if (fail) {
                    // (wait until more items are in the queue; on one processor the items come one by one, and there is no queue)
                    var clock = System.Diagnostics.Stopwatch.StartNew();
                    while (Volatile.Read(ref made) < 20 && clock.ElapsedMilliseconds < 200) Thread.Yield();
                    throw new InvalidOperationException("stop");
                }
                got.Add(i);
            };
            Assert.Contains("stop", Assert.Throws<Exception>(() => stream.Run(Enumerable.Range(0, 100))).Message);
            fail = false;
            for (int k = 0; k < 2; ++k) {
                got.Clear();
                stream.Run(Enumerable.Range(1000, 5));
                Assert.Equal(Enumerable.Range(1000, 5), got);
            }
        }
    }
}

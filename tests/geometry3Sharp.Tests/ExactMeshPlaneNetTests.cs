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

        static double Winding(DMesh3 m, Vector3d x)
        {
            double sum = 0;
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(t, ref a, ref b, ref c);
                sum += MathUtil.TriSolidAngle(a, b, c, ref x);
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
            // tetrahedra with their bases in the plane 0, up and down, and two of them over the same base (their bases cancel)
            for (int i = 0; i < 24; ++i) {
                Vector3d a = at(0, rand.NextDouble(), rand.NextDouble()), b = at(0, rand.NextDouble(), rand.NextDouble()), c = at(0, rand.NextDouble(), rand.NextDouble());
                for (int k = 0; k < (i < 4 ? 2 : 1); ++k) {
                    Vector3d d = at((i + k) % 2 == 0 ? 0.5 : -0.5, 0.5, 0.5);
                    bool turn = ((b - a).Cross(c - a).Dot(d - a) < 0) == (i % 5 != 0);
                    Vector3d p = turn ? c : b, q = turn ? b : c;
                    foreach (var t in new[] { (a, p, q), (a, d, p), (p, d, q), (q, d, a) })
                        cycle.AppendTriangle(cycle.AppendVertex(t.Item1), cycle.AppendVertex(t.Item2), cycle.AppendVertex(t.Item3));
                }
            }
            var net = new ExactMeshPlaneNet();
            DMesh3 r = net.Apply(cycle);
            Assert.Equal(1, net.PlanesReplaced);
            Assert.Equal(0, net.PlanesFailed);
            Assert.True(ExactMeshBoolean.IsWindingClosed(r));
            Assert.Equal(r.MaxVertexID, net.AddedVertices.Length);
            var given = new HashSet<Vector3d>(cycle.Vertices());
            foreach (int v in r.VertexIndices())
                Assert.Equal(given.Contains(r.GetVertex(v)) == false, net.AddedVertices[v]);
            double most = 0;
            foreach (Vector3d x in Probes(cycle.GetBounds(), 300)) {
                if (Math.Abs(x[axis]) < 1e-3) continue;
                double w = Winding(cycle, x);
                Assert.True(Math.Abs(Winding(r, x) - w) < 1e-6, $"{x}: {Winding(r, x)} and {w}");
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
            var net = new ExactMeshPlaneNet();
            DMesh3 r = net.Apply(cycle);
            Assert.Equal(1, net.Planes);
            if (crossing) {
                Assert.Equal(1, net.PlanesFailed);
                Assert.Same(cycle, r);
                return;
            }
            Assert.Equal(1, net.PlanesReplaced);
            Assert.Equal(0, net.PlanesFailed);
            Assert.True(ExactMeshBoolean.IsWindingClosed(r));
            Assert.DoesNotContain(true, net.AddedVertices);
            var given = new HashSet<Vector3d>(cycle.Vertices());
            Assert.All(r.Vertices(), v => Assert.Contains(v, given));
            double most = 0;
            foreach (Vector3d x in Probes(cycle.GetBounds(), 300)) {
                if (Math.Abs(slope * x[(axis + 1) % 3] - x[(axis + 2) % 3]) < 1e-3) continue;
                double w = Winding(cycle, x);
                Assert.True(Math.Abs(Winding(r, x) - w) < 1e-6, $"{x}: {Winding(r, x)} and {w}");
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
            var plain = new ExactMeshSweptVolume(tool, path) { BooleanCreatedHook = b => { lock (ops) ops.Add(b); } };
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
            DMesh3 tool = Gear(10, cavity);
            // (a short path keeps a part of the cavity)
            Vector3d[] path = cavity ? stairs.Take(3).Select(p => 0.25 * p).ToArray() : stairs;
            var plain = new ExactMeshSweptVolume(tool, path);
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
// (the points of the arrangement; the short path of the hollow gear has few strips that overlap)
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
                Assert.Equal(2, shells.Count);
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
        public void Sweep_WithGroups_IsNotMerged_AndTheMergeIsOffByDefault()
        {
            DMesh3 tool = Gear(5, false);
            Assert.False(new ExactMeshSweptVolume().MergePlanes);
            var plain = new ExactMeshSweptVolume(tool, stairs) { TrackSegmentGroups = true };
            var op = new ExactMeshSweptVolume(tool, stairs) { TrackSegmentGroups = true, MergePlanes = true };
            Assert.True(plain.Compute(), plain.Error);
            Assert.True(op.Compute(), op.Error);
            Assert.Null(op.LastPlaneNet);
            AssertSameMesh(plain.Result, op.Result);
        }
    }
}

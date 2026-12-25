// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The merge of AdaptiveDualContouring (the default of DualContouring) must not lose surface (bug hunt R5, issue 3930, finding 2): what is compared
    /// is the result against the uniform contour it is made of (Tolerance 0), whose own size is checked against the shape.
    /// </summary>
    public class AdaptiveDualContouringLostSurfaceTests
    {
        class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Ball(Vector3d p, double x, double r) { return p.Distance(new Vector3d(x, 5, 5)) - r; }
        // a rod along x from x0 to x1 around the line y = z = 5
        static double Rod(Vector3d p, double r, double x0, double x1)
        {
            double y = p.y - 5, z = p.z - 5;
            return Math.Max(Math.Sqrt(y * y + z * z) - r, Math.Max(x0 - p.x, p.x - x1));
        }
        static double Block(Vector3d p) { return Math.Max(Math.Abs(p.x - 5) - 2.6, Math.Max(Math.Abs(p.y - 5) - 3.4, Math.Abs(p.z - 5) - 3.3)); }
        static double Plane(Vector3d p) { return new Vector3d(0.3, 0.2, 1).Normalized.Dot(p - new Vector3d(8, 5, 5)); }

        // shapes in a box of 16 x 10 x 10 cells of size 1; rods of radius 0.2: every Hermite plane is within the default tolerance 0.25 of the axis
        static Func<Vector3d, double> Shape(string name)
        {
            switch (name) {
                case "wire": return p => Rod(p, 0.2, 1.5, 13.4);
                case "antenna": return p => Math.Min(Ball(p, 4, 2.4), Rod(p, 0.2, 4, 13.4));
                case "barbell": return p => Math.Min(Math.Min(Ball(p, 4, 2.4), Ball(p, 11, 2.4)), Rod(p, 0.2, 4, 11));
                case "drilled": return p => Math.Max(Block(p), -Rod(p, 0.2, -100, 100));
                case "cavity": return p => Math.Max(Block(p), -(p.Distance(new Vector3d(5.02, 5.01, 5.03)) - 0.25));
                case "crumb": return p => Math.Min(Block(p), p.Distance(new Vector3d(12.02, 5.01, 5.03)) - 0.25);
                case "sheet": return Plane;                                                         // open: it leaves the box on all sides
                case "level sheet": return p => p.z - 5.3;
                case "sheet with a wire": return p => Math.Min(Plane(p), Rod(new Vector3d(p.z + 5, p.x - 3, p.y), 0.2, 5, 13.5));
                default: throw new ArgumentException(name);
            }
        }

        static AdaptiveDualContouring Contour(Func<Vector3d, double> f, AxisAlignedBox3d bounds, double cell, double tolerance, bool parallel = true)
        {
            var ad = new AdaptiveDualContouring() { Implicit = new Fn(f), InsideIsLess = true, Bounds = bounds, CellSize = cell, Tolerance = tolerance, ParallelCompute = parallel };
            ad.Generate();
            return ad;
        }
        static readonly AxisAlignedBox3d Grid = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(16, 10, 10));

        // the Euler characteristic of each part with triangles, sorted, and the number of border edges
        static string Topology(DMesh3 m)
        {
            var part = new int[m.MaxVertexID];
            for (int v = 0; v < part.Length; ++v) part[v] = v;
            Func<int, int> find = v => { while (part[v] != v) v = part[v] = part[part[v]]; return v; };
            foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); part[find(ev.a)] = find(ev.b); }
            var euler = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices()) if (m.GetVtxEdgeCount(v) > 0) { int n; euler.TryGetValue(find(v), out n); euler[find(v)] = n + 1; }
            foreach (int e in m.EdgeIndices()) euler[find(m.GetEdgeV(e).a)]--;
            foreach (int t in m.TriangleIndices()) euler[find(m.GetTriangle(t).a)]++;
            return "parts " + string.Join(" ", euler.Values.OrderBy(x => x)) + ", border edges " + m.EdgeIndices().Count(e => m.IsBoundaryEdge(e));
        }

        // the largest distance from a vertex of a to the surface b
        static double Farthest(DMesh3 a, DMesh3 b)
        {
            if (b.TriangleCount == 0) return a.TriangleCount == 0 ? 0 : double.PositiveInfinity;
            var tree = new DMeshAABBTree3(b, true);
            double worst = 0;
            foreach (int v in a.VertexIndices()) {
                if (a.GetVtxEdgeCount(v) == 0) continue;
                double d;
                tree.FindNearestTriangle(a.GetVertex(v), out d);
                worst = Math.Max(worst, d);
            }
            return Math.Sqrt(worst);
        }

        static void AssertNothingLost(AdaptiveDualContouring uniform, AdaptiveDualContouring merged, double cells, string context)
        {
            Assert.True(Topology(uniform.Mesh) == Topology(merged.Mesh), context + ": uniform " + Topology(uniform.Mesh) + ", merged " + Topology(merged.Mesh));
            double lost = Farthest(uniform.Mesh, merged.Mesh) / merged.CellSize;
            Assert.True(lost <= cells, context + ": a vertex of the uniform contour is " + lost + " cells from the result");
            Assert.True(merged.SelfIntersectionFree, context);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(merged.Mesh));
            Assert.True(MeshRobustRepair.NotCleanReason(uniform.Mesh, true) == MeshRobustRepair.NotCleanReason(merged.Mesh, true), context + ": " + MeshRobustRepair.NotCleanReason(merged.Mesh, true));
        }

        // (minX, maxX: the shape's extent along x, so that the uniform contour is known to hold it)
        [Theory]
        [InlineData("wire", "parts 2, border edges 0", 1.5, 13.4, 1)]
        [InlineData("antenna", "parts 2, border edges 0", 1.6, 13.4, 1.2)]
        [InlineData("barbell", "parts 2, border edges 0", 1.6, 13.4, 1.2)]
        [InlineData("drilled", "parts 0, border edges 0", 2.4, 7.6, 1.2)]
        [InlineData("cavity", "parts 2 2, border edges 0", 2.4, 7.6, 1.2)]
        [InlineData("crumb", "parts 2 2, border edges 0", 2.4, 12.27, 1.2)]
        [InlineData("sheet", null, 0, 16, 1.2)]
        [InlineData("level sheet", null, 0, 16, 1.2)]
        [InlineData("sheet with a wire", null, 0, 16, 1.2)]
        public void ThinAndOpenShapes_KeepAllTheirSurface(string shape, string topology, double minX, double maxX, double factor)
        {
            var uniform = Contour(Shape(shape), Grid, 1, 0);
            if (topology != null) Assert.Equal(topology, Topology(uniform.Mesh));
            AxisAlignedBox3d b = uniform.Mesh.CachedBounds;
            Assert.InRange(b.Min.x, minX - 1, minX + 1);
            Assert.InRange(b.Max.x, maxX - 1, maxX + 1);
            var merged = Contour(Shape(shape), Grid, 1, 0.25);
            AssertNothingLost(uniform, merged, 1.0, shape);
            // still a merge: nothing falls back to the uniform contour
            Assert.True(factor * merged.Mesh.TriangleCount <= uniform.Mesh.TriangleCount, merged.Mesh.TriangleCount + " of " + uniform.Mesh.TriangleCount + " triangles");
        }

        // everything at its default, the case of the report: a plane through the middle of the box
        [Theory]
        [InlineData(0.3, 0.2, 1.0, 0.2)]
        [InlineData(0.3, 0.2, 1.0, 0.05)]
        [InlineData(0.0, 0.0, 1.0, 0.1)]
        public void DualContouring_DefaultOptions_KeepsAnOpenPlane(double nx, double ny, double nz, double cell)
        {
            Vector3d n = new Vector3d(nx, ny, nz).Normalized;
            var dc = new DualContouring() { Implicit = new Fn(p => n.Dot(p)), InsideIsLess = true, CellSize = cell, Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.0) };
            dc.Generate();
            double area = dc.Mesh.TriangleIndices().Sum(t => dc.Mesh.GetTriArea(t));
            // the plane over the square of side 2 has the area 4 / n.z; the contour ends within a cell of the box's border
            Assert.InRange(area, 4 / n.z * Math.Pow(1 - cell, 2), 4 / n.z * Math.Pow(1 + cell, 2));
            Assert.True(dc.SelfIntersectionFree);
            foreach (Vector3d v in dc.Mesh.Vertices()) Assert.InRange(n.Dot(v), -0.25 * cell, 0.25 * cell);        // (the tolerance)
        }

        static Func<Vector3d, double> RandomShape(Random random, double cell, int kind)
        {
            Func<double, double, double> u = (a, b) => a + (b - a) * random.NextDouble();
            Func<Vector3d> direction = () => new Vector3d(u(-1, 1), u(-1, 1), u(-1, 1)).Normalized;
            if (kind == 0) {        // an open sheet, flat or slightly bent
                Vector3d n = direction();
                double offset = u(-0.3, 0.3), wave = random.Next(2) * u(0, 0.1);
                return p => n.Dot(p) - offset - wave * Math.Sin(4 * p.x) * Math.Cos(3 * p.y);
            }
            // boxes, balls and rods, half of their sizes about a cell; the later ones added or cut out
            var parts = new List<Tuple<bool, Func<Vector3d, double>>>();
            int count = random.Next(2, 5);
            for (int i = 0; i < count; ++i) {
                var c = new Vector3d(u(-0.4, 0.4), u(-0.4, 0.4), u(-0.4, 0.4));
                Matrix3d turn = Matrix3d.AxisAngleD(direction(), u(0, 180));
                Func<double> size = () => i > 0 && random.Next(2) == 0 ? cell * u(0.1, 1.5) : u(0.2, 0.7);
                double a = size(), b = size(), l = u(0.3, 0.8);
                int form = random.Next(3);
                parts.Add(Tuple.Create(i > 0 && random.Next(2) == 0, (Func<Vector3d, double>)(p => {
                    Vector3d q = turn * (p - c);
                    if (form == 0) return q.Length - a;
                    if (form == 1) return Math.Max(Math.Abs(q.x) - a, Math.Max(Math.Abs(q.y) - b, Math.Abs(q.z) - l));
                    return Math.Max(Math.Sqrt(q.x * q.x + q.y * q.y) - a, Math.Abs(q.z) - l);
                })));
            }
            return p => {
                double f = double.MaxValue;
                foreach (var part in parts) f = part.Item1 ? Math.Max(f, -part.Item2(p)) : Math.Min(f, part.Item2(p));
                return f;
            };
        }

        static void ContourRandom(int seed, int kind, out AdaptiveDualContouring uniform, out AdaptiveDualContouring merged)
        {
            var random = new Random(seed);
            double cell = 0.06 + 0.08 * random.NextDouble();
            Func<Vector3d, double> f = RandomShape(random, cell, kind);
            var box = new AxisAlignedBox3d(new Vector3d(-1.5 - 0.1 * random.NextDouble(), -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            uniform = Contour(f, box, cell, 0);
            merged = Contour(f, box, cell, 0.25);
            AssertNothingLost(uniform, merged, 2, "kind " + kind + ", seed " + seed);
        }

        [Theory]
        [InlineData(0, 0.235)]
        [InlineData(1, 0.39)]
        public void RandomShapes_KeepTheTopologyOfTheUniformContour(int kind, double share)
        {
            double all = 0, left = 0;
            for (int seed = 0; seed < 60; ++seed) {
                AdaptiveDualContouring uniform, merged;
                ContourRandom(seed, kind, out uniform, out merged);
                all += 1;
                left += (double)merged.Mesh.TriangleCount / Math.Max(1, uniform.Mesh.TriangleCount);
            }
            // (still a merge: the clusters taken back are those that lost something, not all)
            Assert.True(left / all < share, "mean share of the triangles left: " + left / all);
        }

        // Nearly parallel planes can meet far from the surface: a merged vertex must not leave it (a corner of this tilted plate came out
        // 2.7 cells away)
        [Fact]
        public void MergedVertex_StaysNearTheUniformContour()
        {
            Func<Vector3d, double> plate = p => Math.Max(Math.Max(Math.Abs(p.x - 8.4) - 3.2, Math.Abs(p.y - 6) - 1.8),
                Math.Abs(p.z - 5 + 0.065 * p.x + 0.11 * p.y) - 0.2);
            DMesh3 uniform = Contour(plate, Grid, 1, 0).Mesh, merged = Contour(plate, Grid, 1, 0.25).Mesh;
            Assert.Equal(Topology(uniform), Topology(merged));
            Assert.InRange(Farthest(merged, uniform), 0, 1.0);
            Assert.InRange(Farthest(uniform, merged), 0, 1.0);
            Assert.True(merged.TriangleCount < uniform.TriangleCount / 2);
        }

        // far from the origin the signs of the volumes are still known: no part seems turned over, so the merge goes as far as at the origin
        [Fact]
        public void RandomShapes_FarFromTheOrigin_KeepTheirPartsAndDirection()
        {
            var far = new Vector3d(1 << 26, -(1 << 26), 1 << 26);
            double left = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var random = new Random(seed);
                double cell = 0.06 + 0.08 * random.NextDouble();
                Func<Vector3d, double> f = RandomShape(random, cell, 1);
                var box = new AxisAlignedBox3d(far - 1.5 * Vector3d.One, far + 1.5 * Vector3d.One);
                AdaptiveDualContouring uniform = Contour(p => f(p - far), box, cell, 0), merged = Contour(p => f(p - far), box, cell, 0.25);
                AssertNothingLost(uniform, merged, 2, "seed " + seed);
                left += (double)merged.Mesh.TriangleCount / Math.Max(1, uniform.Mesh.TriangleCount);
            }
            Assert.True(left / 40 < 0.4, "mean share of the triangles left: " + left / 40);
        }

        // a thin part whose clusters are all disks and collapsed onto each other: only the largest are taken back (630 triangles, 658 with all)
        [Fact]
        public void ThinPartOfDisks_GivesBackItsLargestClustersOnly()
        {
            AdaptiveDualContouring uniform, merged;
            ContourRandom(249, 1, out uniform, out merged);
            Assert.InRange(merged.Mesh.TriangleCount, 1, 640);
        }

        // results that had lost nothing stay as they were, bit for bit (digests from master before the check)
        [Theory]
        [InlineData("ball", "732 12c54b3441503f39")]
        [InlineData("block", "32 63cf8f375e2de5ca")]
        [InlineData("turned block", "1256 8245dbd477038163")]
        [InlineData("two balls", "1628 8713f9428e8e9e18")]
        public void ResultsThatLostNothing_StayBitForBit(string shape, string digest)
        {
            // (a turn of exact numbers, without sine and cosine, whose last bit differs between platforms)
            var turn = new Matrix3d(0.6, -0.8, 0, 0.64, 0.48, -0.6, 0.48, 0.36, 0.8);
            Func<Vector3d, double> f = p => Ball(p, 5, 3.3);
            if (shape == "block") f = Block;
            if (shape == "turned block") f = p => Block(turn * (p - new Vector3d(5, 5, 5)) + new Vector3d(5, 5, 5));
            if (shape == "two balls") f = p => Math.Min(Ball(p, 5, 3.3), Ball(p, 10, 3.1));
            var merged = Contour(f, Grid, 0.25, 0.25);
            AssertNothingLost(Contour(f, Grid, 0.25, 0), merged, 1.5, shape);
            ulong h = 14695981039346656037UL;
            Action<long> add = v => { h ^= (ulong)v; h *= 1099511628211UL; };
            foreach (Vector3d v in merged.Mesh.Vertices()) for (int k = 0; k < 3; ++k) add(BitConverter.DoubleToInt64Bits(v[k]));
            foreach (Index3i t in merged.Mesh.Triangles()) for (int k = 0; k < 3; ++k) add(t[k]);
            Assert.Equal(digest, merged.Mesh.TriangleCount + " " + h.ToString("x16"));
        }

        [Fact]
        public void EmptyResult_IsSelfIntersectionFree()
        {
            foreach (double tolerance in new[] { 0, 0.25 }) {
                var ad = Contour(p => p.Length + 1, Grid, 1, tolerance);
                Assert.Equal(0, ad.Mesh.TriangleCount);
                Assert.True(ad.SelfIntersectionFree && ad.BaseSelfIntersectionFree, "tolerance " + tolerance);
            }
        }

        [Theory]
        [InlineData("barbell")]
        [InlineData("sheet")]
        public void InvariantOverAllSimilarities(string shape)
        {
            DMesh3 plain = null;
            foreach (Similarity s in Similarity.All()) {
                Func<Vector3d, double> f = p => s.Scale * Shape(shape)(s.Inverse(p));
                var box = new AxisAlignedBox3d(s.Apply(Grid.Corner(0)));
                for (int c = 1; c < 8; ++c) box.Contain(s.Apply(Grid.Corner(c)));
                var uniform = Contour(f, box, s.Scale, 0);
                var merged = Contour(f, box, s.Scale, 0.25);
                AssertNothingLost(uniform, merged, 1.0, shape + ", " + s.Name);
                Assert.True(merged.Clusters > 0);
                if (plain == null) plain = merged.Mesh;
                else if (s.IsExact) Assert.Equal("", Invariance.GeometricDifference(plain, Invariance.MappedBack(merged.Mesh, s)));
            }
        }

        [Fact]
        public void ParallelEqualsSerial_AndASecondRunIsTheSame()
        {
            foreach (string shape in new[] { "antenna", "drilled", "sheet with a wire" }) {
                var serial = Contour(Shape(shape), Grid, 1, 0.25, false);
                var parallel = Contour(Shape(shape), Grid, 1, 0.25, true);
                Assert.Equal("", Invariance.Difference(serial.Mesh, parallel.Mesh));
                DMesh3 first = parallel.Mesh;
                parallel.Generate();
                Assert.Equal("", Invariance.Difference(first, parallel.Mesh));
            }
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DMeshAABBTree3.FastWindingFor and FastWindingFloat (#2429): the comparisons and the stored float of FastWindingNumber, bit for bit, from a sum with one arc tangent
    /// (docs/internal/design/FAST_WINDING_DECISIONS.md). The oracle is FastWindingNumber itself
    /// </summary>
    public class FastWindingDecisionTests
    {
        static readonly double[] Thresholds = { 0.5, 0, 0.25, 1, -0.5 };

        static DMesh3 Sphere(double radius, int n, Vector3d center)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            MeshTransforms.Translate(m, center);
            return m;
        }
        static DMesh3 Box(double half, int n)
        {
            return new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, half * Vector3d.One), EdgeVertices = n }.Generate().MakeDMesh();
        }
        static DMesh3 Together(params DMesh3[] meshes)
        {
            var r = new DMesh3();
            foreach (DMesh3 m in meshes) MeshEditor.Append(r, m);
            return r;
        }
        // open: triangles missing, turned and stored twice
        static DMesh3 Damaged(DMesh3 m, int seed)
        {
            var rnd = new Random(seed);
            var r = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                if (rnd.NextDouble() < 0.05) continue;
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
                bool turn = rnd.NextDouble() < 0.05;
                for (int q = rnd.NextDouble() < 0.1 ? 2 : 1; q > 0; --q)
                    r.AppendTriangle(r.AppendVertex(a), r.AppendVertex(turn ? c : b), r.AppendVertex(turn ? b : c));
            }
            return r;
        }
        static DMesh3 Shape(string name)
        {
            switch (name) {
                case "box": return Box(1, 9);
                case "damaged": return Damaged(Together(Sphere(1, 14, Vector3d.Zero), Sphere(0.5, 8, new Vector3d(0.8, 0.1, 0))), 3);
                // 24 around the same point: the sum has 24 full turns there, all the same way (or, turned, the other way)
                case "many": return Together(Enumerable.Range(0, 24).Select(i => Sphere(1 + 0.02 * i, 6, Vector3d.Zero)).ToArray());
                case "many turned": { DMesh3 m = Shape("many"); m.ReverseOrientation(); return m; }
                default: throw new ArgumentException(name);
            }
        }
        // anywhere in and around the mesh, close to its triangles, and on their corners, edges and planes
        static List<Vector3d> Points(DMesh3 m, int n, int seed)
        {
            var rnd = new Random(seed);
            AxisAlignedBox3d box = m.CachedBounds;
            int[] tris = m.TriangleIndices().ToArray();
            var points = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                int t = tris[rnd.Next(tris.Length)];
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
                Func<double> r = () => rnd.NextDouble() - 0.5;
                switch (i % 9) {
                    case 0: points.Add(a); break;
                    case 1: points.Add((a + b) / 2); break;
                    case 2: points.Add((a + b + c) / 3); break;
                    case 3: points.Add(a + 2 * (b - a)); break;       // on the line of an edge
                    case 4: points.Add(a + 3 * (b - a) - (c - a)); break;       // in the plane
                    case 5: points.Add((a + b + c) / 3 + 1e-9 * box.DiagonalLength * new Vector3d(r(), r(), r())); break;
                    case 6: points.Add((a + b + c) / 3 + 0.02 * box.DiagonalLength * new Vector3d(r(), r(), r())); break;
                    // (outside the reach of the expansion of the whole mesh, which FastWindingNumber never takes)
                    case 7: points.Add(box.Center + (1.2 + 0.8 * rnd.NextDouble()) * box.DiagonalLength * new Vector3d(r(), r(), r()).Normalized); break;
                    default: points.Add(box.Center + 1.6 * new Vector3d(r() * box.Width, r() * box.Height, r() * box.Depth)); break;
                }
            }
            points.Add(box.Center + 1e4 * box.Extents);
            return points;
        }
        static DMeshAABBTree3 Asked(DMesh3 m, double beta)
        {
            var tree = new DMeshAABBTree3(m, true) { FWNBeta = beta };
            tree.FastWindingNumber(m.CachedBounds.Center);
            // (the fast sum starts after a number of queries)
            for (int i = 0; i < 64; ++i)
                tree.FastWindingFor(m.CachedBounds.Center, 0.5);
            return tree;
        }
        static void SameDecisions(DMeshAABBTree3 tree, Vector3d p, string at)
        {
            double w = tree.FastWindingNumber(p);
            // (w itself as the threshold: the closest call there is)
            foreach (double t in Thresholds.Concat(new[] { w, BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(w) + 1) })) {
                double f = tree.FastWindingFor(p, t);
                Assert.True(w.CompareTo(t) == f.CompareTo(t) && w.CompareTo(-t) == f.CompareTo(-t), at + ": " + w + " and " + f + " at " + t);
            }
            double three = tree.FastWindingFor(p, 0.5, w, 0.25);
            Assert.True(w.CompareTo(0.5) == three.CompareTo(0.5) && w == three, at);
            three = tree.FastWindingFor(p, 0.5, 0.25, w);
            Assert.True(w.CompareTo(0.25) == three.CompareTo(0.25) && w == three, at);
            Assert.True(BitConverter.DoubleToInt64Bits((float)w) == BitConverter.DoubleToInt64Bits(tree.FastWindingFloat(p)), at + ": " + (float)w + " and " + tree.FastWindingFloat(p));
        }

        [Theory]
        [InlineData("box", 1.5)]
        [InlineData("box", 2.0)]
        [InlineData("damaged", 1.5)]
        [InlineData("damaged", 2.0)]
        [InlineData("many", 1.5)]
        [InlineData("many turned", 2.0)]
        public void SameAsTheWindingNumber_InEveryFrame(string shape, double beta)
        {
            DMesh3 m = Shape(shape);
            List<Vector3d> points = Points(m, 160, 1);
            foreach (Similarity s in Similarity.All()) {
                DMeshAABBTree3 tree = Asked(Invariance.Transformed(m, s), beta);
                foreach (Vector3d p in points)
                    SameDecisions(tree, s.Apply(p), shape + " " + s + " " + p);
            }
        }

        // the bound holds, is small, and the fast sum is there for almost every point off the surface
        [Theory]
        [InlineData("box")]
        [InlineData("damaged")]
        [InlineData("many")]
        [InlineData("many turned")]
        public void TheBoundHolds(string shape)
        {
            if (FastWindingLeafKernel.Available == false)
                return;
            DMesh3 m = Shape(shape);
            foreach (double beta in new[] { 1.5, 2.0 }) {
                DMeshAABBTree3 tree = Asked(m, beta);
                int computed = 0, off = 0, i = 0;
                foreach (Vector3d p in Points(m, 4000, 2)) {
                    double w = tree.FastWindingNumber(p), f = tree.FastWindingSumForTests(p, out double error);
                    bool given = error < double.PositiveInfinity;
                    if (given)
                        Assert.True(Math.Abs(w - f) <= error && error < 1e-9, p + ": " + w + " and " + f + ", bound " + error);
                    if (i++ % 9 >= 5) {
                        ++off;
                        if (given) ++computed;
                    }
                }
                Assert.True(computed > 0.99 * off, computed + " of " + off);
            }
        }

        static DMeshAABBTree3 AskedWithin(DMesh3 m, double beta)
        {
            var tree = new DMeshAABBTree3(m, true) { FWNBeta = beta };
            tree.EnsureFastWindingBoundCache();
            for (int i = 0; i < 64; ++i)
                tree.FastWindingWithin(m.CachedBounds.Center, out _);
            return tree;
        }

        // against the winding number itself, not against the fast one: the error of the boxes taken as a whole counts too
        [Theory]
        [InlineData("damaged", 2.0)]
        [InlineData("damaged", 3.0)]
        [InlineData("many", 2.0)]
        [InlineData("many turned", 3.0)]
        public void Within_TheBoundHoldsAgainstTheFullSum_InEveryFrame(string shape, double beta)
        {
            if (FastWindingLeafKernel.Available == false)
                return;
            DMesh3 m = Shape(shape);
            List<Vector3d> points = Points(m, 270, 3);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(m, s);
                DMeshAABBTree3 tree = AskedWithin(moved, beta);
                int computed = 0, off = 0, whole = 0, i = 0;
                double largest = 0;
                foreach (Vector3d x in points) {
                    Vector3d p = s.Apply(x);
                    double f = tree.FastWindingWithin(p, out double error);
                    if (i++ % 9 >= 5) {
                        ++off;
                        if (error < double.PositiveInfinity) ++computed;
                    }
                    if (error == double.PositiveInfinity)
                        continue;
                    double full = 0;
                    foreach (int t in moved.TriangleIndices())
                        full += MathUtil.TriSolidAngle(moved.GetTriVertex(t, 0), moved.GetTriVertex(t, 1), moved.GetTriVertex(t, 2), ref p);
                    full /= MathUtil.FourPI;
                    Assert.True(Math.Abs(full - f) <= error, shape + " " + s + " " + x + ": " + full + " and " + f + ", bound " + error);
                    // (the bound of FastWindingNumberWithBound, which takes the same boxes, and next to nothing more)
                    double w = tree.FastWindingNumberWithBound(p, 1e9, out _, out double bound);
                    Assert.True(Math.Abs(w - f) <= 1e-9 && error >= bound && error <= bound + 1e-9 * (1 + bound), s + " " + x + ": " + error + " and " + bound);
                    largest = Math.Max(largest, Math.Abs(full - f));
                    if (bound > 1e-6) ++whole;
                }
                Assert.True(computed > 0.98 * off, s + ": " + computed + " of " + off);
                // (else no box was taken as a whole, and the test shows nothing)
                Assert.True(whole > 50 && largest > 1e-6, s + ": " + whole + ", " + largest);
            }
        }

        // Many tiny triangles on each other, far from the origin: there the rounding of their centroids is more than the rest of the bound
        [Theory]
        [InlineData(1e3, 1e-3, 1500)]
        [InlineData(1e9, 1e-3, 12000)]
        [InlineData(1e11, 1e-3, 1500)]
        [InlineData(1e11, 1e-2, 1500)]
        // (copies of a few triangles: the errors of all of them add up, which shows a term that is too small)
        [InlineData(1e10, 1e-3, 1500, 1, 88)]
        public void TheBoundHolds_ForAStackFarFromTheOrigin(double far, double radius, int triangles, int different = int.MaxValue, int seed = 3)
        {
            var random = new Random(seed);
            Func<double, Vector3d> any = r => r * new Vector3d(2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1);
            Vector3d center = far * new Vector3d(0.7, -0.9, 0.4);
            var m = new DMesh3();
            for (int k = 0; k < triangles; ++k) {
                if (k >= different) {
                    Index3i of = m.GetTriangle(k - different);
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(of.a)), m.AppendVertex(m.GetVertex(of.b)), m.AppendVertex(m.GetVertex(of.c)));
                    continue;
                }
                Vector3d a = center + any(radius), b = center + any(radius), c = center + any(radius);
                // (all of them turned the same way, so that their errors add up)
                if ((b - a).Cross(c - a).z < 0)
                    (b, c) = (c, b);
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            foreach (double beta in new[] { 2.0, 3.0 }) {
                DMeshAABBTree3 tree = AskedWithin(m, beta);
                int computed = 0;
                double largest = 0;
                for (int k = 0; k < 60; ++k) {
                    // (far from the stack the rest of the bound falls faster than this error)
                    Vector3d p = center + 3 * Math.Pow(300, random.NextDouble()) * radius * any(1).Normalized;
                    double full = tree.GetExactWindingCache().Evaluate(p), w = tree.FastWindingNumberWithBound(p, 1e9, out _, out double bound);
                    Assert.True(Math.Abs(full - w) <= bound, beta + " " + (p - center) + ": " + full + " and " + w + ", bound " + bound);
                    double f = tree.FastWindingWithin(p, out double error);
                    Assert.True(Math.Abs(full - f) <= error, beta + " " + (p - center) + ": " + full + " and " + f + ", within " + error);
                    computed += MathUtil.IsFinite(bound) ? 1 : 0;
                    largest = Math.Max(largest, Math.Abs(full - w));
                }
                Assert.True(computed > 30 && largest > 1e-9, computed + ", " + largest);
            }
        }

        [Fact]
        public void Within_NoBound_WhereThereIsNoProof()
        {
            DMesh3 m = Shape("damaged");
            Vector3d p = new Vector3d(0.1, 0.2, 0.3);
            Func<DMeshAABBTree3, double> bound = tree => {
                for (int i = 0; i < 64; ++i)
                    tree.FastWindingFor(p, 0.5);
                tree.FastWindingWithin(p, out double error);
                return error;
            };
            Assert.Equal(double.PositiveInfinity, bound(Asked(m, 2)));                 // the sums of the bound are not there
            Assert.Equal(double.PositiveInfinity, bound(AskedWithin(m, 1.6)));         // boxes with a margin
            DMeshAABBTree3 later = AskedWithin(m, 2);
            Assert.Equal(FastWindingLeafKernel.Available, bound(later) < 1);
            later.FWNBeta = 1.9;
            Assert.Equal(double.PositiveInfinity, bound(later));
            // a corner of the mesh
            DMeshAABBTree3 tree2 = AskedWithin(m, 2);
            tree2.FastWindingWithin(m.GetVertex(0), out double onIt);
            Assert.Equal(double.PositiveInfinity, onIt);
        }

        // numbers so small that a product or its imaginary part would vanish or overflow when it is scaled
        [Fact]
        public void NextToAPlaneOrAnEdge_ByTheSmallestNumbers()
        {
            var above = new DMesh3();
            for (int i = 0; i < 8; ++i)
                above.AppendTriangle(above.AppendVertex(new Vector3d(-1000, -1000, 0)), above.AppendVertex(new Vector3d(1000, -1000, 0)), above.AppendVertex(new Vector3d(0, 1000, 0)));
            var edge = new DMesh3();
            edge.AppendTriangle(edge.AppendVertex(new Vector3d(-1, 0, 0)), edge.AppendVertex(new Vector3d(1, 1e-310, 0)), edge.AppendVertex(new Vector3d(0, 1, 0)));
            foreach (DMesh3 m in new[] { above, edge }) {
                DMeshAABBTree3 tree = Asked(m, 2);
                foreach (double z in new[] { double.Epsilon, 1e-320, 1e-311, 1e-309, 1e-300, 1e-260, 1e-250, 1e-240, 1e-200, 1e-100, 1e-20 }) {
                    foreach (var p in new[] { new Vector3d(0, 0, z), new Vector3d(0, 0, -z), new Vector3d(0, z, z), new Vector3d(0.25, -z, -z) }) {
                        SameDecisions(tree, p, p.x + " " + p.y + " " + p.z);
                        WithinItsBound(tree, p);
                    }
                }
            }
        }
        static bool WithinItsBound(DMeshAABBTree3 tree, Vector3d p)
        {
            double w = tree.FastWindingNumber(p), f = tree.FastWindingSumForTests(p, out double error);
            Assert.True(error == double.PositiveInfinity || Math.Abs(w - f) <= error, p + ": " + w + " and " + f + ", bound " + error);
            return error < double.PositiveInfinity;
        }

        // below sqrt(3) a point can be far enough from the centre of a box and still in it: FastWindingNumber then takes no expansion
        [Theory]
        [InlineData(1.0)]
        [InlineData(1.2)]
        [InlineData(1.6)]
        public void InTheCornersOfTheBoxes_NoExpansion(double beta)
        {
            DMesh3 m = Damaged(Together(Sphere(1, 14, Vector3d.Zero), Sphere(0.5, 8, new Vector3d(0.8, 0.1, 0))), 3);
            DMeshAABBTree3 tree = Asked(m, beta);
            var rnd = new Random(5);
            int computed = 0;
            for (int i = 0; i < 4000; ++i) {
                Func<double> r = () => (rnd.Next(2) == 0 ? -1 : 1) * (1 - 0.4 * rnd.NextDouble());
                var p = new Vector3d(r(), r(), r());
                SameDecisions(tree, p, "beta " + beta + " " + p);
                if (WithinItsBound(tree, p)) ++computed;
            }
            Assert.True(FastWindingLeafKernel.Available == false || computed > 3900, computed + " computed");
        }

        // FWNBeta is a public field: any number in it
        [Fact]
        public void AnyBeta_SameAsTheWindingNumber()
        {
            DMesh3 m = Shape("damaged");
            foreach (double beta in new[] { -3, -1, -0.5, 0, 0.01, 0.3, 5, 1e10, 1e200, double.PositiveInfinity, double.NaN }) {
                DMeshAABBTree3 tree = Asked(m, beta);
                foreach (Vector3d p in Points(m, 200, 6)) {
                    SameDecisions(tree, p, "beta " + beta);
                    WithinItsBound(tree, p);
                }
            }
        }

        [Theory]
        [InlineData("box")]
        [InlineData("damaged")]
        [InlineData("many")]
        public void ADifference_ComparesAsWithTheWindingNumber(string shape)
        {
            DMesh3 m = Shape(shape);
            DMeshAABBTree3 tree = Asked(m, 1.5);
            var rnd = new Random(5);
            foreach (Vector3d p in Points(m, 1200, 11)) {
                double w = tree.FastWindingNumber(p);
                // a difference on a threshold, next to it on either side, and anywhere
                foreach (double less in new[] { w - 0.25, w - 0.75, BitIncrement(w - 0.75), -BitIncrement(-(w - 0.25)), 2 * rnd.NextDouble() - 1, 0 })
                    foreach (double t in new[] { 0.25, w }) {
                        double q = tree.FastWindingBetween(p, 0.75, t, less);
                        foreach (double at in new[] { 0.75, t }) {
                            Assert.Equal(w.CompareTo(at), q.CompareTo(at));
                            Assert.Equal((w - less).CompareTo(at), (q - less).CompareTo(at));
                        }
                    }
            }
        }
        static double BitIncrement(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            return x == 0 ? double.Epsilon : BitConverter.Int64BitsToDouble(x > 0 ? bits + 1 : bits - 1);
        }

        // the winding number itself on the first threshold and beside it, where nothing else asks for the full sum
        [Theory]
        [InlineData("box")]
        [InlineData("damaged")]
        [InlineData("many")]
        public void TheWindingNumberOnTheFirstThreshold(string shape)
        {
            DMesh3 m = Shape(shape);
            DMeshAABBTree3 tree = Asked(m, 1.5);
            foreach (Vector3d p in Points(m, 600, 5)) {
                double w = tree.FastWindingNumber(p);
                foreach (double t in new[] { w, BitIncrement(w), -BitIncrement(-w) })
                    Assert.Equal(w.CompareTo(t), tree.FastWindingBetween(p, t, w - 3, 10).CompareTo(t));
            }
        }

        // the tree follows its mesh and its settings
        [Fact]
        public void AfterAChange_TheNewMeshAndSettingsCount()
        {
            DMesh3 m = Sphere(1, 14, Vector3d.Zero);
            DMeshAABBTree3 tree = Asked(m, 1.5);
            Assert.True(tree.FastWindingFor(Vector3d.Zero, 0.5) > 0.5);
            List<Vector3d> points = Points(m, 200, 3);
            foreach (double beta in new[] { 2.0, 3.0, 1.2 }) {
                tree.FWNBeta = beta;
                foreach (Vector3d p in points) SameDecisions(tree, p, "beta " + beta);
            }
            tree.FWNApproxOrder = 1;
            foreach (Vector3d p in points) SameDecisions(tree, p, "order 1");
            tree.FWNApproxOrder = 2;
            MeshTransforms.Translate(m, new Vector3d(3, 0, 0));
            Assert.ThrowsAny<Exception>(() => tree.FastWindingFor(Vector3d.Zero, 0.5));
            tree.Build();
            for (int i = 0; i < 64; ++i)
                Assert.True(tree.FastWindingFor(Vector3d.Zero, 0.5) < 0.5 && tree.FastWindingFloat(new Vector3d(3, 0, 0)) > 0.5f);
            foreach (Vector3d p in points) SameDecisions(tree, p, "moved");
        }

        // first asked by many threads at once
        [Fact]
        public void Parallel_SameAsSerial()
        {
            DMesh3 m = Shape("damaged");
            Vector3d[] points = Points(m, 2000, 4).ToArray();
            var reference = new DMeshAABBTree3(m, true) { FWNBeta = 1.5 };
            float[] expected = points.Select(p => (float)reference.FastWindingNumber(p)).ToArray();
            for (int run = 0; run < 3; ++run) {
                var tree = new DMeshAABBTree3(m, true) { FWNBeta = 1.5 };
                var got = new float[points.Length];
                Parallel.For(0, points.Length, i => { got[i] = tree.FastWindingFloat(points[i]); });
                Assert.Equal(expected, got);
            }
        }

        // the mesh changes, the tree is built again, and the first to ask it are many threads
        [Fact]
        public void RebuiltAndAskedInParallel_SameAsANewTree()
        {
            DMesh3 m = Shape("damaged");
            Vector3d[] points = Points(m, 64, 7).ToArray();
            DMeshAABBTree3 tree = Asked(m, 2);
            var got = new double[points.Length];
            var wide = new ParallelOptions() { MaxDegreeOfParallelism = 8 };
            for (int run = 0; run < 150; ++run) {
                // (other triangles, so that the boxes and their number differ)
                m.RemoveTriangle(m.TriangleIndices().ElementAt(run));
                tree.Build();
                Parallel.For(0, points.Length, wide, i => { got[i] = tree.FastWindingFor(points[i], 0.5); });
                for (int i = 0; i < points.Length; ++i)
                    Assert.True(tree.FastWindingNumber(points[i]).CompareTo(0.5) == got[i].CompareTo(0.5), "run " + run);
                bool computed = false;
                for (int i = 0; i < points.Length; ++i)
                    computed |= WithinItsBound(tree, points[i]);
                Assert.True(computed || FastWindingLeafKernel.Available == false, "run " + run + ": no fast sum any more");
            }
        }

        [Fact]
        public void EmptyAndDegenerate()
        {
            var flat = new DMesh3();
            for (int i = 0; i < 40; ++i)
                flat.AppendTriangle(flat.AppendVertex(new Vector3d(1, 2, 3)), flat.AppendVertex(new Vector3d(1, 2, 3)), flat.AppendVertex(new Vector3d(1, 2, 3)));
            DMeshAABBTree3 tree = Asked(flat, 1.5);
            foreach (Vector3d p in new[] { Vector3d.Zero, new Vector3d(1, 2, 3), new Vector3d(1, 2, 3.0000001) })
                SameDecisions(tree, p, "one point");
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Four wrong answers left over from the bug hunts: oriented boxes whose axes don't have length 1 (#3916), the nearest point on a
    /// mesh under a scale that differs by axis (#3916 C20), row products of packed sparse matrices that are not square or not sorted
    /// (#3916 C43, C44), and GraphSplitter2d on edges that run almost along the splitting line (#3916).
    /// </summary>
    public class LeftoverWrongAnswerTests
    {
        static Vector3d Rnd(Random r) => new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);

        // ---- oriented boxes: Contains and Contain with axes of any length --------------------------------------------

        [Fact]
        public void BoxOfASegmentThatIsAPoint_ContainsItsPointOnly()
        {
            var p = new Vector2d(1, 2);
            var box2 = new Box2d(new Segment2d(p, p));
            Assert.True(box2.Contains(p));
            Assert.False(box2.Contains(new Vector2d(4, 6)));
            Assert.False(box2.Contains(new Vector2d(1, 2.001)));
            Box2f box2f = (Box2f)box2;
            Assert.True(box2f.Contains(new Vector2f(1, 2)));
            Assert.False(box2f.Contains(new Vector2f(4, 6)));

            var q = new Vector3d(1, 2, 3);
            var box3 = new Box3d(new Segment3d(q, q));
            Assert.True(box3.Contains(q));
            Assert.False(box3.Contains(new Vector3d(1, 2, 8)));
            Assert.False(box3.Contains(new Vector3d(4, 2, 3)));
            Box3f box3f = (Box3f)box3;
            Assert.True(box3f.Contains(new Vector3f(1, 2, 3)));
            Assert.False(box3f.Contains(new Vector3f(1, 2, 8)));
        }

        [Fact]
        public void BoxOfASegmentThatIsAPoint_GrowsToContainAPoint()
        {
            var p = new Vector2d(1, 2);
            var v = new Vector2d(4, 6);
            var box2 = new Box2d(new Segment2d(p, p));
            box2.Contain(v);
            Assert.True(box2.DistanceSquared(v) < 1e-24 && box2.DistanceSquared(p) < 1e-24, $"{box2.DistanceSquared(v)} {box2.DistanceSquared(p)}");

            var q = new Vector3d(1, 2, 3);
            var w = new Vector3d(4, 6, 8);
            var box3 = new Box3d(new Segment3d(q, q));
            box3.Contain(w);
            Assert.True(box3.DistanceSquared(w) < 1e-24 && box3.DistanceSquared(q) < 1e-24, $"{box3.DistanceSquared(w)} {box3.DistanceSquared(q)}");
        }

        [Theory]
        [InlineData(0.75)] [InlineData(3.0)] [InlineData(1 + 1e-6)]
        public void Contains_AxesOfAnyLength_AgreesWithTheSetOfTheBox(double length)
        {
            // the box is Center + x AxisX + y AxisY (+ z AxisZ) with |x| <= Extent.x and so on: points made from such coefficients,
            // some inside and some outside by at least 1e-9
            var r = new Random(1);
            for (int k = 0; k < 2000; ++k) {
                Vector3d x = Rnd(r).Normalized, y = x.Cross(Rnd(r)).Normalized, z = x.Cross(y), c = 10 * Rnd(r);
                Vector3d e = new Vector3d(1 + r.NextDouble(), 1 + r.NextDouble(), 1 + r.NextDouble());
                Vector3d t = new Vector3d(Coefficient(r, e.x), Coefficient(r, e.y), Coefficient(r, e.z));
                bool inside = Math.Abs(t.x) < e.x && Math.Abs(t.y) < e.y && Math.Abs(t.z) < e.z;
                var box = new Box3d(c, length * x, length * y, length * z, e);
                Vector3d p = c + length * (t.x * x + t.y * y + t.z * z);
                Assert.True(box.Contains(p) == inside, $"3D {k}: {inside} expected");
                Assert.True(((Box3f)box).Contains((Vector3f)p) == inside || Margin(t, e) < 1e-3, $"3f {k}: {inside} expected");

                Vector2d x2 = x.xy.Normalized, y2 = x2.Perp;
                var box2 = new Box2d(c.xy, length * x2, length * y2, e.xy);
                bool inside2 = Math.Abs(t.x) < e.x && Math.Abs(t.y) < e.y;
                Vector2d p2 = c.xy + length * (t.x * x2 + t.y * y2);
                Assert.True(box2.Contains(p2) == inside2, $"2D {k}: {inside2} expected");
                Assert.True(((Box2f)box2).Contains((Vector2f)p2) == inside2 || Margin(t, e) < 1e-3, $"2f {k}: {inside2} expected");
            }
        }

        // a coefficient in [-1.5 e, 1.5 e], at least 1e-9 away from the boundary
        static double Coefficient(Random r, double e)
        {
            double t = 3 * e * (r.NextDouble() - 0.5);
            return Math.Abs(Math.Abs(t) - e) < 1e-9 ? 0 : t;
        }

        static double Margin(Vector3d t, Vector3d e)
        {
            return Math.Min(Math.Abs(Math.Abs(t.x) - e.x), Math.Min(Math.Abs(Math.Abs(t.y) - e.y), Math.Abs(Math.Abs(t.z) - e.z)));
        }

        [Theory]
        [InlineData(0.75)] [InlineData(3.0)]
        public void Contain_AxesOfAnyLength_CoversThePointsAndNoMore(double length)
        {
            var r = new Random(2);
            for (int k = 0; k < 500; ++k) {
                Vector3d x = Rnd(r).Normalized, y = x.Cross(Rnd(r)).Normalized, z = x.Cross(y), c = 10 * Rnd(r);
                Vector3d v = c + 6 * x + 3 * y - 9 * z;
                var box = new Box3d(c, length * x, length * y, length * z, Vector3d.Zero);
                box.Contain(v);
                // from the center to v, so half of each offset on both sides of the new center
                Assert.True(box.DistanceSquared(v) < 1e-20 && box.DistanceSquared(c) < 1e-20, $"3D {k}: not covered");
                Assert.True((box.Extent * length - new Vector3d(3, 1.5, 4.5)).Length < 1e-12, $"3D {k}: extent {box.Extent}");

                Box3f boxf = (Box3f)new Box3d(c, length * x, length * y, length * z, Vector3d.Zero);
                boxf.Contain((Vector3f)v);
                Assert.True((boxf.Extent * (float)length - new Vector3f(3, 1.5f, 4.5f)).Length < 1e-4, $"3f {k}: extent {boxf.Extent}");

                Vector2d x2 = x.xy.Normalized, y2 = x2.Perp, v2 = c.xy + 6 * x2 + 3 * y2;
                var box2 = new Box2d(c.xy, length * x2, length * y2, Vector2d.Zero);
                box2.Contain(v2);
                Assert.True(box2.DistanceSquared(v2) < 1e-20 && box2.DistanceSquared(c.xy) < 1e-20, $"2D {k}: not covered");
                Assert.True((box2.Extent * length - new Vector2d(3, 1.5)).Length < 1e-12, $"2D {k}: extent {box2.Extent}");

                Box2f box2f = (Box2f)new Box2d(c.xy, length * x2, length * y2, Vector2d.Zero);
                box2f.Contain((Vector2f)v2);
                Assert.True((box2f.Extent * (float)length - new Vector2f(3, 1.5f)).Length < 1e-4, $"2f {k}: extent {box2f.Extent}");

                // the batch overload of Box3d
                var batch = new Box3d(c, length * x, length * y, length * z, Vector3d.Zero);
                batch.Contain(new List<Vector3d> { c, v });
                Assert.True((batch.Center - box.Center).Length < 1e-12 && (batch.Extent - box.Extent).Length < 1e-12, $"batch {k}: {batch.Extent}");
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Contains_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = new Random(3);
            for (int k = 0; k < 500; ++k) {
                Vector3d x = Rnd(r).Normalized, y = x.Cross(Rnd(r)).Normalized, z = x.Cross(y), c = Rnd(r);
                Vector3d e = new Vector3d(1 + r.NextDouble(), 1 + r.NextDouble(), 1 + r.NextDouble());
                // at least 0.01 away from the boundary (the UTM frame rounds coordinates to about 1e-9, over a scale of 1e-3)
                Vector3d t = 3 * Rnd(r);
                if (Margin(t, e) < 0.01) continue;
                bool inside = Math.Abs(t.x) < e.x && Math.Abs(t.y) < e.y && Math.Abs(t.z) < e.z;
                var box = new Box3d(s.Apply(c), 3 * s.ApplyDirection(x), 0.75 * s.ApplyDirection(y), s.ApplyDirection(z), s.Scale * e);
                Vector3d p = s.Apply(c + 3 * t.x * x + 0.75 * t.y * y + t.z * z);
                Assert.True(box.Contains(p) == inside, $"{k}: {inside} expected");
            }
        }

        // ---- TransformedMeshProjectionTarget ---------------------------------------------------------------------------

        static DMesh3 Slanted()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(-100, 100, -100));
            mesh.AppendVertex(new Vector3d(100, -100, -100));
            mesh.AppendVertex(new Vector3d(0, 0, 200));
            mesh.AppendTriangle(0, 1, 2);
            return mesh;
        }

        static TransformedMeshProjectionTarget Target(DMesh3 mesh, TransformSequence sourceToTarget)
        {
            var target = new TransformedMeshProjectionTarget(mesh);
            target.SetTransform(sourceToTarget);
            return target;
        }

        static TransformSequence Scaled(double x, double y, double z)
        {
            var xform = new TransformSequence();
            xform.AppendScale(new Vector3d(x, y, z));
            return xform;
        }

        [Fact]
        public void Projection_ScaleThatDiffersByAxis_GivesTheNearestPoint()
        {
            TransformedMeshProjectionTarget target = Target(Slanted(), Scaled(1, 10, 1));
            var expected = new Vector3d(90.0 / 101.0, -9.0 / 101.0, 0);
            Vector3d p = target.Project(new Vector3d(1, 1, 0));
            Assert.True(p.Distance(expected) < 1e-9, $"{p}");
            Vector3d q = target.Project(new Vector3d(1, 1, 0), out Vector3d normal);
            Assert.True(q.Distance(expected) < 1e-9, $"{q}");
            Assert.True(normal.Distance(new Vector3d(-1, -10, 0).Normalized) < 1e-9, $"{normal}");
        }

        // transforms that stretch: by axis, after a rotation (a shear in the source), about a point, mirrored, into a frame
        static TransformSequence Stretch(int kind)
        {
            var xform = new TransformSequence();
            var rotation = new Quaternionf(new Vector3f(1, 2, 3).Normalized, 40);
            switch (kind) {
                case 0: xform.AppendScale(new Vector3d(1, 0.1, 1)); break;
                case 1: xform.AppendRotation(rotation); xform.AppendScale(new Vector3d(3, 1, 1)); break;
                case 2: xform.AppendScale(new Vector3d(1, 1, 5), new Vector3d(1, 2, 3)); xform.AppendTranslation(1, 0, 0); break;
                case 3: xform.AppendScale(new Vector3d(-2, 1, 1)); xform.AppendRotation(rotation, new Vector3d(0, 1, 0)); break;
                case 5:     // the images of the three axes have the same length, but two of them are not perpendicular
                    xform.AppendScale(new Vector3d(1, 0.5, 1 / Math.Sqrt(2.5)));
                    xform.AppendRotation(new Quaternionf(Vector3f.AxisZ, 45));
                    break;
                default:
                    xform.AppendToFrame(new Frame3f(new Vector3f(1, -2, 3), new Vector3f(1, 1, 1).Normalized));
                    xform.AppendScale(new Vector3d(1, 4, 0.5));
                    break;
            }
            return xform;
        }

        static DMesh3 Ball()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 8 };
            return gen.Generate().MakeDMesh();
        }

        // the distance to the nearest triangle of the mesh as it lies in the source space
        static double BruteForce(DMesh3 mesh, TransformSequence toSource, Vector3d p)
        {
            double best = double.MaxValue;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                var tri = new Triangle3d(toSource.TransformP(mesh.GetVertex(t.a)), toSource.TransformP(mesh.GetVertex(t.b)), toSource.TransformP(mesh.GetVertex(t.c)));
                best = Math.Min(best, DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out _, out _));
            }
            return Math.Sqrt(best);
        }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)]
        public void Projection_Stretched_AgreesWithEveryTriangle(int kind)
        {
            DMesh3 mesh = Ball();
            TransformedMeshProjectionTarget target = Target(mesh, Stretch(kind));
            var r = new Random(4);
            for (int k = 0; k < 200; ++k) {
                Vector3d p = target.TargetToSourceXForm.TransformP(8 * Rnd(r));
                double truth = BruteForce(mesh, target.TargetToSourceXForm, p);
                Vector3d a = target.Project(p), b = target.Project(p, out Vector3d normal);
                Assert.True(a == b && Math.Abs(a.Distance(p) - truth) < 1e-9, $"{kind}/{k}: {a.Distance(p)} instead of {truth}");
                Assert.True(Math.Abs(normal.Length - 1) < 1e-9, $"{kind}/{k}: {normal}");
            }
        }

        [Fact]
        public void Projection_Stretched_NoTriangle_ThePointStays()
        {
            TransformedMeshProjectionTarget target = Target(new DMesh3(), Scaled(1, 10, 1));
            var p = new Vector3d(1, 2, 3);
            Assert.Equal(p, target.Project(p));
            Assert.Equal(p, target.Project(p, out Vector3d normal));
            Assert.Equal(Vector3d.Zero, normal);
        }

        [Fact]
        public void Projection_OtherSpatial_AgreesWithEveryTriangle()
        {
            DMesh3 mesh = Ball();
            var target = new TransformedMeshProjectionTarget(mesh, new EveryTriangle(mesh));
            target.SetTransform(Scaled(1, 1, 4));
            var r = new Random(5);
            for (int k = 0; k < 50; ++k) {
                Vector3d p = 3 * Rnd(r);
                double truth = BruteForce(mesh, target.TargetToSourceXForm, p);
                Assert.True(Math.Abs(target.Project(p).Distance(p) - truth) < 1e-9, $"{k}");
            }
        }

        // a spatial that is not a DMeshAABBTree3
        sealed class EveryTriangle : ISpatial
        {
            readonly DMeshAABBTree3 tree;
            public EveryTriangle(DMesh3 mesh) { tree = new DMeshAABBTree3(mesh, true); }
            public bool SupportsNearestTriangle => true;
            public int FindNearestTriangle(Vector3d p, double fMaxDist = double.MaxValue) => tree.FindNearestTriangle(p, fMaxDist);
            public bool SupportsTriangleRayIntersection => false;
            public int FindNearestHitTriangle(Ray3d ray, double fMaxDist = double.MaxValue) => DMesh3.InvalidID;
            public bool SupportsPointContainment => false;
            public bool IsInside(Vector3d p) => false;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Projection_Stretched_IsInvariant(string name)
        {
            // the source space is moved by the similarity: back first, then the stretch
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Ball();
            var moved = new TransformSequence();
            moved.AppendTranslation(-s.Translation);
            moved.AppendToFrame(new Frame3f(Vector3f.Zero, new Quaternionf(new Matrix3f((Vector3f)s.Rotation.Column(0), (Vector3f)s.Rotation.Column(1), (Vector3f)s.Rotation.Column(2), false))));
            moved.AppendScale((1 / s.Scale) * Vector3d.One);
            moved.AppendScale(new Vector3d(1, 3, 0.5));
            TransformedMeshProjectionTarget target = Target(mesh, moved);
            TransformedMeshProjectionTarget reference = Target(mesh, Scaled(1, 3, 0.5));
            var r = new Random(6);
            for (int k = 0; k < 100; ++k) {
                Vector3d p = 5 * Rnd(r);
                Vector3d a = reference.Project(p), b = target.Project(s.Apply(p));
                // (the rotation is a float quaternion)
                double tolerance = s.IsExact ? 0 : (s.IsRotated ? 1e-5 : 1e-6);
                Assert.True(a.Distance(s.Inverse(b)) <= tolerance, $"{k}: {a.Distance(s.Inverse(b))}");
            }
        }

        [Theory]
        [InlineData(-10)] [InlineData(10)]
        public void Projection_Stretched_PowersOfTwo_BitForBit(int exponent)
        {
            double f = Math.Pow(2, exponent);
            DMesh3 mesh = Ball(), scaled = Ball();
            foreach (int vid in scaled.VertexIndices())
                scaled.SetVertex(vid, f * scaled.GetVertex(vid));
            TransformedMeshProjectionTarget target = Target(mesh, Scaled(1, 3, 0.5)), other = Target(scaled, Scaled(1, 3, 0.5));
            var r = new Random(7);
            for (int k = 0; k < 200; ++k) {
                Vector3d p = 5 * Rnd(r);
                Vector3d a = target.Project(p, out Vector3d n), b = other.Project(f * p, out Vector3d m);
                Assert.True(f * a == b && n == m, $"{k}");
            }
        }

        [Fact]
        public void Projection_RigidAndUniformScale_AsBefore()
        {
            DMesh3 mesh = Ball();
            var xform = new TransformSequence();
            xform.AppendRotation(new Quaternionf(new Vector3f(1, 2, 3).Normalized, 40));
            xform.AppendScale(new Vector3d(-2, 2, 2));
            xform.AppendTranslation(1, 2, 3);
            TransformedMeshProjectionTarget target = Target(mesh, xform);
            var inner = new MeshProjectionTarget(mesh);
            var r = new Random(8);
            for (int k = 0; k < 200; ++k) {
                Vector3d p = 5 * Rnd(r);
                Vector3d expected = target.TargetToSourceXForm.TransformP(inner.Project(target.SourceToTargetXForm.TransformP(p)));
                Assert.Equal(expected, target.Project(p));
            }
        }

        // ---- PackedSparseMatrix.DotRowAllColumns and DotRowColumn ------------------------------------------------------

        static PackedSparseMatrix Packed(double[,] m, bool sort = true)
        {
            var entries = new DVector<matrix_entry>();
            for (int r = 0; r < m.GetLength(0); ++r)
                for (int c = 0; c < m.GetLength(1); ++c)
                    if (m[r, c] != 0)
                        entries.Add(new matrix_entry { r = r, c = c, value = m[r, c] });
            var packed = new PackedSparseMatrix(entries, m.GetLength(0), m.GetLength(1), false);
            if (sort) packed.Sort();
            return packed;
        }

        static double[,] Transpose(double[,] m)
        {
            var t = new double[m.GetLength(1), m.GetLength(0)];
            for (int r = 0; r < m.GetLength(0); ++r)
                for (int c = 0; c < m.GetLength(1); ++c)
                    t[c, r] = m[r, c];
            return t;
        }

        static double[,] Random(Random r, int rows, int cols)
        {
            var m = new double[rows, cols];
            for (int i = 0; i < rows; ++i)
                for (int j = 0; j < cols; ++j)
                    m[i, j] = r.NextDouble() < 0.5 ? r.Next(1, 9) : 0;
            return m;
        }

        static double Product(double[,] a, double[,] b, int r, int c)
        {
            double sum = 0;
            for (int k = 0; k < a.GetLength(1); ++k)
                sum += a[r, k] * b[k, c];
            return sum;
        }

        [Theory]
        [InlineData(2, 3, 4)] [InlineData(4, 3, 2)] [InlineData(5, 5, 5)] [InlineData(1, 6, 9)] [InlineData(9, 6, 1)]
        public void RowProducts_AnyShape_AreTheDenseProduct(int rows, int inner, int cols)
        {
            var random = new Random(9);
            for (int trial = 0; trial < 20; ++trial) {
                double[,] a = Random(random, rows, inner), b = Random(random, inner, cols);
                PackedSparseMatrix pa = Packed(a), pbt = Packed(Transpose(b));
                var sums = Enumerable.Repeat(99.0, cols).ToArray();
                var indices = new int[cols];
                for (int r = 0; r < rows; ++r) {
                    pa.DotRowAllColumns(r, sums, indices, pbt);
                    for (int c = 0; c < cols; ++c) {
                        Assert.Equal(Product(a, b, r, c), sums[c]);
                        Assert.Equal(Product(a, b, r, c), pa.DotRowColumn(r, c, pbt));
                    }
                }
            }
        }

        [Fact]
        public void RowProducts_InnerSizesThatDiffer_Throw()
        {
            PackedSparseMatrix a = Packed(new double[,] { { 1, 2, 3 }, { 4, 5, 6 }, { 7, 8, 9 } });
            PackedSparseMatrix bt = Packed(new double[,] { { 1, 2, 3, 4 }, { 4, 5, 6, 7 }, { 1, 1, 1, 1 } });
            Assert.Throws<Exception>(() => a.DotRowColumn(0, 0, bt));
            Assert.Throws<Exception>(() => a.DotRowAllColumns(0, new double[3], new int[3], bt));
        }

        [Fact]
        public void DotRowAllColumns_RowsOutOfOrder_Throws()
        {
            var entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 2, value = 5 });
            entries.Add(new matrix_entry { r = 0, c = 0, value = 3 });
            var unsorted = new PackedSparseMatrix(entries, 3, 3, false);
            PackedSparseMatrix sorted = Packed(new double[,] { { 7, 0, 11 }, { 0, 1, 0 }, { 0, 0, 1 } });
            Assert.Throws<Exception>(() => unsorted.DotRowAllColumns(0, new double[3], new int[3], sorted));
            Assert.Throws<Exception>(() => sorted.DotRowAllColumns(0, new double[3], new int[3], unsorted));
        }

        [Fact]
        public void DotRowAllColumns_RowsInOrderWithoutSort_AsBefore()
        {
            double[,] a = { { 1, 0, 2 }, { 0, 3, 4 }, { 5, 0, 6 } };
            PackedSparseMatrix pa = Packed(a, false), pat = Packed(Transpose(a), false);
            Assert.False(pa.Sorted);
            var sums = new double[3];
            for (int r = 0; r < 3; ++r) {
                pa.DotRowAllColumns(r, sums, new int[3], pat);
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(Product(a, a, r, c), sums[c]);
            }
        }

        // the two tests of bug hunt wave R7 (issue #3930): a refusal passes too, a wrong answer without one does not
        [Fact]
        public void DotRowAllColumns_OneByTwoTimesTwoByTwo_FillsAllColumns()
        {
            PackedSparseMatrix a = Packed(new double[,] { { 3, 4 } }), bt = Packed(new double[,] { { 1, 0 }, { 0, 1 } });
            double[] sums = { 99, 99 };
            a.DotRowAllColumns(0, sums, new int[2], bt);
            Assert.Equal(new[] { 3.0, 4.0 }, sums);
        }

        [Fact]
        public void DotRowAllColumns_UnsortedRow_IsRightOrRefused()
        {
            var entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 1, value = 1 });
            entries.Add(new matrix_entry { r = 0, c = 0, value = 2 });
            entries.Add(new matrix_entry { r = 1, c = 1, value = 5 });
            var a = new PackedSparseMatrix(entries, 2, 2, false);
            PackedSparseMatrix bt = Packed(new double[,] { { 1, 0 }, { 0, 1 } });
            double[] sums = new double[2];
            try { a.DotRowAllColumns(0, sums, new int[2], bt); } catch (Exception) { return; }
            Assert.Equal(new[] { 2.0, 1.0 }, sums);
        }

        // ---- GraphSplitter2d: edges almost along the line --------------------------------------------------------------

        static DGraph2 Edges(params Vector2d[] ends)
        {
            var graph = new DGraph2();
            for (int i = 0; i < ends.Length; i += 2)
                graph.AppendEdge(graph.AppendVertex(ends[i]), graph.AppendVertex(ends[i + 1]));
            return graph;
        }

        [Theory]
        [InlineData(100.0, 2e-7)]     // the angle is 4e-9: "got parallel edge case!"
        [InlineData(100.0, 4e-7)]
        [InlineData(1000.0, 3e-7)]
        public void Split_EdgeAlmostAlongTheLine_IsSplitWhereItCrosses(double length, double off)
        {
            DGraph2 graph = Edges(new Vector2d(0, -off), new Vector2d(length, off), new Vector2d(0.7 * length, -1), new Vector2d(0.7 * length, 1));
            new GraphSplitter2d(graph).InsertLine(new Line2d(Vector2d.Zero, Vector2d.AxisX));
            Assert.Equal(6, graph.VertexCount);
            Assert.Equal(5, graph.EdgeCount);
            Assert.True(graph.GetVertex(4).Distance(new Vector2d(0.5 * length, 0)) < 1e-9, $"{graph.GetVertex(4)}");
            Assert.True(graph.GetVertex(5).Distance(new Vector2d(0.7 * length, 0)) < 1e-9, $"{graph.GetVertex(5)}");
            Assert.True(graph.FindEdge(4, 5) >= 0);
        }

        // edges whose ends lie just beyond the tolerance on the two sides of a line, and one across it, so that a segment is inserted
        static (Vector2d[] ends, Line2d line) NearlyAlong(Random r)
        {
            double angle = 7 * r.NextDouble(), size = Math.Pow(10, r.Next(4));
            var d = new Vector2d(Math.Cos(angle), Math.Sin(angle));
            Vector2d n = d.Perp, o = size * new Vector2d(r.NextDouble() - 0.5, r.NextDouble() - 0.5);
            double t0 = size * r.NextDouble(), t1 = -size * r.NextDouble();
            double h0 = (1.3e-7 + 1e-6 * r.NextDouble()) * (r.Next(2) == 0 ? 1 : -1);
            double h1 = -Math.Sign(h0) * (1.3e-7 + 1e-6 * r.NextDouble());
            double t2 = 2 * size;
            var ends = new[] { o + t0 * d + h0 * n, o + t1 * d + h1 * n, o + t2 * d - size * n, o + t2 * d + size * n };
            return (ends, new Line2d(o, d));
        }

        static void CheckSplit(Vector2d[] ends, Line2d line, double tolerance, string what)
        {
            DGraph2 graph = Edges(ends);
            new GraphSplitter2d(graph).InsertLine(line);
            Assert.True(graph.VertexCount == 6 && graph.EdgeCount == 5, $"{what}: {graph.VertexCount} vertices, {graph.EdgeCount} edges");
            for (int k = 0; k < 2; ++k) {
                Vector2d v = graph.GetVertex(4 + k);
                Assert.True(Math.Abs((v - line.Origin).DotPerp(line.Direction)) <= tolerance, $"{what}: {v} off the line");
                double onEdge = Math.Min(new Segment2d(ends[0], ends[1]).DistanceSquared(v), new Segment2d(ends[2], ends[3]).DistanceSquared(v));
                Assert.True(onEdge <= tolerance * tolerance, $"{what}: {v} off its edge");
            }
            Assert.True(graph.FindEdge(4, 5) >= 0, $"{what}: no segment along the line");
        }

        [Fact]
        public void Split_LineWithoutUnitDirection_StillThrows()
        {
            // (as before: the tolerance is that of a unit direction)
            DGraph2 graph = Edges(new Vector2d(0, -1), new Vector2d(1, 1), new Vector2d(3, -1), new Vector2d(3, 1));
            Assert.ThrowsAny<Exception>(() => new GraphSplitter2d(graph).InsertLine(new Line2d(Vector2d.Zero, new Vector2d(2, 0))));
        }

        [Fact]
        public void Split_EdgesAlmostAlongTheLine_NeverThrows()
        {
            var r = new Random(10);
            for (int k = 0; k < 20000; ++k) {
                (Vector2d[] ends, Line2d line) = NearlyAlong(r);
                CheckSplit(ends, line, 1e-8, $"case {k}");
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Split_EdgesAlmostAlongTheLine_InEveryFrame(string name)
        {
            // (the default tolerance is absolute, so a frame may see an end of an edge as on the line: the check is that no
            // frame throws and that every new vertex lies on the line and on its edge)
            Similarity s = Similarity.ByName(name);
            var r = new Random(11);
            for (int k = 0; k < 2000; ++k) {
                (Vector2d[] ends, Line2d line) = NearlyAlong(r);
                Vector2d[] moved = ends.Select(s.Apply2d).ToArray();
                Vector2d origin = s.Apply2d(line.Origin);
                var movedLine = new Line2d(origin, (s.Apply2d(line.Origin + line.Direction) - origin).Normalized);
                DGraph2 graph = Edges(moved);
                new GraphSplitter2d(graph).InsertLine(movedLine);
                double tolerance = 1.2e-7 + 1e-8 * Math.Max(1, s.Scale);
                foreach (int vid in graph.VertexIndices().Where(v => v >= 4)) {
                    Vector2d v = graph.GetVertex(vid);
                    Assert.True(Math.Abs((v - origin).DotPerp(movedLine.Direction)) <= tolerance, $"{k}: {v} off the line");
                }
            }
        }

        // ---- found by the review: faults that the tests above did not notice ---------------------------------------------

        [Fact]
        public void Contain_FirstPointIsTheFarthest_AxesOfAnyLength()
        {
            var box = new Box3d(Vector3d.Zero, new Vector3d(2, 0, 0), new Vector3d(0, 2, 0), new Vector3d(0, 0, 2), Vector3d.Zero);
            box.Contain(new[] { new Vector3d(8, 8, 8), Vector3d.Zero });
            Assert.Equal(new Vector3d(2, 2, 2), box.Extent);
            Assert.Equal(new Vector3d(4, 4, 4), box.Center);
        }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void ContainsFloat_OneAxisNotUnit(int k)
        {
            Vector3f[] axes = { Vector3f.AxisX, Vector3f.AxisY, Vector3f.AxisZ };
            Vector3f p = 1.5f * axes[k];
            axes[k] = 2 * axes[k];
            Assert.True(new Box3f(Vector3f.Zero, axes[0], axes[1], axes[2], Vector3f.One).Contains(p));
        }

        [Fact]
        public void Project_Sheared_ImagesOfTheAxesHaveEqualLengths()
        {
            // the images of the axes all have the length sqrt(2.5); only those of x and z are not perpendicular
            var xform = new TransformSequence();
            xform.AppendRotation(new Quaternionf(Vector3f.AxisY, 45));
            xform.AppendScale(new Vector3d(2, Math.Sqrt(2.5), 1));
            var mesh = new DMesh3();
            mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(-9, -9, 0)), mesh.AppendVertex(new Vector3d(9, -9, 0)), mesh.AppendVertex(new Vector3d(0, 9, 0)));
            TransformedMeshProjectionTarget target = Target(mesh, xform.MakeInverse());
            var source = new Triangle3d(xform.TransformP(mesh.GetVertex(0)), xform.TransformP(mesh.GetVertex(1)), xform.TransformP(mesh.GetVertex(2)));
            var p = new Vector3d(0.5, 0.2, 1);
            DistPoint3Triangle3.DistanceSqr(ref p, ref source, out Vector3d nearest, out _);
            Assert.True(target.Project(p).Distance(nearest) < 1e-6, $"{target.Project(p)} {nearest}");
        }

        [Fact]
        public void Project_Stretched_NormalIsThatOfTheNearestTriangle()
        {
            // a wall 1 away along x and a floor 2 away along z; in the target space (z / 10) the floor is the nearer one
            var mesh = new DMesh3();
            mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(1, -9, -9)), mesh.AppendVertex(new Vector3d(1, 9, -9)), mesh.AppendVertex(new Vector3d(1, 0, 9)));
            mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(-9, -9, -0.2)), mesh.AppendVertex(new Vector3d(9, -9, -0.2)), mesh.AppendVertex(new Vector3d(0, 9, -0.2)));
            var xform = new TransformSequence();
            xform.AppendScale(new Vector3d(1, 1, 10));
            Vector3d q = Target(mesh, xform.MakeInverse()).Project(Vector3d.Zero, out Vector3d normal);
            Assert.True(q.Distance(new Vector3d(1, 0, 0)) < 1e-12, $"{q}");
            Assert.True(Math.Abs(normal.x) > 1 - 1e-12, $"{normal}");
        }

        [Fact]
        public void DotRowAllColumns_LastTwoEntriesOutOfOrder_Throws()
        {
            var entries = new DVector<matrix_entry>();
            foreach (int c in new[] { 0, 2, 1 })
                entries.Add(new matrix_entry { r = 0, c = c, value = 1 });
            var a = new PackedSparseMatrix(entries, 1, 3, false);
            Assert.Throws<Exception>(() => a.DotRowAllColumns(0, new double[1], new int[1], a));
        }

        [Fact]
        public void Split_EdgeAlmostAlongTheLine_BehindTwoOthers()
        {
            var graph = new DGraph2();
            void edge(double x0, double y0, double x1, double y1) => graph.AppendEdge(graph.AppendVertex(new Vector2d(x0, y0)), graph.AppendVertex(new Vector2d(x1, y1)));
            edge(20, -1, 20, 1);
            edge(0, -2e-7, 100, 2e-7);
            edge(30, -1, 30, 1);
            new GraphSplitter2d(graph).InsertLine(new Line2d(Vector2d.Zero, Vector2d.AxisX));
            int at(double x) { foreach (int v in graph.VertexIndices()) if (graph.GetVertex(v).Distance(new Vector2d(x, 0)) < 1e-6) return v; return -1; }
            Assert.True(graph.FindEdge(at(20), at(30)) >= 0 && graph.FindEdge(at(30), at(50)) >= 0);
            Assert.True(graph.FindEdge(at(20), at(50)) < 0);
        }
    }
}

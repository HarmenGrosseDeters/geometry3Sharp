using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Area and normal of small triangles (#4412): with a fixed limit of 2.2e-16 for the cross product a triangle with edges below about 1e-8 had neither (MathUtil.FastNormalArea,
    /// DMesh3.GetTriInfo), so checks and repairs passed over all triangles of a small model: MeshRobustRepair.NotCleanReason called small hollows that touch their wall inside-out,
    /// and SolidPlaneCut refused a right result. A scale by 2^k has no rounding, so every answer has to stay the same.
    /// </summary>
    public class TinyTriangleNormalTests
    {
        static readonly int[] Exponents = { -20, -30, -45, -60, -200, 30 };

        static DMesh3 Scaled(DMesh3 mesh, int exponent)
        {
            double s = Math.Pow(2, exponent);
            var r = new DMesh3(mesh);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, s * r.GetVertex(v));
            return r;
        }

        static DMesh3 Ball(double radius, int vertices)
        {
            return new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = vertices }.Generate().MakeDMesh();
        }

        // a ball and a crumpled one (each corner moved by itself) through it, turned
        static DMesh3 BallAndCrumpledBall(int seed)
        {
            var random = new Random(seed);
            double next(double from, double to) => from + (to - from) * random.NextDouble();
            var turn = new Quaterniond(new Vector3d(next(-1, 1), next(-1, 1), next(-1, 1)).Normalized, next(0, 360));
            DMesh3 both = Ball(1, 5 + seed % 7), other = Ball(1, 6);
            foreach (int v in other.VertexIndices())
                other.SetVertex(v, other.GetVertex(v) + new Vector3d(next(0.2, 1), next(-0.5, 0.5), next(-0.5, 0.5)));
            MeshEditor.Append(both, other);
            foreach (int v in both.VertexIndices())
                both.SetVertex(v, turn * both.GetVertex(v));
            return both;
        }

        static DMesh3 UnionOf(DMesh3 mesh)
        {
            var union = new ExactMeshBoolean(mesh, new DMesh3(), ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            return union.Result;
        }

        [Theory]
        [InlineData(7)]
        [InlineData(37)]
        public void HollowsThatTouchTheirWall_SameReasonAtEveryScale(int seed)
        {
            // small hollows of the union touch the wall around them: contacts, and nothing is inside out
            DMesh3 mesh = UnionOf(BallAndCrumpledBall(seed));
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(mesh));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(mesh, null));
            foreach (int k in Exponents) {
                DMesh3 scaled = Scaled(mesh, k);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(scaled));
                Assert.Equal(MeshRobustRepair.Defects.SelfIntersections, MeshRobustRepair.FindDefects(scaled));
            }
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
                // (rounded corners can take a contact away, but they turn nothing inside out)
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(moved, null));
            }
        }

        [Fact]
        public void PlaneCut_OfAModelWithSuchHollows_SameAtEveryScale()
        {
            DMesh3 mesh = UnionOf(BallAndCrumpledBall(7));
            var normal = new Vector3d(0.3, -0.5, 0.8).Normalized;
            var at = new SolidPlaneCut(mesh, 5 * normal, -normal);
            at.Compute();
            foreach (int k in new[] { -20, -30, -60 }) {
                var cut = new SolidPlaneCut(Scaled(mesh, k), Math.Pow(2, k) * 5 * normal, -normal);
                cut.Compute();
                Assert.Equal(at.Status, cut.Status);
                Assert.Equal(at.Error, cut.Error);
            }
        }

        [Fact]
        public void OrientationRepair_SameTrianglesAtEveryScale()
        {
            // one ball stands free and is inside out, the other is right
            DMesh3 mesh = Ball(1, 5), wrong = Ball(0.5, 4);
            wrong.ReverseOrientation();
            MeshTransforms.Translate(wrong, new Vector3d(3, 0.2, 0.1));
            MeshEditor.Append(mesh, wrong);
            foreach (int k in new[] { 0, -20, -30, -45, -60, -200 }) {
                DMesh3 scaled = Scaled(mesh, k);
                for (int run = 0; run < 2; ++run) {
                    var repair = new MeshRepairOrientation(scaled);
                    repair.OrientComponents();
                    repair.SolveGlobalOrientation();
                    Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(scaled));
                    Assert.True(MeshMeasurements.VolumeArea(scaled, scaled.TriangleIndices(), scaled.GetVertex).x > 0);
                }
            }
        }

        [Theory]
        [InlineData(330)]
        [InlineData(890)]
        public void CleanupOfAFold_SameAtEveryScale(int seed)
        {
            // a box with a few more corners, two of them moved: one edge is a fold that a flip removes. The flip compares with the old normals, weighted by area
            var random = new Random(seed);
            DMesh3 mesh = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.5)) }.Generate().MakeDMesh();
            for (int k = 0; k < 3; ++k) {
                int e = random.Next(mesh.MaxEdgeID);
                if (mesh.IsEdge(e))
                    mesh.SplitEdge(e, out _);
            }
            for (int k = 0; k < 2; ++k) {
                int v = random.Next(mesh.MaxVertexID);
                double next() => 2 * random.NextDouble() - 1;
                mesh.SetVertex(v, mesh.GetVertex(v) + 0.6 * new Vector3d(next(), next(), next()));
            }
            var expected = new DMesh3(mesh);
            var cleanup = new MeshPostRepairCleanup(expected);
            cleanup.Apply();
            Assert.Equal(1, cleanup.FixedFolds);
            foreach (int k in Exponents) {
                DMesh3 scaled = Scaled(mesh, k);
                var again = new MeshPostRepairCleanup(scaled);
                again.Apply();
                Assert.Equal(1, again.FixedFolds);
                Assert.Equal("", Invariance.Difference(expected, Scaled(scaled, -k)));
            }
        }

        [Fact]
        public void RemeshingToTheTargetsNormals_SameAtEveryScale()
        {
            // (each triangle turns to the normal of the target, weighted by its area: without areas nothing turned)
            Func<int, DMesh3> remesh = k => {
                DMesh3 mesh = Scaled(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.5)) }.Generate().MakeDMesh(), k);
                var remesher = new RemesherPro(mesh);
                remesher.SetTargetEdgeLength(0.4 * Math.Pow(2, k));
                remesher.SetProjectionTarget(MeshProjectionTarget.Auto(mesh));
                remesher.SharpEdgeReprojectionRemesh(3, 1);
                return Scaled(mesh, -k);
            };
            DMesh3 expected = remesh(0);
            foreach (int k in new[] { -30, -45, -60 })
                Assert.Equal("", Invariance.Difference(expected, remesh(k)));
        }

        [Fact]
        public void AreaAndNormal_OfRandomTriangles_ScaleExactly()
        {
            var random = new Random(4412);
            double next() => 2 * random.NextDouble() - 1;
            for (int i = 0; i < 500; ++i) {
                Vector3d a = new Vector3d(next(), next(), next()), b = new Vector3d(next(), next(), next()), c = new Vector3d(next(), next(), next());
                Vector3d normal = MathUtil.FastNormalArea(ref a, ref b, ref c, out double area);
                Vector3d slow = MathUtil.Normal(a, b, c);
                Assert.True(area > 0 && normal.IsNormalized && slow.Distance(normal) < 1e-9);
                foreach (int k in Exponents) {
                    double s = Math.Pow(2, k);
                    Vector3d sa = s * a, sb = s * b, sc = s * c;
                    Assert.Equal(normal, MathUtil.FastNormalArea(ref sa, ref sb, ref sc, out double scaledArea));
                    Assert.Equal(s * s * area, scaledArea);
                    Assert.Equal(slow, MathUtil.Normal(sa, sb, sc));
                }
            }
        }

        [Fact]
        public void AreaAndNormal_OfTrianglesWithoutAny_StayZero()
        {
            Vector3d o = Vector3d.Zero, x = Vector3d.AxisX;
            var flat = new List<(Vector3d a, Vector3d b, Vector3d c)> {
                (o, o, o), (o, x, x), (o, x, 2 * x), (o, x, new Vector3d(1, 1e-16, 0)),          // (as before: a sine below 2.2e-16)
                (o, x, new Vector3d(0.5, 1e-16, 0)), (new Vector3d(double.NaN, 0, 0), x, Vector3d.AxisY)
            };
            foreach (int k in new[] { 0, -30, -60 })
                foreach (var t in flat) {
                    double s = Math.Pow(2, k);
                    Vector3d a = s * t.a, b = s * t.b, c = s * t.c;
                    Assert.Equal(Vector3d.Zero, MathUtil.FastNormalArea(ref a, ref b, ref c, out double area));
                    Assert.Equal(0, area);
                    Assert.Equal(Vector3d.Zero, MathUtil.Normal(a, b, c));
                }
            // (and in a large triangle a cross product above 2.2e-16 still counts)
            Vector3d far = new Vector3d(10, 0, 0), beside = new Vector3d(10, 5e-17, 0);
            Assert.Equal(Vector3d.AxisZ, MathUtil.FastNormalArea(ref o, ref far, ref beside, out double sliver));
            Assert.Equal(2.5e-16, sliver, 1e-30);
            // a small sliver has a normal, with edges of one length and of two very different ones, in both orders
            foreach ((double one, double two) in new[] { (1e-9, 1e-9), (1e-6, 1e-12), (1e-12, 1e-6) }) {
                Vector3d along = new Vector3d(one, 0, 0), next = new Vector3d(two, 1e-13 * two, 0);
                Assert.Equal(Vector3d.AxisZ, MathUtil.FastNormalArea(ref o, ref along, ref next, out double small));
                Assert.Equal(0.5e-13, small / (one * two), 1e-20);
            }
            // a triangle of size 100 with one edge of 1e-16: no normal, as before; the same shape a thousandth as large has the same relative edge, and none either
            foreach (double size in new[] { 100.0, 1.0, 1e-3, 1e-30 }) {
                double edge = 1e-16 * Math.Min(1, size);
                Assert.Equal(Vector3d.Zero, MathUtil.Normal(o, new Vector3d(edge, 0, 0), new Vector3d(0, size, 0)));
                Assert.Equal(Vector3d.Zero, MathUtil.Normal(o, new Vector3d(0, size, 0), new Vector3d(edge, size, 0)));
            }
        }
    }
}

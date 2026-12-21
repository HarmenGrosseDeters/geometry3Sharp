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
    /// (#2363) A vertex whose face normals lie nearly on one great circle (a vertex of a finely faceted cylinder, or of a crease that bends slightly) got no corner polyhedron: three of
    /// its offset planes, or two and the miter cap, meet many d away along an edge, the edge planes relaxed to reach that point let the corner grow to the clipping box, and it was
    /// dropped. The wedges there have different end caps, so a gap down to the vertex stayed open: Failed, "result vertex distance (0*d) is below offset distance bound (0.9*d)".
    /// Four Thingi10K models (697213, 697216, 196209, 1482990) refused with the same angle lists. A vertex a little off a straight ridge lost its corner the same way, through the
    /// overlap margin of its two nearly opposite edges. Public API only (runs against the base library too).
    /// </summary>
    public class MeshMiteredOffsetExposedVertexTests
    {
        const MeshMiteredOffset.OffsetModes Outward = MeshMiteredOffset.OffsetModes.Outward;
        const MeshMiteredOffset.OffsetModes Inward = MeshMiteredOffset.OffsetModes.Inward;

        // vertex 0 with its ring (vertices 1 to n - 2), closed by the last vertex below; the comment gives the dihedral angles at vertex 0 in degrees
        static readonly Vector3d[][] Shapes = {
            // 11.7 4.5 0.3 7.5
            new[] { new Vector3d(0, 0, 0), new Vector3d(0.25, -4.57, 0.92), new Vector3d(0.03, 3.19, -0.62), new Vector3d(-0.02, 4.11, -0.81), new Vector3d(-0.28, 3.1, -0.66), new Vector3d(0.27, -0.31, -1.59) },
            // 9.6 2.0 12.2 0.6
            new[] { new Vector3d(0, 0, 0), new Vector3d(2.93, 2.98, -0.9), new Vector3d(1.3, 1.43, -0.43), new Vector3d(-1.47, -1.5, 0.45), new Vector3d(1.24, 1.01, -0.34), new Vector3d(-0.21, -0.24, -1.46) },
            // 128.7 7.5 0.0 122.2
            new[] { new Vector3d(0, 0, 0), new Vector3d(0.55, -0.91, -0.02), new Vector3d(0, 2.01, 0), new Vector3d(-0.53, 1.41, -0.05), new Vector3d(-0.53, 0.98, -0.05), new Vector3d(0, 0, -3.15) },
            // 12.2 168.5 156.4
            new[] { new Vector3d(0, 0, 0), new Vector3d(0, -6.72, 0), new Vector3d(0.56, 4.88, -0.08), new Vector3d(-0.28, -4.91, -0.02), new Vector3d(0, 0, -2.66) },
            // two ridges: the edges to the first and the last ring vertex are nearly opposite (179.95 and 179.77 degrees)
            new[] { new Vector3d(0, 0, 0), new Vector3d(-0.001, -1.23, 0), new Vector3d(1.297, -0.71, -0.21), new Vector3d(0, 2.75, 0), new Vector3d(0.218, -0.31, -2) },
            new[] { new Vector3d(0, 0, 0), new Vector3d(-0.005, -2.05, 0.04), new Vector3d(0.671, -1.61, -0.24), new Vector3d(1.288, 0.63, -0.23), new Vector3d(-0.003, 2.1, -0.04), new Vector3d(-0.864, -0.49, -2) },
            // four nearly straight ridges next to a nearly flat fan (shifted patch planes); see Outward_NearlyStraightRidge
            new[] { new Vector3d(0, 0, 0), new Vector3d(-0.001208, -1.021994, 4.8491318750955894E-05), new Vector3d(1.088929, -1.337071, -0.04266120751408193), new Vector3d(1.346443, -0.191827, -0.05281506726294612), new Vector3d(0.684855, 1.258182, -0.026905679635480448), new Vector3d(-0.001212, 1.328969, -8.944397344015876E-06), new Vector3d(0.115345, -0.136383, -2) },
            new[] { new Vector3d(0, 0, 0), new Vector3d(-1.4E-05, -2.778774, 1.3137861181737973E-06), new Vector3d(1.479679, -2.94059, -0.25513903151565204), new Vector3d(1.114381, -2.114663, -0.19210396957058334), new Vector3d(0.564491, -0.041055, -0.09732111238876474), new Vector3d(-9E-05, 1.136111, 9.450006912746997E-06), new Vector3d(-0.527155, -0.222507, -2) },
            new[] { new Vector3d(0, 0, 0), new Vector3d(-4.1E-05, -3.117226, -2.6136380088647716E-06), new Vector3d(0.779813, -0.74341, -0.2209108935677221), new Vector3d(0.603044, 2.539174, -0.17079222598559865), new Vector3d(-2E-05, 3.504029, 9.921954391362957E-06), new Vector3d(0.511429, 0.118901, -2) },
            new[] { new Vector3d(0, 0, 0), new Vector3d(-3E-06, -2.622467, 1.1476883781623495E-05), new Vector3d(0.555531, -0.555032, -0.041257229675958705), new Vector3d(1.302915, 0.656938, -0.09676569566809415), new Vector3d(0.840815, 1.980121, -0.062436302765851395), new Vector3d(-4E-06, 1.983804, -8.939692816221287E-06), new Vector3d(0.03875, 0.241974, -2) },
            // a ridge whose tip is between the miter limit and the clipping box
            new[] { new Vector3d(0, 0, 0), new Vector3d(-0.008502, -1.483807, 6.1944103903113584E-09), new Vector3d(0.669681, 0.91482, -0.10944797340539912), new Vector3d(0.639936, 1.781119, -0.10458665997841211), new Vector3d(-0.007866, 2.244072, 1.4767984597952713E-08), new Vector3d(-1.239206, -0.451088, -2) },
        };

        static DMesh3 Shape(int i)
        {
            var m = new DMesh3();
            Vector3d[] p = Shapes[i];
            foreach (Vector3d v in p) m.AppendVertex(v);
            int ring = p.Length - 2;
            for (int k = 0; k < ring; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % ring);
                m.AppendTriangle(ring + 1, 1 + (k + 1) % ring, 1 + k);
            }
            return m;
        }

        // the shape as a cavity in a box: its convex edges are the reflex edges of the solid, the ones the Inward offset builds wedges and corners on
        static DMesh3 Cavity(int i)
        {
            DMesh3 m = Shape(i);
            m.ReverseOrientation();
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)) };
            DMesh3 box = gen.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit = 4.0)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            op.Compute();
            return op;
        }

        static void AssertGoodOffset(MeshMiteredOffset op, DMesh3 input, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed(), label);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var tree = new DMeshAABBTree3(input, true);
            foreach (int v in op.Result.VertexIndices()) {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist);
                Assert.True(dist >= 0.998 * op.Distance, label + ": vertex at " + dist / op.Distance + " d");
            }
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(input, op.Result, op.Mode, op.Distance, op.MiterLimit);
            Assert.True(rep.Passed, label + ": " + rep.FailureSummary);
        }

        public static IEnumerable<object[]> Cases()
        {
            for (int i = 0; i < 6; ++i)
                foreach (double d in new[] { 0.02, 0.05, 0.1 })
                    yield return new object[] { i, d };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Outward_VertexGetsItsCorner(int shape, double d)
        {
            DMesh3 m = Shape(shape);
            Assert.True(m.IsClosed());
            AssertGoodOffset(Run(m, Outward, d), m, $"shape {shape} d {d}");
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Inward_CavityVertexGetsItsCorner(int shape, double d)
        {
            DMesh3 m = Cavity(shape);
            Assert.True(m.IsClosed());
            AssertGoodOffset(Run(m, Inward, d), m, $"cavity {shape} d {d}");
        }

        // The corner keeps its full overlap margin and its tip ends at the offset plane of the steep side. Margins small enough to shorten the tip left gaps on these shapes
        // (shape 6 below 0.9 d; shapes 8 and 9 a Success at 0.94 and 0.91 d that the oracle rejects), the uncut tip of shape 7 exceeded the miter bound.
        [Theory]
        [InlineData(6, 0.021)]
        [InlineData(7, 0.068)]
        [InlineData(8, 0.052)]
        [InlineData(9, 0.037)]
        public void Outward_NearlyStraightRidge(int shape, double d)
        {
            DMesh3 m = Shape(shape);
            AssertGoodOffset(Run(m, Outward, d), m, $"shape {shape} d {d}");
        }

        // The corner of a vertex a little off a straight ridge must not stick out over the steep side: with the full overlap margin it is a flat tip several d long between the two nearly
        // opposite edges. The angle between the top and the steep side is near 90 degrees, so the offset stays within 2 d of the input there.
        [Theory]
        [InlineData(4, 0.02)]
        [InlineData(4, 0.05)]
        [InlineData(4, 0.112)]
        [InlineData(5, 0.02)]
        [InlineData(5, 0.036)]
        [InlineData(5, 0.1)]
        [InlineData(10, 0.019)]
        public void Outward_RidgeVertexCornerHasNoTip(int shape, double d)
        {
            DMesh3 m = Shape(shape);
            MeshMiteredOffset op = Run(m, Outward, d);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            var tree = new DMeshAABBTree3(m, true);
            foreach (int v in op.Result.VertexIndices()) {
                Vector3d p = op.Result.GetVertex(v);
                if (p.Length > 6 * d) continue;   // vertex 0 is the origin
                tree.FindNearestTriangleByClosestPoint(p, out double dist);
                Assert.True(dist <= 2 * d, "vertex at " + dist / d + " d");
            }
        }

        // the corner grows to the clipping box along each axis in turn (cyclic permutations of the coordinates keep the orientation)
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void Outward_VertexGetsItsCorner_AlongEveryAxis(int shift)
        {
            for (int i = 0; i < Shapes.Length; ++i) {
                DMesh3 m = Shape(i);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    m.SetVertex(v, shift == 1 ? new Vector3d(p.z, p.x, p.y) : new Vector3d(p.y, p.z, p.x));
                }
                double d = i == 6 ? 0.021 : i == 7 ? 0.068 : i == 9 ? 0.037 : i == 10 ? 0.019 : 0.05;
                AssertGoodOffset(Run(m, Outward, d), m, $"shape {i} shift {shift}");
            }
        }

        // the same corner whatever the frame; the power-of-two scalings bit for bit
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Outward_SameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            for (int i = 0; i < 8; ++i) {
                const double d = 0.05;
                DMesh3 m = Shape(i), t = Invariance.Transformed(m, s);
                MeshMiteredOffset a = Run(m, Outward, d), b = Run(t, Outward, d * s.Scale);
                AssertGoodOffset(b, t, $"shape {i} {name}");
                DMesh3 back = Invariance.MappedBack(b.Result, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
                Assert.Equal(Invariance.Volume(a.Result), Invariance.Volume(back), 1e-5 * Invariance.Volume(a.Result));
            }
        }

        [Fact]
        public void Reuse_SameResultTwice()
        {
            var op = new MeshMiteredOffset { Mesh = Shape(0), Mode = Outward, Distance = 0.05 };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
        }
    }
}

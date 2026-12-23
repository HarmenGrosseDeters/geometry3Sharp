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

        // ---- DoubleSided: the corner must not stick out past the rim of an open sheet, or through the wall of a closed one. The oracle allows about 7 d at the default miter limit and
        // does not see such a spike, so these tests check the largest distance. ----

        static double LargestDistance(DMesh3 input, DMesh3 result, double d)
        {
            var tree = new DMeshAABBTree3(input, true);
            double max = 0;
            foreach (int v in result.VertexIndices()) {
                tree.FindNearestTriangleByClosestPoint(result.GetVertex(v), out double dist);
                max = Math.Max(max, dist);
            }
            return max / d;
        }

        static DMesh3 Star(Vector3d[] ring, Vector3d? below)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            foreach (Vector3d v in ring) m.AppendVertex(v);
            if (below.HasValue) m.AppendVertex(below.Value);
            for (int k = 0; k < ring.Length; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % ring.Length);
                if (below.HasValue) m.AppendTriangle(ring.Length + 1, 1 + (k + 1) % ring.Length, 1 + k);
            }
            return m;
        }

        // an open sheet with one interior vertex (the origin) a little inside the rim edge from the last to the first ring vertex
        static readonly Vector3d[][] SheetRings = {
            new[] { new Vector3d(1.48336251, 0, 0.0003315), new Vector3d(0.5999002, 1.11481632, -0.34683345), new Vector3d(-0.35557841, 1.08708629, -0.07130661), new Vector3d(-1.0499355, -0.01552455, 0.00048329) },
            new[] { new Vector3d(0.94878684, 0, -0.00000408), new Vector3d(2.10011654, 1.35169107, -0.18198278), new Vector3d(0.36211566, 0.66685704, -0.0897829), new Vector3d(-0.28591982, 1.55596647, -0.20948339), new Vector3d(-1.36919376, 1.43999179, -0.1938731), new Vector3d(-0.76233393, -0.0070263, -0.00000455) },
            new[] { new Vector3d(0.56914325, 0, 0.00000064), new Vector3d(0.73803546, 0.56083255, -0.01093199), new Vector3d(0.41130057, 1.25771454, -0.02450804), new Vector3d(-0.32451764, 1.10544489, -0.02154367), new Vector3d(-1.93165366, 1.43830425, -0.02802337), new Vector3d(-1.39413966, -0.01043477, 0.00000381) },
        };

        [Theory]
        [InlineData(0, 0.04351, 4.0)]
        [InlineData(1, 0.06601, 4.0)]
        [InlineData(2, 0.02228, 1.2)]
        public void DoubleSided_CornerNextToARimEndsAtTheRim(int sheet, double d, double miterLimit)
        {
            Vector3d[] ring = SheetRings[sheet];
            DMesh3 m = Star(ring, null);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(m, op.Result, op.Mode, d, miterLimit).Passed);
            double max = LargestDistance(m, op.Result, d);
            Assert.True(max <= 1.02, "largest distance " + max + " d");
            // the rim edge next to the vertex: nothing near the vertex lies beyond it (at the ends of the edge the walls of the next faces lean over it by about 0.1 d, as without the corner)
            Vector3d a = ring[ring.Length - 1], b = ring[0], n = MathUtil.Normal(Vector3d.Zero, a, b);
            Vector3d outward = (b - a).Cross(n).Normalized;
            if (outward.Dot(a) < 0) outward = -outward;
            foreach (int v in op.Result.VertexIndices()) {
                if (op.Result.GetVertex(v).Length > 5 * d) continue;
                double beyond = outward.Dot(op.Result.GetVertex(v) - a) / d;
                Assert.True(beyond <= 0.2, "vertex " + beyond + " d beyond the rim");
            }
        }

        // the sheet is reflex at a rim vertex next to the origin: no rim plane can bound the corner there without cutting the sheet's own offset, and its tip stood up to 2 d past the sheet
        [Theory]
        [InlineData(0, 0.03504806188993243, 4.0)]
        [InlineData(1, 0.012976028285821421, 1.2)]
        [InlineData(2, 0.03848078311891648, 4.0)]
        public void DoubleSided_CornerNextToAReflexRimEndsWithTheWedges(int sheet, double d, double miterLimit)
        {
            Vector3d[] ring = sheet == 0
                ? new[] { new Vector3d(1.958399611270368, 0.019577030605510668, -0.001020621399838702), new Vector3d(-0.3778147451797089, 0.0013880046913855016, -6.961020076570451E-05), new Vector3d(-0.8662359744953693, -2.5277039573982277E-05, -6.963407628290952E-11), new Vector3d(-0.16456387756665994, -0.2900020637781528, -0.009174959649909553) }
                : sheet == 1
                ? new[] { new Vector3d(1.5882154381706939, 0.04229840009508683, -0.002336289716619713), new Vector3d(-0.3170353183935512, 0.0001406387110650903, -7.034382745925245E-06), new Vector3d(-2.4523515305712884, -3.6491594930641526E-06, -1.6475709685437323E-12), new Vector3d(-0.12990341298484318, -0.7769217026061255, -0.07538459287532584) }
                : new[] { new Vector3d(1.2361206778635252, -0.047385075787050666, -0.0002750588911233365), new Vector3d(0.424183411146851, 0.7829000257720032, -0.11493138470738568), new Vector3d(-1.3651585707242804, -0.00016324682852050261, -3.264505998856748E-09), new Vector3d(-0.0627690758879564, -0.00016887474928770324, -3.4934730663849223E-09) };
            DMesh3 m = Star(ring, null);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(m, op.Result, op.Mode, d, miterLimit).Passed);
            double max = LargestDistance(m, op.Result, d);
            Assert.True(max <= 1.02, "largest distance " + max + " d");
        }

        // A strip below a finely stepped round rim (steps much shorter than d, vertices off the circle by 1e-3 d). Noise makes the rim reflex, no rim plane holds the corner of a rim vertex, and
        // it stood out 4 d past the sheet (as on the real model 238416). A rim vertex needs no such corner.
        static DMesh3 RimStrip()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(1.902267, 0.093449, 9.8E-05), new Vector3d(1.901341, 0.0924, -5.762892), new Vector3d(1.898482, 0.145659, 0.000129), new Vector3d(1.89849, 0.144955, -5.763113), new Vector3d(1.896328, 0.16617, 0.000127), new Vector3d(1.8972, 0.166967, -5.763275) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(1, 3, 0), new Index3i(3, 2, 0), new Index3i(3, 5, 4), new Index3i(3, 4, 2) })
                m.AppendTriangle(t);
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DoubleSided_RimVertexGetsNoCutBackCorner(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = RimStrip(), t = Invariance.Transformed(m, s);
            MeshMiteredOffset a = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, 1.0), b = Run(t, MeshMiteredOffset.OffsetModes.DoubleSided, s.Scale);
            Assert.True(a.Status == MeshMiteredOffset.OffsetStatus.Success && b.Status == a.Status, name + " " + a.Error + " " + b.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(t, b.Result, b.Mode, s.Scale, 4.0).Passed);
            Assert.Equal(0, a.CutBackCornerCount);
            DMesh3 back = Invariance.MappedBack(b.Result, s);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
            double max = LargestDistance(m, back, 1.0);
            Assert.True(max <= 1.01, "largest distance " + max + " d");
        }

        // The first of these sheets with a flat strip beyond the rim edge next to the vertex: the edge across is no rim any more, so no rim plane holds the tip, and the strip is narrower than the tip is
        // long: it stood out 2.3 d (as on the real model 238416: bends of a few degrees, tip 4.6 d).
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DoubleSided_TipEndsAtTheNaturalMiter(string name)
        {
            const double d = 0.04351;
            Similarity s = Similarity.ByName(name);
            Vector3d[] ring = SheetRings[0];
            DMesh3 m = Star(ring, null);
            Vector3d a = ring[ring.Length - 1], b = ring[0], n = MathUtil.Normal(Vector3d.Zero, a, b);
            Vector3d outward = (b - a).Cross(n).Normalized;
            if (outward.Dot(a) < 0) outward = -outward;
            m.AppendTriangle(1, ring.Length, m.AppendVertex(0.5 * (a + b) + 0.5 * d * outward));
            DMesh3 t = Invariance.Transformed(m, s);
            MeshMiteredOffset one = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d), op = Run(t, MeshMiteredOffset.OffsetModes.DoubleSided, d * s.Scale);
            Assert.True(one.Status == MeshMiteredOffset.OffsetStatus.Success && op.Status == one.Status, name + " " + one.Error + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(t, op.Result, op.Mode, d * s.Scale, 4.0).Passed);
            Assert.True(op.CutBackCornerCount >= 1);
            DMesh3 back = Invariance.MappedBack(op.Result, s);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(one.Result, back) ?? "");
            double max = LargestDistance(m, back, d);
            Assert.True(max <= 1.03, "largest distance " + max + " d");
        }

        // At a reflex rim no plane holds the corner before its tips are cut at the natural miter: the box check must wait for that cut there, else the vertex is left exposed (0 d) and the sheet is refused.
        [Fact]
        public void DoubleSided_CornerAtAReflexRimIsCutBeforeTheBoxCheck()
        {
            const double d = 0.1698;
            var m = new DMesh3();
            foreach (var v in new[] {
                Vector3d.Zero, new Vector3d(1.098, 0, 0), new Vector3d(0.938, 0.871, -0.069), new Vector3d(0.554, 1.814, -0.143), new Vector3d(-0.121, 0.815, -0.064), new Vector3d(-0.720, 0.566, -0.044),
                new Vector3d(-1.416, -0.001, 0), new Vector3d(0.855, 1.138, -0.091), new Vector3d(0.152, 1.496, -0.118), new Vector3d(-1.069, 0.441, -0.038), new Vector3d(0.520, -0.430, 0.024) })
                m.AppendVertex(v);
            foreach (var t in new[] {
                new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5), new Index3i(0, 5, 6), new Index3i(0, 6, 1),
                new Index3i(3, 2, 7), new Index3i(4, 3, 8), new Index3i(6, 5, 9), new Index3i(1, 6, 10) })
                m.AppendTriangle(t);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d, 1.2);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(2, op.CutBackCornerCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(m, op.Result, op.Mode, d, 1.2).Passed);
        }

        static DMesh3 Tetrahedron(params Vector3d[] v)
        {
            var m = new DMesh3();
            foreach (Vector3d p in v) m.AppendVertex(p);
            foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(3, 1, 0), new Index3i(1, 3, 2), new Index3i(2, 3, 0) })
                m.AppendTriangle(t);
            return m;
        }

        // A flat tetrahedron whose vertex at the origin lies a little off the straight edge across: the planes across meet the faces at a flat angle, so the tip of the cut-back corner still
        // reached the box (11 d) and the vertex stayed exposed (0 d). Reduced from a fuzz case of 400 triangles.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Outward_FlatTipBeyondTheBoxEndsAtTheNaturalMiter(string name)
        {
            const double d = 1.0;
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Tetrahedron(new Vector3d(-1.2392, -1.9869, -0.0009), Vector3d.Zero, new Vector3d(0.5059, 0.8048, 0.0004), new Vector3d(-0.3625, 1.6219, 0.0004));
            DMesh3 t = Invariance.Transformed(m, s);
            MeshMiteredOffset one = Run(m, MeshMiteredOffset.OffsetModes.Outward, d), op = Run(t, MeshMiteredOffset.OffsetModes.Outward, d * s.Scale);
            Assert.True(one.Status == MeshMiteredOffset.OffsetStatus.Success && op.Status == one.Status, name + " " + one.Error + " " + op.Error);
            Assert.Equal(1, op.CutBackCornerCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(t, op.Result, op.Mode, d * s.Scale, 4.0).Passed);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(one.Result, Invariance.MappedBack(op.Result, s)) ?? "");
        }

        // At a knife edge (the face normals have no strict cone) the same cut would leave a gap of 0.90 to 0.95 d. The tip is cut at the miter limit there (#2062) and has no gap.
        [Theory]
        [InlineData(4.946257, -4.7e-5, -5.21578, -1.06e-4, 7.7e-5, 0.101337, 0.116103, 7.7e-5, 1.5)]
        [InlineData(5.27289, 3.61e-4, -7.310908, -8e-6, -4.85e-4, -0.054832, 0.128878, 9.3e-5, 2.0)]
        public void Outward_KnifeEdgeTipIsCutAtTheMiterLimit(double x0, double z0, double x1, double y1, double z1, double x3, double y3, double z3, double miterLimit)
        {
            DMesh3 m = Tetrahedron(new Vector3d(x0, 0, z0), new Vector3d(x1, y1, z1), Vector3d.Zero, new Vector3d(x3, y3, z3));
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.Outward, 1.0, miterLimit);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            MeshMiteredOffsetThinBladeTests.AssertNoNotch(op.Result, m, 1.0, "knife edge");
        }

        // Only the rim of the corner's own fan counts: a loose flap that touches the solid in the exposed vertex does not take its corner away.
        [Fact]
        public void DoubleSided_FlapAtTheVertexKeepsItsCorner()
        {
            const double d = 0.05;
            DMesh3 m = Shape(0);
            int a = m.AppendVertex(new Vector3d(0.3, 0.2, 2)), b = m.AppendVertex(new Vector3d(-0.3, 0.2, 2));
            m.AppendTriangle(0, a, b);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.CutBackCornerCount >= 1);
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(m, op.Result, op.Mode, d, 4.0).Passed);
        }

        static DMesh3 WallSolid(int solid)
        {
            return solid == 0
                ? Star(new[] { new Vector3d(2.6206141156706093, 0, -5.8158663705628896E-05), new Vector3d(1.5525849648122423, 0.6242721398051997, -0.09618751295916693), new Vector3d(0.9038576487782684, 1.032644371023315, -0.15896839417973735), new Vector3d(0.1331413712708114, 1.083548809016757, -0.16715047479906825), new Vector3d(-0.3527339791393781, 1.1247413183461392, -0.17339219790774377), new Vector3d(-1.5298631947675627, 1.7038483288801765, -0.26245488801431477), new Vector3d(-1.5945433133295481, 0.9670730195613793, -0.14889512429986523), new Vector3d(-2.4453486838788057, -0.00743244944516157, -0.000116291442974649) },
                    new Vector3d(0.0332608980980054, -0.5272926414346895, -2.674347543937316))
                : Star(new[] { new Vector3d(2.122537979447533, 0, -0.002442972176704892), new Vector3d(1.0289617016029076, 1.0330222196753585, -0.2837516513846202), new Vector3d(0.3607884502324785, 1.3176670963579877, -0.3554923158250835), new Vector3d(-0.5072574055247177, 1.2832971078483753, -0.3510045115270618), new Vector3d(-1.7107925616836612, 1.556714402124738, -0.4259344899051445), new Vector3d(-2.6843902149441714, -0.0177839681323451, 0.001263881766412912) },
                    new Vector3d(-0.11511266350984231, -1.214258679588347, -2.6724808759393546));
        }

        // a closed solid whose corner on the inner side sees only valleys across: its tip came out through the wall. The shell reaches no farther than the outward offset does.
        [Theory]
        [InlineData(0, 0.08191841150859604, 10.0)]
        [InlineData(1, 0.12396467096677856, 4.0)]
        public void DoubleSided_CornerStaysInsideTheWall(int solid, double d, double miterLimit)
        {
            DMesh3 m = WallSolid(solid);
            Assert.True(m.IsClosed());
            MeshMiteredOffset shell = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit), outward = Run(m, Outward, d, miterLimit);
            Assert.True(shell.Status == MeshMiteredOffset.OffsetStatus.Success, shell.Error);
            Assert.True(outward.Status == MeshMiteredOffset.OffsetStatus.Success, outward.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(shell.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(m, shell.Result, shell.Mode, d, miterLimit).Passed);
            double max = LargestDistance(m, shell.Result, d), reference = LargestDistance(m, outward.Result, d);
            Assert.True(max <= reference + 0.01, "largest distance " + max + " d, outward " + reference + " d");
        }

        static double ShellVolume(DMesh3 m, double d, double miterLimit)
        {
            MeshMiteredOffset outward = Run(m, Outward, d, miterLimit), inward = Run(m, Inward, d, miterLimit);
            Assert.True(outward.Status == MeshMiteredOffset.OffsetStatus.Success, outward.Error);
            Assert.True(inward.Status == MeshMiteredOffset.OffsetStatus.Success, inward.Error);
            return Invariance.Volume(outward.Result) - Invariance.Volume(inward.Result);
        }

        [Fact]
        public void DoubleSided_ShellOfASolidIsOutwardWithoutInward()
        {
            DMesh3 m = WallSolid(1);
            foreach (double d in new[] { 0.0819, 0.12396 })
                foreach (double miterLimit in new[] { 1.5, 4.0 }) {
                    MeshMiteredOffset shell = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit);
                    Assert.True(shell.Status == MeshMiteredOffset.OffsetStatus.Success, shell.Error);
                    Assert.Equal(0.0, (Invariance.Volume(shell.Result) - ShellVolume(m, d, miterLimit)) / (d * d * d), 1e-3);
                }
        }

        // the exposed vertices of the shapes above, as shells
        [Theory]
        [MemberData(nameof(Cases))]
        public void DoubleSided_VertexGetsItsCorner(int shape, double d)
        {
            DMesh3 m = Shape(shape);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d);
            AssertGoodOffset(op, m, $"shell {shape} d {d}");
            // the shell of a solid is its outward offset without its inward one: the corner adds nothing and lacks nothing
            Assert.Equal(0.0, (Invariance.Volume(op.Result) - ShellVolume(m, d, 4.0)) / (d * d * d), 1e-3);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DoubleSided_SameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            for (int i = 0; i < 2; ++i) {
                double d = i == 0 ? 0.04351 : 0.06601;
                DMesh3 m = Star(SheetRings[i], null), t = Invariance.Transformed(m, s);
                MeshMiteredOffset a = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, d), b = Run(t, MeshMiteredOffset.OffsetModes.DoubleSided, d * s.Scale);
                Assert.True(a.Status == MeshMiteredOffset.OffsetStatus.Success && b.Status == a.Status, name + " " + a.Error + " " + b.Error);
                DMesh3 back = Invariance.MappedBack(b.Result, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
                Assert.True(LargestDistance(m, back, d) <= 1.02);
                Assert.Equal(Invariance.Volume(a.Result), Invariance.Volume(back), 1e-5 * Invariance.Volume(a.Result));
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

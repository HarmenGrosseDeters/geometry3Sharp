using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2062) The Outward offset of a thin blade: a closed tetrahedron whose tip is two faces that fold back onto each other. Where its bottom faces are within CoplanarDotThreshold of each
    // other (1 - dot < 1e-10: a tip thinner than about 1.8e-6 of its length) they become one patch with the mean normal, which is no longer perpendicular to the creases of its own
    // faces; the bevel direction of the wedge was then the direction of that tilt, the corners of the rim were dropped, and the offset was refused. The joins at blades
    // (docs/internal/design/MITERED_BLADE_JOINS.md) take the direction from the edge and never drop a corner of a blade.
    public class MeshMiteredOffsetThinBladeTests
    {
        // the coplanar threshold of the class, as a test-local constant (the tests of this file use only the public API; the file
        // MeshMiteredOffsetThinBladeRuleTests.cs asserts that it equals the library's internal one)
        internal const double CoplanarDotThresholdValue = 1.0 - 1e-10;

        // thin tetrahedron: the edge (a, b), a third vertex c in the plane of the top face, and a fourth c2 a distance t below that plane (on the line b - c, so its side face is a sliver)
        static DMesh3 Blade(double t)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-1, 0, 0)), b = m.AppendVertex(new Vector3d(1.3, 0, 0));
            int c = m.AppendVertex(new Vector3d(0.2, 1.1, 0)), c2 = m.AppendVertex(new Vector3d(0.3, 1.0, -t));
            m.AppendTriangle(a, b, c); m.AppendTriangle(b, a, c2); m.AppendTriangle(b, c2, c); m.AppendTriangle(a, c, c2);
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, double d)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
            op.Compute();
            return op;
        }

        static void AssertSucceeded(MeshMiteredOffset op, DMesh3 input, double d, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(Invariance.Volume(op.Result) > Invariance.Volume(input), label);
            AssertNoNotch(op.Result, input, d, label);
        }

        // no point of the result is nearer than d to the input: every triangle sampled at its vertices, edges and inside (a notch at a blade has all its corners at d or on its walls)
        internal static void AssertNoNotch(DMesh3 result, DMesh3 input, double d, string label, double lower = 0.999)
        {
            var tree = new DMeshAABBTree3(input, true);
            const int n = 6;
            foreach (int t in result.TriangleIndices())
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j)
                    {
                        tree.FindNearestTriangleByClosestPoint(result.GetTriBaryPoint(t, i / (double)n, j / (double)n, (n - i - j) / (double)n), out double dist);
                        Assert.True(dist >= lower * d, label + ": a point at " + dist / d + " d");
                    }
        }

        // thickness sweep: the offset succeeds with the whole contract, down to a tip of 1e-11 of its length
        [Theory]
        [InlineData(1e-2)]
        [InlineData(1e-3)]
        [InlineData(1e-4)]
        [InlineData(1e-5)]
        [InlineData(1e-6)]
        [InlineData(1e-7)]
        [InlineData(1e-8)]
        [InlineData(1e-9)]
        [InlineData(1e-10)]
        [InlineData(1e-11)]
        public void ThicknessSweep_Succeeds(double t)
        {
            DMesh3 blade = Blade(t);
            Assert.True(blade.IsClosed());
            AssertSucceeded(Run(blade, 0.05), blade, 0.05, "t " + t);
        }

        // the coplanar threshold is no boundary: the two bottom faces are one patch where 1 - dot(n1, n2) <= 1 - CoplanarDotThreshold; find the thickness by bisection and
        // test 5 % below and above it (the faces' normals differ by 1.4e-5 rad there). The volumes agree within a percent (the cuts at the miter limit lie differently: two planes below, three above)
        [Fact]
        public void TheCoplanarThreshold_IsNoBoundary()
        {
            bool Merged(double t)
            {
                DMesh3 m = Blade(t);
                var ids = m.TriangleIndices().ToList();
                return m.GetTriNormal(ids[1]).Dot(m.GetTriNormal(ids[3])) > CoplanarDotThresholdValue;
            }
            double lo = 1e-7, hi = 1e-4;       // merged at lo, not at hi
            Assert.True(Merged(lo) && !Merged(hi));
            for (int i = 0; i < 80; ++i) { double mid = Math.Sqrt(lo * hi); if (Merged(mid)) lo = mid; else hi = mid; }
            double tStar = Math.Sqrt(lo * hi);
            Assert.InRange(tStar, 1e-6, 3e-6);
            DMesh3 above = Blade(1.05 * tStar), below = Blade(0.95 * tStar);
            var a = Run(above, 0.05);
            var b = Run(below, 0.05);
            AssertSucceeded(a, above, 0.05, "above");
            AssertSucceeded(b, below, 0.05, "below");
            double va = Invariance.Volume(a.Result), vb = Invariance.Volume(b.Result);
            Assert.True(Math.Abs(va - vb) <= 0.01 * va, "volumes " + va + " " + vb);
        }

        // every frame gives a clean offset, the 2^k scalings bit for bit the same one
        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-7)]
        public void Similarities_Succeed_ExactScalesBitForBit(double t)
        {
            DMesh3 blade = Blade(t);
            var reference = Run(blade, 0.05);
            AssertSucceeded(reference, blade, 0.05, "reference");
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 framed = Invariance.Transformed(blade, s);
                double ds = s.ApplyLength(0.05);
                var op = Run(framed, ds);
                AssertSucceeded(op, framed, ds, s.Name);
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
        }

        // a reused instance gives the result of a fresh one, bit for bit
        [Fact]
        public void Reuse_GivesTheResultOfAFreshInstance()
        {
            var op = new MeshMiteredOffset { Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05 };
            foreach (double t in new[] { 1e-7, 1e-3, 1e-7 })
            {
                op.Mesh = Blade(t);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal("", Invariance.Difference(Run(Blade(t), 0.05).Result, op.Result));
            }
        }

        // the same blade as a cavity of a solid (a box with the reversed blade inside it): the Inward and the DoubleSided offset meet the thin tip on their negative side (isNegSide)
        static DMesh3 BoxWithBladeCavity(double t)
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-3, -3, -3), new Vector3d(3, 3, 3));
            int a = m.AppendVertex(new Vector3d(-1, 0, 0)), b = m.AppendVertex(new Vector3d(1.3, 0, 0));
            int c = m.AppendVertex(new Vector3d(0.2, 1.1, 0)), c2 = m.AppendVertex(new Vector3d(0.3, 1.0, -t));
            m.AppendTriangle(a, c, b); m.AppendTriangle(b, c2, a); m.AppendTriangle(b, c, c2); m.AppendTriangle(a, c2, c);
            return m;
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void BladeCavity_NegativeSide_Succeeds(MeshMiteredOffset.OffsetModes mode)
        {
            foreach (double t in new[] { 1e-3, 1e-7 })
            {
                DMesh3 m = BoxWithBladeCavity(t);
                var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = 0.05, ConvexInsetEnabled = false };
                Assert.True(op.Compute(), t + ": " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                AssertNoNotch(op.Result, m, 0.05, mode + " " + t);
            }
        }

        // a wedge prism whose straight tip has an extra vertex in its middle (a subdivided knife edge, common in CAD tessellation): the tip edge from (0,0,0) to (0,0,1) with a vertex at
        // (0,0,0.5), back edges at (1, +-tan(alpha / 2), z), the two long faces as fans of exactly coplanar triangles (each a merged patch). The two near-antiparallel edges at the middle vertex
        // are the two halves of one straight tip, its missing corner is correct (the collinear wedges share their cap, #2051): it needs no corner
        // bend: the middle vertex of the tip moved by bend along the bisector of the wedge (the tip bent in the blade plane); kink: the -y side as two planes that meet along the line from
        // the middle vertex to the middle of the back edge, the middle of the back edge moved by kink in y (negative: outwards, a convex kink)
        static DMesh3 WedgePrism(double alpha, int rotationSeed, double bend = 0, double kink = 0)
        {
            double h = Math.Tan(alpha / 2);
            var m = new DMesh3();
            int t0 = m.AppendVertex(new Vector3d(0, 0, 0)), tm = m.AppendVertex(new Vector3d(bend, 0, 0.5)), t1 = m.AppendVertex(new Vector3d(0, 0, 1));
            int p0 = m.AppendVertex(new Vector3d(1, h, 0)), p1 = m.AppendVertex(new Vector3d(1, h, 1));
            int q0 = m.AppendVertex(new Vector3d(1, -h, 0)), q1 = m.AppendVertex(new Vector3d(1, -h, 1));
            var tris = new List<Index3i> {
                new Index3i(tm, t0, p0), new Index3i(tm, p0, p1), new Index3i(tm, p1, t1),         // the +y face, a fan around the middle vertex
                new Index3i(p0, q0, q1), new Index3i(p0, q1, p1),                                  // the back
                new Index3i(t0, q0, p0), new Index3i(t1, p1, q1) };                                // the two ends
            if (kink == 0)
            {
                tris.Add(new Index3i(tm, q0, t0)); tris.Add(new Index3i(tm, q1, q0)); tris.Add(new Index3i(tm, t1, q1));       // the -y face
            }
            else
            {
                // the back edge gets a middle vertex, the -y side two quads (each split in two triangles): lower (t0, q0, qm, tm), upper (tm, qm, q1, t1)
                int qm = m.AppendVertex(new Vector3d(1, -h + kink, 0.5));
                tris.RemoveAt(3); tris.RemoveAt(3);
                tris.Add(new Index3i(p0, q0, qm)); tris.Add(new Index3i(p0, qm, p1)); tris.Add(new Index3i(p1, qm, q1));        // the back with the middle vertex of the edge q0-q1
                tris.Add(new Index3i(t0, q0, qm)); tris.Add(new Index3i(t0, qm, tm));
                tris.Add(new Index3i(tm, qm, q1)); tris.Add(new Index3i(tm, q1, t1));
            }
            Vector3d c = new Vector3d(0.6, 0, 0.5);
            foreach (var f in tris)
            {
                Vector3d a = m.GetVertex(f.a), b = m.GetVertex(f.b), cc = m.GetVertex(f.c);
                bool outward = (b - a).Cross(cc - a).Dot((a + b + cc) / 3 - c) > 0;
                if (outward) m.AppendTriangle(f.a, f.b, f.c); else m.AppendTriangle(f.a, f.c, f.b);
            }
            if (rotationSeed > 0)
            {
                var rng = new Random(rotationSeed);
                Vector3d ax = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized;
                var q = new Quaterniond(ax, 360.0 * rng.NextDouble());
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, q * m.GetVertex(v));
            }
            return m;
        }

        // the full contract of a clean offset, with the upper bound of the verification (MiterLimit * sqrt(3) * 1.05 d)
        static void AssertCleanOffset(MeshMiteredOffset op, DMesh3 input, double d, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(Invariance.AllFinite(op.Result), label);
            Assert.True(Invariance.Volume(op.Result) > Invariance.Volume(input), label);
            var tree = new DMeshAABBTree3(input, true);
            double upper = op.MiterLimit * Math.Sqrt(3.0) * 1.05;
            foreach (int v in op.Result.VertexIndices())
            {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist);
                Assert.True(dist >= 0.9 * d && dist <= upper * d, label + ": vertex at " + dist / d + " d");
            }
        }

        [Theory]
        [InlineData(9e-5, 0, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(5e-5, 1, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(3e-5, 2, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(2e-5, 1, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(9e-5, 2, MeshMiteredOffset.OffsetModes.DoubleSided)]
        [InlineData(5e-5, 0, MeshMiteredOffset.OffsetModes.DoubleSided)]
        [InlineData(3e-5, 1, MeshMiteredOffset.OffsetModes.DoubleSided)]
        [InlineData(2e-5, 2, MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void SubdividedStraightTip_IsOffsetAsBefore(double alpha, int rotationSeed, MeshMiteredOffset.OffsetModes mode)
        {
            DMesh3 wedge = WedgePrism(alpha, rotationSeed);
            Assert.True(wedge.IsClosed());
            Assert.True(Invariance.Volume(wedge) > 0);
            var op = new MeshMiteredOffset { Mesh = wedge, Mode = mode, Distance = 0.05 };
            Assert.True(op.Compute(), op.Status + " " + op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(Invariance.Volume(op.Result) > Invariance.Volume(wedge));
            var tree = new DMeshAABBTree3(wedge, true);
            foreach (int v in op.Result.VertexIndices())
            {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist);
                Assert.True(dist >= 0.9 * 0.05, "vertex at " + dist / 0.05 + " d");
            }
        }


        public static IEnumerable<object[]> BentTipCases()
        {
            foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.DoubleSided })
                foreach (double alpha in new[] { 2e-5, 5e-5, 9e-5 })
                    foreach (double eps in new[] { 4e-6, 1e-4, 1e-3, 1e-2 })
                        foreach (int rotation in new[] { 0, 1 })
                            yield return new object[] { mode, alpha, eps, rotation };
        }

        // a slightly BENT tip (the middle vertex moved by eps along the bisector): the fan faces are merged, the rim vertices of the tip have near-antiparallel non-collinear edges, but the
        // offset is clean (review of #2072)
        [Theory, MemberData(nameof(BentTipCases))]
        public void BentTip_IsOffsetAsBefore(MeshMiteredOffset.OffsetModes mode, double alpha, double eps, int rotation)
        {
            DMesh3 wedge = WedgePrism(alpha, rotation, bend: eps);
            Assert.True(wedge.IsClosed());
            var op = new MeshMiteredOffset { Mesh = wedge, Mode = mode, Distance = 0.05 };
            op.Compute();
            AssertCleanOffset(op, wedge, 0.05, $"alpha {alpha} eps {eps} rotation {rotation} {mode}");
        }

        // a bend that the neighbouring wedges do not cover: the corner at the bend has to be built
        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void BentTipOfOneTenth_Succeeds(MeshMiteredOffset.OffsetModes mode)
        {
            foreach (double alpha in new[] { 2e-5, 5e-5, 9e-5 })
                foreach (int rotation in new[] { 0, 1 })
                {
                    DMesh3 wedge = WedgePrism(alpha, rotation, bend: 0.1);
                    var op = new MeshMiteredOffset { Mesh = wedge, Mode = mode, Distance = 0.05 };
                    op.Compute();
                    AssertCleanOffset(op, wedge, 0.05, $"alpha {alpha} rotation {rotation}");
                    AssertNoNotch(op.Result, wedge, 0.05, $"alpha {alpha} rotation {rotation}");
                }
        }

        // a kinked dihedral (the -y side as two planes that meet at the middle vertex)
        [Theory]
        [InlineData(5e-5, -2e-5)]
        [InlineData(5.5e-5, -3e-5)]
        [InlineData(5e-5, -1e-3)]
        public void KinkedSide_Succeeds(double alpha, double kink)
        {
            DMesh3 wedge = WedgePrism(alpha, 1, bend: 1e-3, kink: kink);
            Assert.True(wedge.IsClosed());
            var op = new MeshMiteredOffset { Mesh = wedge, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05 };
            op.Compute();
            AssertCleanOffset(op, wedge, 0.05, "kink " + kink);
            AssertNoNotch(op.Result, wedge, 0.05, "kink " + kink);
        }

        // invariance over Similarity.All() for the bent tip: the 2^k scalings give the scaled result bit for bit, every other frame a clean offset
        [Fact]
        public void BentTip_Similarities()
        {
            DMesh3 wedge = WedgePrism(5e-5, 0, bend: 1e-3);
            var reference = Run(wedge, 0.05);
            AssertCleanOffset(reference, wedge, 0.05, "reference");
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 framed = Invariance.Transformed(wedge, s);
                double ds = s.ApplyLength(0.05);
                var op = Run(framed, ds);
                AssertCleanOffset(op, framed, ds, s.Name);
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
        }

    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What the MaxDeviation limit of Reducer and Remesher rests on (issue 3930, wave R1): a reference triangle whose corners lie
    /// on a line up to rounding must not make a flat region, and the collapse rules and helper bounds around it.
    /// </summary>
    public class DeviationSliverTests
    {
        // A flat sheet y = 0 of cells of 4, x in [-4, 20], z in [-12, 12] (notched: without x > 8 and z > 4). Its first triangle has its corners on one line that rises out of
        // the sheet, and the cross product of that rounds to a noise vector along y
        static DMesh3 SheetWithSliverFirst(bool notched = false)
        {
            var m = new DMesh3();
            int va = m.AppendVertex(new Vector3d(0, 0, 0)), vb = m.AppendVertex(new Vector3d(0.008, 0.015625, 0.0056)),
                vc = m.AppendVertex(new Vector3d(0.024, 0.046875, 0.0168));
            int p0 = m.AppendVertex(new Vector3d(-0.55, 0, 0.7)), p1 = m.AppendVertex(new Vector3d(-0.25, 0, 0.8)),
                p2 = m.AppendVertex(new Vector3d(0.5, 0, -0.7));
            foreach (var t in new[] { (va, vb, vc), (vb, va, p0), (vc, vb, p1), (va, vc, p2), (vb, p0, p1) })
                m.AppendTriangle(t.Item1, t.Item2, t.Item3);
            var g = new int[7, 7];
            for (int x = 0; x < 7; ++x)
                for (int z = 0; z < 7; ++z)
                    g[x, z] = (x == 1 && z == 3) ? va : m.AppendVertex(new Vector3d((x - 1) * 4, 0, (z - 3) * 4));
            for (int x = 0; x < 6; ++x)
                for (int z = 0; z < 6; ++z) {
                    if (x <= 1 && z >= 2 && z <= 3) continue;
                    if (notched && x >= 3 && z >= 4) continue;
                    m.AppendTriangle(g[x, z], g[x, z + 1], g[x + 1, z]);
                    m.AppendTriangle(g[x + 1, z], g[x, z + 1], g[x + 1, z + 1]);
                }
            int g02 = g[0, 2], g03 = g[0, 3], g04 = g[0, 4], g14 = g[1, 4], g24 = g[2, 4], g23 = g[2, 3], g22 = g[2, 2], g12 = g[1, 2];
            foreach (var t in new[] { (p0, va, g03), (va, g02, g03), (va, p2, g02), (p2, g12, g02), (p2, g22, g12), (p2, g23, g22),
                (p2, vc, g23), (vc, g24, g23), (vc, p1, g24), (p1, g14, g24), (p1, p0, g14), (p0, g04, g14), (p0, g03, g04) })
                m.AppendTriangle(t.Item1, t.Item2, t.Item3);
            return m;
        }

        // the largest distance to the tree over a lattice of points on every triangle
        static double Farthest(DMesh3 mesh, DMeshAABBTree3 tree)
        {
            double far = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                for (int i = 0; i <= 32; ++i)
                    for (int j = 0; i + j <= 32; ++j) {
                        tree.FindNearestTriangle(a + (b - a) * (i / 32.0) + (c - a) * (j / 32.0), out double sqr);
                        far = Math.Max(far, Math.Sqrt(sqr));
                    }
            }
            return far;
        }

        // two triangles within 1 of the sheet whose collapse gives one that reaches 1.29
        static (DMesh3 reference, DMesh3 mesh) Collapse(Similarity s, bool reduce = false)
        {
            DMesh3 reference = SheetWithSliverFirst(notched: true);
            foreach (int v in reference.VertexIndices().ToList())
                reference.SetVertex(v, s.Apply(reference.GetVertex(v)));
            var m = new DMesh3();
            foreach (var p in Input)
                m.AppendVertex(s.Apply(p));
            m.AppendTriangle(0, 1, 3);
            m.AppendTriangle(1, 2, 3);
            var constraints = new MeshConstraints();
            foreach (int v in new[] { 0, 2, 3 })
                constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            if (reduce) {
                var reducer = new Reducer(m) { MaxDeviation = s.Scale, PreserveBoundaryShape = false };
                reducer.SetDeviationReference(reference);
                reducer.SetExternalConstraints(constraints);
                reducer.ReduceToTriangleCount(1);
            } else {
                var remesher = new Remesher(m) { MaxDeviation = s.Scale, EnableFlips = false, EnableSmoothing = false };
                remesher.SetDeviationReference(reference);
                remesher.SetExternalConstraints(constraints);
                remesher.SetTargetEdgeLength(100 * s.Scale);
                remesher.BasicRemeshPass();
            }
            return (reference, m);
        }

        static readonly Vector3d[] Input = { new Vector3d(0.790557874269112, -0.3596054154260109, 7.442408585195622), new Vector3d(5.574625650665082, -0.5902922458668669, 4.997786389779201), new Vector3d(9.772963107923493, -0.9317305069098857, 4.227369739314248), new Vector3d(11.1390636824719, 0.4618463448536798, -10.907166287259741) };

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Remesher_SliverInTheReference_StaysWithinMaxDeviation(Similarity s)
        {
            var (reference, mesh) = Collapse(s);
            Assert.True(Farthest(mesh, new DMeshAABBTree3(reference, true)) <= s.Scale * (1 + 1e-6));
            if (s.IsExact) {
                var (_, unit) = Collapse(Similarity.All().First());
                Assert.Equal(unit.TriangleCount, mesh.TriangleCount);
                foreach (int v in unit.VertexIndices())
                    Assert.Equal(s.Apply(unit.GetVertex(v)), mesh.GetVertex(v));
            }
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void Reducer_SliverInTheReference_StaysWithinMaxDeviation(Similarity s)
        {
            var (reference, mesh) = Collapse(s, reduce: true);
            Assert.True(Farthest(mesh, new DMeshAABBTree3(reference, true)) <= s.Scale * (1 + 1e-6));
        }

        [Fact]
        public void FlatRegions_SliverSeed_DoesNotCoverATriangleFarOutside()
        {
            DMesh3 mesh = SheetWithSliverFirst();
            var tree = new DMeshAABBTree3(mesh, true);
            Vector3d a = new Vector3d(-5.1, 0.9, -12.75), b = new Vector3d(12.6, 0.9, 2), c = new Vector3d(12, 0.9, 6.25);
            int near = tree.FindNearestTriangle((a + b + c) / 3);
            Assert.True(tree.FindNearestTriangle(a, 1.5) == DMesh3.InvalidID);
            FlatRegions flat = FlatRegions.For(mesh, 1.0);
            Assert.Null(flat.RegionOf(0));
            Assert.False(flat.Covers(a, b, c, near, 1.0));
            // (the sheet itself is still a region)
            Vector3d d = new Vector3d(5, 0.3, -4), e = new Vector3d(9, 0.3, -4), f = new Vector3d(7, 0.3, 0);
            Assert.True(flat.Covers(d, e, f, tree.FindNearestTriangle((d + e + f) / 3), 1.0));
        }

        [Fact]
        public void FlatRegions_SliverOnTheBorder_DoesNotCoverPastItsEnd()
        {
            var mesh = new DMesh3();
            var g = new int[7, 7];
            for (int x = 0; x < 7; ++x)
                for (int y = 0; y < 7; ++y)
                    g[x, y] = mesh.AppendVertex(new Vector3d(x - 5, y - 5, 0));
            // (the cell at the sliver first: the region starts next to it)
            mesh.AppendTriangle(g[5, 5], g[6, 5], g[5, 6]);
            mesh.AppendTriangle(g[6, 5], g[6, 6], g[5, 6]);
            for (int x = 0; x < 6; ++x)
                for (int y = 0; y < 6; ++y) {
                    if (x == 5 && y == 5) continue;
                    mesh.AppendTriangle(g[x, y], g[x + 1, y], g[x + 1, y + 1]);
                    mesh.AppendTriangle(g[x, y], g[x + 1, y + 1], g[x, y + 1]);
                }
            // a triangle without area that sticks out of the sheet
            double d = 1.2;         // (with these numbers the cross product rounds to a noise vector along +z)
            int b0 = mesh.AppendVertex(new Vector3d(1 + d, d, 0)), c0 = mesh.AppendVertex(new Vector3d(1 + 3 * d, 3 * d, 0));
            mesh.AppendTriangle(g[6, 5], g[6, 4], b0);
            int sliver = mesh.AppendTriangle(g[6, 5], b0, c0);
            var tree = new DMeshAABBTree3(mesh, true);
            double px = 1 + 3.5 * d, py = 3.5 * d;      // (on the line, past its end)
            Vector3d a = new Vector3d(px - 0.5, py - 0.5, 0), b = new Vector3d(px + 1, py, 0), c = new Vector3d(px - 0.5, py + 0.5, 0);
            Assert.Equal(sliver, tree.FindNearestTriangle((a + b + c) / 3));
            FlatRegions flat = FlatRegions.For(mesh, 1.0);
            Assert.Null(flat.RegionOf(sliver));
            Assert.False(flat.Covers(a, b, c, sliver, 1.0));
        }

        [Fact]
        public void CoveredByFlatRegion_CacheOfAnotherDistance_IsNotUsed()
        {
            DMesh3 mesh = SheetWithSliverFirst();
            var tree = new DMeshAABBTree3(mesh, true);
            var bounds = new TriangleDeviationBounds(mesh);
            Assert.True(bounds.PrepareFlatRegions(1.0));
            Vector3d a = new Vector3d(5, 0.5, -5), b = new Vector3d(7, 0.5, -5), c = new Vector3d(6, 0.5, -3);
            Vector3d centroid = (a + b + c) / 3;
            var empty = new TriangleDeviationBounds.QueryCache(tree, 0.01);
            Assert.True(bounds.CoveredByFlatRegion(tree, a, b, c, 1.0, 10, empty));
            Assert.Equal(-1, bounds.NearestWithin(tree, centroid, empty, out _));
            var filled = new TriangleDeviationBounds.QueryCache(tree, 0.01);
            Assert.Equal(-1, bounds.NearestWithin(tree, centroid, filled, out _));
            Assert.True(bounds.CoveredByFlatRegion(tree, a, b, c, 1.0, 10, filled));
        }

        [Theory]
        [InlineData(1.0, 7e-6)]
        [InlineData(1e6, 5.7)]
        public void CoveringRadius_OfANeedle_IsTheCircumradius(double length, double half)
        {
            double side = Math.Sqrt(length * length + half * half);
            double exact = (length * length + half * half) / (2 * length);
            double radius = TriangleDeviationBounds.covering_radius(side, 2 * half, side);
            Assert.InRange(radius, exact * (1 - 1e-14), exact * (1 + 1e-14));
        }

        // two triangles around the edge 0-1, both ends on a target of their own, made without a constructor (FixedSetID 0)
        static (DMesh3 mesh, MeshConstraints constraints) TwoTargets()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 1, 0),
                new Vector3d(0.5, -1, 0), new Vector3d(-1, 0, 0), new Vector3d(2, 0, 0) })
                m.AppendVertex(p);
            foreach (var t in new[] { (0, 1, 2), (1, 0, 3), (4, 0, 2), (0, 4, 3), (1, 5, 2), (5, 1, 3) })
                m.AppendTriangle(t.Item1, t.Item2, t.Item3);
            var constraints = new MeshConstraints();
            MeshConstraintUtil.FixAllBoundaryEdges(constraints, m);
            constraints.SetOrUpdateVertexConstraint(0, new VertexConstraint {
                Target = new PlaneProjectionTarget { Origin = new Vector3d(0, 0, 0), Normal = Vector3d.AxisX } });
            constraints.SetOrUpdateVertexConstraint(1, new VertexConstraint {
                Target = new PlaneProjectionTarget { Origin = new Vector3d(1, 0, 0), Normal = Vector3d.AxisX } });
            return (m, constraints);
        }

        [Fact]
        public void Collapse_FixedVerticesWithOneSetID_AreStillMerged()
        {
            var (mesh, constraints) = TwoTargets();
            constraints.SetOrUpdateVertexConstraint(0, new VertexConstraint(true, 7));
            constraints.SetOrUpdateVertexConstraint(1, new VertexConstraint(true, 7));
            var remesher = new Remesher(mesh) { EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
            remesher.SetExternalConstraints(constraints);
            remesher.SetTargetEdgeLength(10);
            remesher.BasicRemeshPass();
            Assert.Equal(4, mesh.TriangleCount);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Collapse_VerticesOnDifferentTargets_AreNotMerged(bool reduce)
        {
            var (mesh, constraints) = TwoTargets();
            if (reduce) {
                var reducer = new Reducer(mesh);
                reducer.SetExternalConstraints(constraints);
                reducer.ReduceToTriangleCount(4);
            } else {
                var remesher = new Remesher(mesh) { EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
                remesher.SetExternalConstraints(constraints);
                remesher.SetTargetEdgeLength(10);
                remesher.BasicRemeshPass();
            }
            Assert.True(mesh.IsVertex(0) && mesh.IsVertex(1));
            Assert.Equal(6, mesh.TriangleCount);
        }
    }
}

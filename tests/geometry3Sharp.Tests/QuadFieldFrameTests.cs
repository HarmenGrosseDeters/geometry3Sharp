using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The frames that the quad fields measure with (bug hunt wave R6, #3930): the transport of CrossField along an edge that has no direction
    /// (two vertices at one point, or the edge along the normal), the edge frame of IntegrableFrames, which must not depend on the corner that
    /// a triangle is stored with first, and the outputs and settings of PositionField and MeshTopology around them.
    /// </summary>
    public class QuadFieldFrameTests
    {
        const int N = 4;

        // flat plate of N x N unit cells, vertex (x, y) has the id (N + 1) y + x
        static DMesh3 Plate()
        {
            var m = new DMesh3();
            for (int y = 0; y <= N; ++y)
                for (int x = 0; x <= N; ++x) m.AppendVertex(new Vector3d(x, y, 0));
            for (int y = 0; y < N; ++y)
                for (int x = 0; x < N; ++x) {
                    int a = (N + 1) * y + x, b = a + 1, c = a + N + 1, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        // the plate with the edge (12, 13) split next to vertex 12: the new vertex lies at vertex 12, raised by height
        static DMesh3 PlateWithDoubledVertex(double height)
        {
            DMesh3 m = Plate();
            DMesh3.EdgeSplitInfo info;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(12, 13, out info));
            m.SetVertex(info.vNew, m.GetVertex(12) + new Vector3d(0, 0, height));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(12, info.vNew));
            Assert.Equal(height, m.GetVertex(12).Distance(m.GetVertex(info.vNew)));
            return m;
        }

        static CrossField FieldOf(DMesh3 m)
        {
            var cf = new CrossField(m);
            CrossFieldStatus st = cf.Compute();
            Assert.True(st == CrossFieldStatus.Success, st + " " + cf.Error);
            return cf;
        }

        // the largest angle (degrees, at most 45) between a cross and the direction axis
        static double WorstDeviation(CrossField cf, Vector3d axis)
        {
            double worst = 0;
            foreach (int v in cf.Mesh.VertexIndices()) {
                Vector3d d = cf.VertexDirection(v);
                double a = Math.Atan2(d.Cross(axis).Length, Math.Abs(d.Dot(axis))) * MathUtil.Rad2Deg;
                worst = Math.Max(worst, Math.Min(a, 90 - a));
            }
            return worst;
        }

        // a plate has a field along its sides without energy or singular faces, whatever its triangulation
        [Theory]
        [InlineData(0.0)]            // two vertices at one point: the edge has no direction
        [InlineData(1e-9)]           // the edge runs along the normal: its projection is rounding
        public void CrossField_AnEdgeWithoutADirection_CarriesTheFieldUnchanged(double height)
        {
            DMesh3 m = PlateWithDoubledVertex(height);
            CrossField cf = FieldOf(m);
            Assert.True(WorstDeviation(cf, Vector3d.AxisX) < 1e-5, "off by " + WorstDeviation(cf, Vector3d.AxisX) + " degrees");
            Assert.Empty(cf.SingularFaces);
            Assert.True(cf.Eigenvalue < 1e-12, "energy " + cf.Eigenvalue);
        }

        public static IEnumerable<object[]> Names() { return Similarity.All().Select(s => new object[] { s.Name }); }

        [Theory, MemberData(nameof(Names))]
        public void CrossField_WithAZeroLengthEdge_IsInvariantUnderSimilarities(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 m = PlateWithDoubledVertex(0);
            CrossField a = FieldOf(m), b = FieldOf(Invariance.Transformed(m, sim));
            Assert.Empty(b.SingularFaces);
            foreach (int v in m.VertexIndices()) {
                Vector3d x = a.VertexDirection(v), y = b.VertexDirection(v);
                if (sim.IsExact) Assert.Equal(x, y);
            }
            DMesh3 t = b.Mesh;
            Vector3d side = (t.GetVertex(N) - t.GetVertex(0)).Normalized;
            Assert.True(WorstDeviation(b, side) < 1e-3, name + ": off by " + WorstDeviation(b, side) + " degrees");
        }

        // zero-length edges in a flat patch leave the field without singular faces and the result a plain grid of quads
        [Fact]
        public void QuadRemesher_WithZeroLengthEdges_GivesAPlateOfQuads()
        {
            DMesh3 m = CrossFieldShapes.OpenPatch(16);
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
            Vector3d side = (m.GetVertex(1) - m.GetVertex(0)).Normalized;
            int doubled = 0;
            foreach (int eid in m.EdgeIndices().Where(e => !m.IsBoundaryEdge(e)).Where((e, k) => k % 40 == 0).ToArray()) {
                int a = m.GetEdgeV(eid).a; DMesh3.EdgeSplitInfo info;
                Assert.Equal(MeshResult.Ok, m.SplitEdge(eid, out info));
                m.SetVertex(info.vNew, m.GetVertex(a));
                doubled++;
            }
            Assert.True(doubled >= 10);
            var qr = new QuadRemesher(m) { TargetEdgeLength = m.CachedBounds.Width / 8 };
            Assert.True(qr.Compute() == QuadRemeshStatus.Success, qr.Status + " " + qr.Error);
            Assert.Empty(qr.Positions.Field.SingularFaces);
            Assert.True(WorstDeviation(qr.Positions.Field, side) < 1e-3, "off by " + WorstDeviation(qr.Positions.Field, side) + " degrees");
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(pm.IsManifold);
            Assert.InRange(pm.Faces, 60, 68);
            Assert.InRange(pm.QuadFraction, 0.9, 1.0);
        }

        // ---------------------------------------------------------------- IntegrableFrames

        // an open cylinder with every triangle stored from the given corner on; the diagonals alternate, so the vertex normals are radial
        static DMesh3 Cylinder(int first)
        {
            const int cols = 12, rows = 4;
            var m = new DMesh3();
            for (int i = 0; i < cols; ++i)
                for (int j = 0; j <= rows; ++j) {
                    double a = MathUtil.TwoPI * i / cols;
                    m.AppendVertex(new Vector3d(10 * Math.Cos(a), 10 * Math.Sin(a), 2.5 * j));
                }
            Action<int, int, int> add = (a, b, c) => { var t = new[] { a, b, c }; m.AppendTriangle(t[first], t[(first + 1) % 3], t[(first + 2) % 3]); };
            for (int i = 0; i < cols; ++i)
                for (int j = 0; j < rows; ++j) {
                    int a = i * (rows + 1) + j, b = ((i + 1) % cols) * (rows + 1) + j, c = b + 1, d = a + 1;
                    if (i % 2 == 0) { add(a, b, c); add(a, c, d); } else { add(a, b, d); add(b, c, d); }
                }
            return m;
        }

        // the lattice (circle, axis) closes up on a cylinder: a triangle spans one column, its edges go c, -c, 0 around and sum to 0 along the axis
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void IntegrableFrames_ACylinderHasNoCurl_WhateverCornerATriangleStartsWith(int first)
        {
            DMesh3 m = Cylinder(first);
            var fr = new IntegrableFrames(m, FieldOf(m)) { TargetEdgeLength = 5 };
            Assert.Equal(IntegrableFramesStatus.Success, fr.Compute());
            Assert.Equal(96, fr.TrianglesUsed);
            Assert.True(fr.CurlBefore < 1e-9, "curl " + fr.CurlBefore);
            Assert.Equal(1, fr.MinSpacing, 9);
            Assert.Equal(1, fr.MaxSpacing, 9);
        }

        // the curl belongs to the surface and its field, not to the corner a triangle is stored with first
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void IntegrableFrames_TheCurlOfACurvedSurface_IsTheSameFromEveryCorner(int first)
        {
            DMesh3 m = CrossFieldShapes.TorusMesh(), r = new DMesh3();
            foreach (int v in m.VertexIndices()) Assert.Equal(MeshResult.Ok, r.InsertVertex(v, new NewVertexInfo(m.GetVertex(v))));
            foreach (int t in m.TriangleIndices()) { Index3i tv = m.GetTriangle(t); r.AppendTriangle(tv[first], tv[(first + 1) % 3], tv[(first + 2) % 3]); }
            Assert.Equal(m.TriangleCount, r.TriangleCount);
            Func<DMesh3, IntegrableFrames> solve = x => {
                var fr = new IntegrableFrames(x, FieldOf(x)) { TargetEdgeLength = 0.2, UseRotation = false };
                Assert.Equal(IntegrableFramesStatus.Success, fr.Compute());
                return fr;
            };
            IntegrableFrames a = solve(m), b = solve(r);
            Assert.True(a.CurlBefore > 20);
            Assert.True(Math.Abs(a.CurlBefore - b.CurlBefore) < 1e-6 * a.CurlBefore, a.CurlBefore + " and " + b.CurlBefore);
            Assert.True(Math.Abs(a.CurlAfter - b.CurlAfter) < 1e-6 * a.CurlAfter, a.CurlAfter + " and " + b.CurlAfter);
        }

        // ---------------------------------------------------------------- PositionField, MeshTopology

        [Fact]
        public void PositionField_Orientation_IsDirection0_AlsoWhereTheBoundaryRunsAcrossIt()
        {
            DMesh3 m = Plate();
            CrossField cf = FieldOf(m);
            var pf = new PositionField(m, cf) { TargetEdgeLength = 2 };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            int across = 0;
            foreach (int v in m.VertexIndices()) {
                Vector3d q0 = cf.VertexDirection(v, 0), p = m.GetVertex(v);
                Assert.True(pf.Orientation(v).Dot(q0) > 0.999, "vertex " + v + ": " + pf.Orientation(v) + " for " + q0);
                bool alongX = (p.y == 0 || p.y == N) && p.x > 0 && p.x < N, alongY = (p.x == 0 || p.x == N) && p.y > 0 && p.y < N;
                if ((alongX && Math.Abs(q0.x) < 0.1) || (alongY && Math.Abs(q0.y) < 0.1)) across++;
            }
            Assert.True(across > 0, "the plate needs boundary vertices whose direction 0 is across the boundary");
        }

        [Fact]
        public void PositionField_HasPosition_IsFalseAfterARefusal_AndTrueAgainAfterASuccess()
        {
            DMesh3 m = Plate();
            var pf = new PositionField(m, FieldOf(m)) { TargetEdgeLength = 2 };
            Assert.False(pf.HasPosition(0));
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.All(m.VertexIndices(), v => Assert.True(pf.HasPosition(v)));
            Assert.False(pf.HasPosition(-1)); Assert.False(pf.HasPosition(m.MaxVertexID));
            pf.SpacingFactors = new double[3];
            Assert.Equal(PositionFieldStatus.InvalidInput, pf.Compute());
            Assert.All(m.VertexIndices(), v => Assert.False(pf.HasPosition(v)));
            pf.SpacingFactors = null;
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.HasPosition(0));
        }

        [Theory]
        [InlineData(180.0, true)]
        [InlineData(180.0000001, false)]
        [InlineData(360.0, false)]
        [InlineData(double.PositiveInfinity, false)]
        [InlineData(double.NaN, false)]
        public void PositionField_CornerAngle_IsRefusedAbove180Degrees(double angle, bool accepted)
        {
            DMesh3 m = Plate();
            var pf = new PositionField(m, FieldOf(m)) { TargetEdgeLength = 2, CornerAngleDegrees = angle };
            Assert.Equal(accepted ? PositionFieldStatus.Success : PositionFieldStatus.InvalidInput, pf.Compute());
            if (accepted) Assert.All(m.VertexIndices(), v => Assert.NotEqual(2, pf.L0.Kind[pf.ToCompact[v]]));
            else Assert.Contains("CornerAngleDegrees", pf.Error);
        }

        [Theory]
        [InlineData(30.0, true)]
        [InlineData(180.0, false)]
        [InlineData(300.0, false)]
        [InlineData(360.0, false)]
        public void CreaseAngleAbove180Degrees_FindsNoCrease(double angle, bool creases)
        {
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 4, NoSharedVertices = false };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            var topo = new MeshTopology(m) { CreaseAngle = angle };
            topo.Compute();
            Assert.Equal(creases, topo.CreaseEdges.Count > 0);

            // the corner angle: the creases stay constrained, the 8 box corners are pinned as junctions and nothing else
            var cons = new MeshConstraints();
            MeshConstraintUtil.PreserveBoundaryAndFeatures(cons, m, angle, 300);
            Assert.Equal(creases, cons.HasConstraints);
        }

        [Fact]
        public void PreserveBoundaryAndFeatures_CornerAngleAbove180Degrees_PinsNoCorner()
        {
            DMesh3 m = Plate();
            Func<double, int> pinned = angle => {
                var cons = new MeshConstraints();
                MeshConstraintUtil.PreserveBoundaryAndFeatures(cons, m, 30, angle);
                return m.VertexIndices().Count(v => cons.GetVertexConstraint(v).Fixed);
            };
            Assert.Equal(4, pinned(30));
            Assert.Equal(0, pinned(180));
            Assert.Equal(0, pinned(300));
        }
    }
}

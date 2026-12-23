// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> (#2363) The counter of the corners cut back by tighter edge planes: set where the vertex would have lost its corner, reset by the next run, zero on inputs whose corners stay inside the box. </summary>
    public class MeshMiteredOffsetTests_CutBackCorners
    {
        // the first shape of MeshMiteredOffsetExposedVertexTests: dihedral angles 11.7, 4.5, 0.3 and 7.5 degrees at vertex 0
        static DMesh3 ExposedVertex()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(0.25, -4.57, 0.92), new Vector3d(0.03, 3.19, -0.62), new Vector3d(-0.02, 4.11, -0.81), new Vector3d(-0.28, 3.1, -0.66), new Vector3d(0.27, -0.31, -1.59) })
                m.AppendVertex(v);
            for (int k = 0; k < 4; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % 4);
                m.AppendTriangle(5, 1 + (k + 1) % 4, 1 + k);
            }
            return m;
        }

        [Fact]
        public void CounterNamesTheCutBackCorners()
        {
            var op = new MeshMiteredOffset { Mesh = ExposedVertex(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.CutBackCornerCount >= 1);

            DMesh3 exposed = op.Mesh;
            op.Mesh = null;
            Assert.False(op.Compute());
            Assert.Equal(0, op.CutBackCornerCount);

            op.Mesh = exposed;
            Assert.True(op.Compute(), op.Error);
            var box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered };
            op.Mesh = box.Generate().MakeDMesh();
            if (Invariance.Volume(op.Mesh) < 0) op.Mesh.ReverseOrientation();
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.CutBackCornerCount);
        }

        // A folded star (an invalid input, refused as inside-out) whose corner has no bound between its edges: it is rejected, not kept as cut by the clipping box.
        [Fact]
        public void UnboundedCornerIsRejected()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(-0.04, -1.16, -0.02), new Vector3d(0.742, -1.18, -0.1), new Vector3d(1.224, 2.25, -0.08), new Vector3d(1.367, 2.27, -0.08), new Vector3d(-0.017, 1.54, 0.02), new Vector3d(-1.021, 0.16, -2) })
                m.AppendVertex(v);
            for (int k = 0; k < 5; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % 5);
                m.AppendTriangle(6, 1 + (k + 1) % 5, 1 + k);
            }
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.181, NoBladeJoinsForTests = true };
            Assert.False(op.Compute());
            Assert.Equal(0, op.CutBackCornerCount);

            // (#2062) two of its edges are blades: with the joins there the corner is cut at the miter limit, and the refusal is the same
            op.NoBladeJoinsForTests = false;
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, op.Status);
            Assert.Equal(0, op.RunsWithoutBladeJoins);
        }

        // DoubleSided: an open star whose vertex lies next to a narrow flat strip, so that no plane of its umbrella bounds the corner. The rim behind the strip (0.0057 away) ends it flush, the natural
        // miter alone would let it stand out past the sheet by nearly d (#2363; before, the corner was left out).
        [Fact]
        public void DoubleSided_UnboundedCornerNextToTheRimEndsFlush()
        {
            var m = new DMesh3();
            foreach (var v in new[] { Vector3d.Zero, new Vector3d(0.502476, 0, 0), new Vector3d(0.755228, 0.904594, -0.154712), new Vector3d(-0.761632, 1.086087, -0.185753), new Vector3d(-1.921363, -0.000277, 0), new Vector3d(-0.314366, -0.005684, 0) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 1), new Index3i(1, 4, 5) })
                m.AppendTriangle(t);
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02708, MiterLimit = 1.2 };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.CutBackCornerCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            foreach (int v in op.Result.VertexIndices()) {
                Vector3d p = op.Result.GetVertex(v);
                if (p.Length < 6 * op.Distance) Assert.True(p.y > -0.0058 - 0.2 * op.Distance, "a vertex " + -p.y / op.Distance + " d beyond the ridge");
            }
        }

        // The cutting plane of a tip is the offset plane of the face across the edge opposite to the vertex: it holds the points of that face moved out by d. No plane where the vertex lies
        // outside that face (a valley), on a boundary edge, or for a face without a normal. An end-to-end test cannot see a plane that lies too close, the ridge wedges cover the same region.
        [Theory]
        [InlineData(+1.0)]
        [InlineData(-1.0)]
        public void RidgePlaneAcross_IsTheOffsetPlaneOfTheOtherFace(double side)
        {
            const double d = 0.25;
            // the triangle (0, 1, 2) in z = 0 and the face (1, 3, 2) across its edge, bent down by 0.7 (a ridge from above); from below the same face bent up is the ridge
            var verts = new[] { new Vector3d(1, 2, 3), new Vector3d(1.5, 1, 3), new Vector3d(1.5, 3.5, 3), new Vector3d(2, 2, 3 - 0.7 * side) };
            var tris = new[] { new Index3i(0, 1, 2), new Index3i(1, 3, 2) };
            var normals = new Vector3d[2];
            var inc = new Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>>();
            for (int t = 0; t < 2; ++t) {
                Index3i f = tris[t];
                normals[t] = MathUtil.Normal(verts[f.a], verts[f.b], verts[f.c]);
                MeshMiteredOffset.add_edge_inc(inc, f.a, f.b, f.c, t);
                MeshMiteredOffset.add_edge_inc(inc, f.b, f.c, f.a, t);
                MeshMiteredOffset.add_edge_inc(inc, f.c, f.a, f.b, t);
            }

            foreach (Index3i f in new[] { new Index3i(0, 1, 2), new Index3i(2, 0, 1), new Index3i(1, 2, 0) }) {
                Assert.True(MeshMiteredOffset.ridge_plane_across(0, f, 0, inc, verts, normals, side, d, out Vector3d n, out double rhs));
                foreach (int w in new[] { 1, 2, 3 }) {
                    Vector3d onOffset = verts[w] + side * d * normals[1];
                    Assert.Equal(rhs, n.Dot((onOffset - verts[0]) / d), 1e-12);
                }
                Assert.True(rhs > 1.5);
            }

            Assert.False(MeshMiteredOffset.ridge_plane_across(0, tris[0], 0, inc, verts, normals, -side, d, out _, out _));   // a valley from the other side
            // from the other side it is a valley: there the wall plane, the same offset plane (that side sees it as the far one), and none from this side
            Assert.True(MeshMiteredOffset.wall_plane_across(0, tris[0], 0, inc, verts, normals, -side, d, out Vector3d far, out double farRhs));
            foreach (int w in new[] { 1, 2, 3 })
                Assert.Equal(farRhs, far.Dot((verts[w] + side * d * normals[1] - verts[0]) / d), 1e-12);
            Assert.False(MeshMiteredOffset.wall_plane_across(0, tris[0], 0, inc, verts, normals, side, d, out _, out _));
            Assert.False(MeshMiteredOffset.ridge_plane_across(3, tris[1], 1, inc, verts, new[] { Vector3d.Zero, normals[1] }, side, d, out _, out _));
            MeshMiteredOffset.add_edge_inc(inc, 1, 2, 3, 1);   // a third face at the edge
            Assert.False(MeshMiteredOffset.ridge_plane_across(0, tris[0], 0, inc, verts, normals, side, d, out _, out _));
            inc.Clear();
            MeshMiteredOffset.add_edge_inc(inc, 1, 2, 0, 0);   // a boundary edge
            Assert.False(MeshMiteredOffset.ridge_plane_across(0, tris[0], 0, inc, verts, normals, side, d, out _, out _));
        }

        // The rim plane across: upright on the face, through the boundary edge opposite to the vertex, away from the vertex. None for an inner edge, and none where the sheet goes on beyond it
        // (a reflex rim): the plane would cut into the offset of that part.
        [Theory]
        [InlineData(+1.0)]
        [InlineData(-1.0)]
        public void RimPlaneAcross_IsFlushWithTheRim(double side)
        {
            const double d = 0.25;
            var verts = new[] { new Vector3d(1, 2, 3), new Vector3d(1.5, 1, 3), new Vector3d(1.75, 3.5, 3), new Vector3d(1.2, 3.9, 3), new Vector3d(1.9, 3.9, 3) };
            var normal = new Vector3d(0, 0, side);
            var tris = new List<Index3i> { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 2, 4) };
            var inc = new Dictionary<long, List<MeshMiteredOffset.HalfEdgeInc>>();
            MeshMiteredOffset.add_edge_inc(inc, 1, 2, 0, 0);
            foreach (Index3i f in new[] { new Index3i(0, 1, 2), new Index3i(2, 0, 1), new Index3i(1, 2, 0) }) {
                Assert.True(MeshMiteredOffset.rim_plane_across(0, f, new List<int> { 0, 1 }, tris, inc, verts, normal, d, out Vector3d n, out double rhs, out bool inside));
                Assert.False(inside);
                Assert.Equal(1.0, n.Length, 1e-12);
                Assert.Equal(0.0, n.Dot(normal), 1e-12);
                Assert.Equal(rhs, n.Dot((verts[1] - verts[0]) / d), 1e-12);
                Assert.Equal(rhs, n.Dot((verts[2] - verts[0]) / d), 1e-12);
                Assert.True(rhs > 1);
            }
            Assert.False(MeshMiteredOffset.rim_plane_across(0, tris[0], new List<int> { 0, 2 }, tris, inc, verts, normal, d, out _, out _, out bool reflex));   // vertex 4 lies beyond the rim edge
            Assert.True(reflex);
            Assert.False(MeshMiteredOffset.rim_plane_across(0, tris[0], new List<int> { 0, 1 }, tris, inc, verts, Vector3d.Zero, d, out _, out _, out _));
            MeshMiteredOffset.add_edge_inc(inc, 2, 1, 4, 1);   // an inner edge
            Assert.False(MeshMiteredOffset.rim_plane_across(0, tris[0], new List<int> { 0, 1 }, tris, inc, verts, normal, d, out _, out _, out reflex));
            Assert.False(reflex);
        }

        // The natural miter: 1 / cos of the smallest cone around the normals, whatever their order.
        [Fact]
        public void NaturalMiter_KnownCorners()
        {
            Vector3d x = Vector3d.AxisX, y = Vector3d.AxisY, z = Vector3d.AxisZ;
            Assert.Equal(1.0, MeshMiteredOffset.natural_miter(new List<Vector3d> { z, z, z }), 1e-12);
            Assert.Equal(System.Math.Sqrt(3), MeshMiteredOffset.natural_miter(new List<Vector3d> { x, y, z }), 1e-12);
            // a right-angled edge with a third normal nearly on the same great circle: the three planes meet far out, the miter stays that of the edge
            var third = new Vector3d(1, 1, 1e-3).Normalized;
            foreach (var n in new[] { new[] { x, y, third }, new[] { third, x, y }, new[] { x, third, y } })
                Assert.Equal(System.Math.Sqrt(2), MeshMiteredOffset.natural_miter(new List<Vector3d>(n)), 1e-9);
            // no open half space holds the normals
            Assert.Equal(1.0, MeshMiteredOffset.natural_miter(new List<Vector3d> { x, y, z, -(x + y + z).Normalized }), 0.0);
        }

        // Against the direct search over all pairs and triples: the smallest cone is held by a pair or a triple; every order gives the same value.
        [Fact]
        public void NaturalMiter_MatchesTheDirectSearch()
        {
            var r = new System.Random(2363);
            for (int trial = 0; trial < 300; ++trial) {
                int count = 3 + r.Next(6);
                double spread = trial % 3 == 0 ? 0.05 : 0.9;
                var n = new List<Vector3d>();
                for (int i = 0; i < count; ++i)
                    n.Add(new Vector3d(spread * (2 * r.NextDouble() - 1), spread * (2 * r.NextDouble() - 1), 1).Normalized);
                double best = double.MaxValue;
                void tryAxis(Vector3d a)
                {
                    if (a.Length < 1e-14) return;
                    a.Normalize();
                    foreach (int sign in new[] { 1, -1 }) {
                        double cos = 1;
                        foreach (Vector3d w in n) cos = System.Math.Min(cos, sign * a.Dot(w));
                        if (cos > 0) best = System.Math.Min(best, 1 / cos);
                    }
                }
                for (int i = 0; i < count; ++i)
                    for (int j = i + 1; j < count; ++j) {
                        tryAxis(n[i] + n[j]);
                        for (int k = j + 1; k < count; ++k)
                            tryAxis((n[j] - n[i]).Cross(n[k] - n[i]));
                    }
                for (int order = 0; order < 4; ++order) {
                    Assert.Equal(best, MeshMiteredOffset.natural_miter(n), 1e-9 * best);
                    n.Reverse(0, 1 + r.Next(count));
                }
            }
        }
    }
}

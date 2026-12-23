using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3366: FillHoles returned true with a cap that crosses the mesh or another cap
    public class PlaneCutBadCapTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (inward)
                mesh.ReverseOrientation();
            return mesh;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var mesh = new DMesh3();
            foreach (DMesh3 part in parts)
                MeshEditor.Append(mesh, part);
            return mesh;
        }

        static bool Fill(DMesh3 mesh, Vector3d origin, Vector3d normal, out MeshPlaneCut cut)
        {
            cut = new MeshPlaneCut(mesh, origin, normal);
            Assert.True(cut.Cut());
            Assert.False(cut.CutLoopsFailed);
            return cut.FillHoles();
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CapsOfNestedShellsThatFaceTheSameWay_AreReported(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double up in new[] { 1.0, -1.0 }) {
                DMesh3 mesh = Invariance.Transformed(Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2)), s);
                Assert.False(Fill(mesh, s.Apply(new Vector3d(0, 0, 1.4)), up * s.ApplyDirection(Vector3d.AxisZ), out MeshPlaneCut cut));
                Assert.True(cut.CapNotClean);
                // the caps are there, only reported
                Assert.True(mesh.IsClosed());
                Assert.All(cut.LoopFillTriangles, t => Assert.NotEmpty(t));
                // (at UTM coordinates the caps are a rounding apart, and the triangles do not cross)
                if (s.IsExact)
                    Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(mesh));
            }
        }

        [Fact]
        public void CapsOnEachOther_AreReported_WhereverThePlaneOriginIs()
        {
            // the origin (0, 0, z) far from a part at UTM coordinates, and origins far away in the plane
            DMesh3 nested = Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2));
            foreach (double far in new[] { 0, 1e6, 1e7, 1e9 }) {
                Assert.False(Fill(new DMesh3(nested), new Vector3d(far, 0, 1.4), Vector3d.AxisZ, out MeshPlaneCut cut));
                Assert.True(cut.CapNotClean);
            }
            var random = new Random(5);
            for (int i = 0; i < 40; ++i) {
                var at = new Vector3d(5e5 + 2e5 * random.NextDouble(), 5.7e6 + 1e5 * random.NextDouble(), 200 * random.NextDouble());
                Vector3d normal = new Vector3d(0.3 * random.NextDouble(), 0.3 * random.NextDouble(), 1).Normalized;
                var mesh = new DMesh3(nested);
                MeshTransforms.Translate(mesh, at);
                double z = (at + new Vector3d(1.5, 1.5, 1.4)).Dot(normal) / normal.z;
                Assert.False(Fill(mesh, new Vector3d(0, 0, z), normal, out MeshPlaneCut cut), "offset " + i);
                Assert.True(cut.CapNotClean);
            }
        }

        [Fact]
        public void HollowWithACornerInThePlane_IsNotReported()
        {
            // the hollow touches the cap at one point
            DMesh3 tetrahedron = new DMesh3();
            foreach (var v in new[] { new Vector3d(1.52, 1.33, 1.5), new Vector3d(1, 1, 1), new Vector3d(2, 1, 1), new Vector3d(1.5, 2, 1) })
                tetrahedron.AppendVertex(v);
            tetrahedron.AppendTriangle(0, 1, 2);
            tetrahedron.AppendTriangle(0, 2, 3);
            tetrahedron.AppendTriangle(0, 3, 1);
            tetrahedron.AppendTriangle(1, 3, 2);
            if (MeshMeasurements.VolumeArea(tetrahedron, tetrahedron.TriangleIndices(), tetrahedron.GetVertex).x > 0)
                tetrahedron.ReverseOrientation();
            DMesh3 mesh = Join(Box(0, 0, 0, 3, 3, 3), tetrahedron);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            Assert.True(Fill(mesh, new Vector3d(0, 0, 1.5), Vector3d.AxisZ, out MeshPlaneCut cut));
            Assert.False(cut.CapNotClean);

            mesh = Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2, inward: true));
            Assert.True(Fill(mesh, new Vector3d(2, 2, 2), new Vector3d(1, 1, 1).Normalized, out cut));
            Assert.False(cut.CapNotClean);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CapsOfTwoBoxes_AreReportedExactlyWhereTheyOverlap(string frame)
        {
            // every kind of position of two intervals in x, some in y: apart, side by side, partly over each other, nested, equal
            Similarity s = Similarity.ByName(frame);
            int overlaps = 0, others = 0;
            foreach (int x0 in new[] { -2, -1, 0, 1, 3, 4 }) {
                foreach (int width in new[] { 1, 2, 5 }) {
                    foreach (int y0 in new[] { -1, 0, 1, 4 }) {
                        DMesh3 a = Box(0, 0, 0, 4, 4, 2), b = Box(x0, y0, -1, x0 + width, y0 + 1, 2);
                        bool overlap = x0 < 4 && x0 + width > 0 && y0 < 4 && y0 + 1 > 0;
                        foreach (bool tilted in new[] { false, true }) {
                            Vector3d normal = tilted ? new Vector3d(0.01, 0.02, 1).Normalized : Vector3d.AxisZ;
                            DMesh3 mesh = Invariance.Transformed(Join(a, b), s);
                            bool ok = Fill(mesh, s.Apply(new Vector3d(0, 0, 1)), s.ApplyDirection(normal), out MeshPlaneCut cut);
                            Assert.True(ok == !overlap, $"x {x0} width {width} y {y0} tilted {tilted}: {ok}");
                            Assert.Equal(overlap, cut.CapNotClean);
                        }
                        if (overlap) ++overlaps; else ++others;
                    }
                }
            }
            Assert.True(overlaps > 15 && others > 15);
        }

        [Fact]
        public void SmallTurnedParts_FarFromTheOrigin_AreReportedOnlyWhereTheyOverlap()
        {
            // parts of 0.4 mm to 40 mm at map coordinates in m: corners are rounded by up to 1e-9 m, so boxes side by side lie a little in each other
            var toMap = new Vector3d(632000.123, 5712000.456, 312.7);
            foreach (double size in new[] { 1e-4, 1e-3, 1e-2 }) {
                for (int turn = 0; turn < 12; ++turn) {
                    var frame = new Quaterniond(new Vector3d(1, 2, 3 + turn).Normalized, 37 + 29 * turn);
                    foreach (double x0 in new[] { 4, 3.9 }) {
                        DMesh3 mesh = Join(Box(0, 0, 0, 4, 4, 2), Box(x0, 1, -1, 6, 3, 2));
                        Vector3d Map(Vector3d p) => frame * (size * p) + toMap;
                        foreach (int vid in mesh.VertexIndices())
                            mesh.SetVertex(vid, Map(mesh.GetVertex(vid)));
                        bool ok = Fill(mesh, Map(new Vector3d(0, 0, 1)), frame * Vector3d.AxisZ, out MeshPlaneCut cut);
                        Assert.True(cut.CapNotClean == (x0 < 4) && ok == (x0 == 4), $"size {size} turn {turn} x {x0}: {ok}");
                    }
                }
            }
        }

        // a closed prism over a regular polygon, z 0 to 2
        static DMesh3 Prism(int n)
        {
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), 2 * k));
            int bottom = m.AppendVertex(Vector3d.Zero), top = m.AppendVertex(new Vector3d(0, 0, 2));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
                m.AppendTriangle(bottom, j, i);
                m.AppendTriangle(top, n + i, n + j);
            }
            return m;
        }

        [Fact]
        public void PartStoredTwice_IsFoundWithoutListingAllPairs()
        {
            // the two fans of 1,500 triangles cross in about n^2 pairs; the check stops at the first one
            const int n = 1500;
            DMesh3 mesh = Join(Prism(n), Prism(n));
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 1), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.False(cut.FillHoles());
            Assert.True(cut.CapNotClean);
            Assert.True(gs.MeshRepairMetrics.LastJoinWork < n * n / 10, $"{gs.MeshRepairMetrics.LastJoinWork} pairs");
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        public void OverlappingCaps_AreReported_WithABadCornerElsewhere(double bad)
        {
            foreach (double x0 in new[] { 1.0, 3.0 }) {
                DMesh3 far = Box(20, 0, -2, 21, 1, -1);
                far.SetVertex(0, new Vector3d(bad, 0, -2));
                DMesh3 mesh = Join(Box(0, 0, 0, 3, 3, 2), Box(x0, 1, -1, 5, 2, 2), far);
                bool ok = Fill(mesh, new Vector3d(0, 0, 1), Vector3d.AxisZ, out MeshPlaneCut cut);
                Assert.Equal(x0 == 1, cut.CapNotClean);
                Assert.Equal(x0 == 3, ok);
            }
        }

        [Fact]
        public void SmallOverlap_IsReported()
        {
            foreach (double depth in new[] { 1e-2, 1e-3, 1e-4 }) {
                DMesh3 mesh = Join(Box(0, 0, 0, 3, 3, 2), Box(3 - depth, 3 - depth, -1, 5, 5, 2));
                Assert.False(Fill(mesh, new Vector3d(0, 0, 1), Vector3d.AxisZ, out MeshPlaneCut cut));
                Assert.True(cut.CapNotClean);
            }
        }

        [Fact]
        public void PartThatIsNotCut_AndCrossesTheCap_IsReported()
        {
            DMesh3 cutPart = Box(0, 0, 0, 2, 2, 2), blade = Box(0.9, 0.9, 0.5, 1.2, 1.2, 1.5), apart = Box(5, 0, 0, 6, 1, 2);
            foreach (DMesh3 other in new[] { blade, apart }) {
                DMesh3 mesh = Join(cutPart, other);
                var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 1), Vector3d.AxisZ) { CutFaceSet = new MeshFaceSelection(mesh) };
                cut.CutFaceSet.Select(Enumerable.Range(0, cutPart.TriangleCount));
                Assert.True(cut.Cut());
                Assert.Equal(other == apart, cut.FillHoles());
                Assert.Equal(other == blade, cut.CapNotClean);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void RightCaps_AreNotReported(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var solids = new Dictionary<string, DMesh3>() {
                { "box", Box(0, 0, 0, 3, 3, 3) },
                { "hollow", Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2, inward: true)) },
                { "solid in a hollow", Join(Box(0, 0, 0, 5, 5, 5), Box(1, 1, 1, 4, 4, 4, inward: true), Box(2, 1.2, 1.2, 3, 2.8, 2.8)) },
                { "two parts", Join(Box(0, 0, 0, 1, 1, 3), Box(2, 0, 0, 3, 1, 3)) }
            };
            foreach (var solid in solids) {
                foreach (Vector3d normal in new[] { Vector3d.AxisZ, -Vector3d.AxisZ, new Vector3d(1, 2, 3).Normalized }) {
                    DMesh3 mesh = Invariance.Transformed(solid.Value, s);
                    Assert.True(Fill(mesh, s.Apply(new Vector3d(1.5, 1.5, 1.4)), s.ApplyDirection(normal), out MeshPlaneCut cut), solid.Key);
                    Assert.False(cut.CapNotClean);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void PartsThatOnlyTouch_AreNotReported(string frame)
        {
            // side by side, of equal and of different size, and in a corner: the caps touch along an edge without sharing vertices
            Similarity s = Similarity.ByName(frame);
            DMesh3[] others = { Box(1, 0, 0, 2, 1, 2), Box(1, 0.2, 0, 1.3, 0.7, 2), Box(1, -1, 0, 4, 3, 2), Box(1, 1, 0, 2, 2, 2) };
            foreach (DMesh3 other in others) {
                foreach (Vector3d normal in new[] { Vector3d.AxisZ, new Vector3d(0.1, 0.2, 1).Normalized }) {
                    DMesh3 mesh = Invariance.Transformed(Join(Box(0, 0, 0, 1, 1, 2), other), s);
                    Assert.True(Fill(mesh, s.Apply(new Vector3d(0, 0, 0.7)), s.ApplyDirection(normal), out MeshPlaneCut cut));
                    Assert.False(cut.CapNotClean);
                }
            }
        }

        [Fact]
        public void DefectAwayFromTheCap_IsNotReported()
        {
            // two boxes that cross below the plane; the plane meets the first alone
            DMesh3 mesh = Join(Box(0, 0, 0, 2, 2, 4), Box(1, 1, 0, 3, 3, 1));
            Assert.True(Fill(mesh, new Vector3d(0, 0, 2), Vector3d.AxisZ, out MeshPlaneCut cut));
            Assert.False(cut.CapNotClean);
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(mesh));
        }

        [Fact]
        public void DegenerateCap_IsReported()
        {
            // a needle of width 1e-7 beside a box of size 1: its cap is below the degenerate area
            DMesh3 mesh = Join(Box(0, 0, 0, 1, 1, 1), Box(2, 0, 0, 2 + 1e-7, 1e-7, 1));
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 0.5), Vector3d.AxisZ) { CollapseDegenerateEdgesOnCut = false };
            Assert.True(cut.Cut());
            Assert.False(cut.FillHoles());
            Assert.True(cut.CapNotClean);
        }

        [Fact]
        public void SecondCutOnOneInstance_IsCheckedAnew()
        {
            var cut = new MeshPlaneCut(Join(Box(1, 1, 1, 2, 2, 2), Box(0, 0, 0, 3, 3, 3)), new Vector3d(0, 0, 1.4), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.False(cut.FillHoles());
            // below the inner shell: one loop
            cut.Mesh = Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2));
            cut.PlaneOrigin = new Vector3d(0, 0, 0.5);
            Assert.True(cut.Cut());
            Assert.True(cut.FillHoles());
            Assert.False(cut.CapNotClean);
        }
    }
}

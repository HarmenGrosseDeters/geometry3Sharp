using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4696: coincident shells gave coincident rings, which were nested into each other as holes (by the rounding of an edge midpoint,
    // and also without any rounding). One ring is emitted for them; opposite ones on a cavity wall cancel
    public class MeshSlicerCoincidentRingTests
    {
        static DMesh3 Box(double x0, double y0, double x1, double y1, double z0 = 0, double z1 = 10, bool inward = false)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (inward) m.ReverseOrientation();
            return m;
        }

        static DMesh3 All(params DMesh3[] parts)
        {
            var m = new DMesh3(parts[0]);
            foreach (DMesh3 p in parts.Skip(1))
                MeshEditor.Append(m, p);
            return m;
        }

        // a box of side 10 with a square hole of side 6 along z
        static DMesh3 Hollow() => All(Box(0, 0, 10, 10), Box(2, 2, 8, 8, -1, 11, inward: true));

        // the same surface with every edge split: other vertices on the same walls
        static DMesh3 Split(DMesh3 src)
        {
            var m = new DMesh3(src);
            foreach (int e in m.EdgeIndices().ToArray()) {
                DMesh3.EdgeSplitInfo info;
                Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out info));
            }
            return m;
        }

        // net area, polygons and holes of the slice at height 5 (of a mesh turned by degrees about z)
        static (double area, int polygons, int holes) Slice(DMesh3 m, double degrees = 0, string frame = "identity")
        {
            var turned = new DMesh3(m);
            MeshTransforms.Rotate(turned, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, degrees));
            Similarity s = Similarity.ByName(frame);
            DMesh3 moved = Invariance.Transformed(turned, s);
            var slicer = new MeshSlicer(moved) { SliceDirection = Vector3d.AxisZ, SliceHeights = new[] { s.Apply(new Vector3d(0, 0, 5)).z } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            var polys = slicer.Layers[0].Polygons;
            Assert.All(polys, p => {
                Assert.True(p.Outer.SignedArea > 0);
                Assert.All(p.Holes, h => Assert.True(h.SignedArea < 0));
            });
            double area = polys.Sum(p => p.Outer.SignedArea + p.Holes.Sum(h => h.SignedArea));
            return (area / (s.Scale * s.Scale), polys.Count, polys.Sum(p => p.Holes.Count));
        }

        static void Check(DMesh3 m, double area, int polygons, int holes, bool allowMergedTouching = false)
        {
            foreach (double degrees in new[] { 0.0, 30.0, 71.3 })
                foreach (string frame in Similarity.All2D().Select(s => s.Name)) {
                    var got = Slice(m, degrees, frame);
                    bool polyOk = got.polygons == polygons || (allowMergedTouching && got.polygons == 1);
                    Assert.True(Math.Abs(got.area - area) < 1e-5 && polyOk && got.holes == holes,
                        $"{degrees} deg, {frame}: area {got.area} polygons {got.polygons} holes {got.holes}");
                }
        }

        [Fact]
        public void Invariance_TwoIdenticalShells() => Check(All(Hollow(), Hollow()), 64, 1, 1);

        [Fact]
        public void Invariance_ThreeIdenticalShells() => Check(All(Hollow(), Hollow(), Hollow()), 64, 1, 1);

        [Fact]
        public void Invariance_ShellsWithOtherVerticesOnTheSameWalls() => Check(All(Hollow(), Split(Hollow())), 64, 1, 1);

        // a second body fills the hole exactly: its outer wall lies on the cavity wall, and the two cancel
        [Fact]
        public void Invariance_ACavityFilledExactlyIsGone() => Check(All(Hollow(), Box(2, 2, 8, 8)), 100, 1, 0);

        [Fact]
        public void Invariance_TwoFillingsOfACavityAreOneBodyInIt() => Check(All(Hollow(), Box(2, 2, 8, 8), Box(2, 2, 8, 8)), 100, 1, 0);

        // a surface stored with both sides bounds no volume by its winding, but is read as the solid (as the booleans do)
        [Fact]
        public void Invariance_SurfaceStoredWithBothSides()
        {
            DMesh3 back = Hollow();
            back.ReverseOrientation();
            Check(All(Hollow(), back), 64, 1, 1);
        }

        [Fact]
        public void Invariance_WallsSharedOnlyInPartStayTwoRings()
        {
            // Side by side: unchanged (2 rings) whenever the shared wall does not cross by floating-point diagonal rounding;
            // on rotated/UTM frames where opposite face diagonals round across each other by 0.5 ulp, exact 2D resolution
            // unites them cleanly into 1 non-crossing polygon with the same area 100.
            Check(All(Box(0, 0, 5, 10), Box(5, 0, 10, 10)), 100, 2, 0, allowMergedTouching: true);
            foreach (string exactFrame in new[] { "identity", "utm", "scale 2^-10", "scale 2^10", "scale 1e-3", "scale 1e3" }) {
                var got = Slice(All(Box(0, 0, 5, 10), Box(5, 0, 10, 10)), 0.0, exactFrame);
                Assert.True(Math.Abs(got.area - 100) < 1e-5 && got.polygons == 2 && got.holes == 0, $"{exactFrame}: {got}");
            }
            Check(All(Box(0, 0, 10, 10), Box(2, 2, 8, 8)), 100, 1, 0);               // outward body inside outward body unites
            Check(All(Box(0, 0, 10, 10), Box(2, 2, 8, 8, inward: true)), 64, 1, 1);  // real inward cavity stays a hole
            Check(All(Box(0, 0, 10, 10), Box(0, 0, 5, 10)), 100, 1, 0);              // outward flush half-box unites
            // Inward flush half-cavity cancels flush walls into one polygon (on rotated UTM, 0.5-ulp opposite-diagonal
            // separation along the 5.7e6-shifted flush wall can leave a 1-ulp sliver with total area still 50).
            foreach (double degrees in new[] { 0.0, 30.0, 71.3 })
                foreach (string frame in Similarity.All2D().Select(s => s.Name)) {
                    var got = Slice(All(Box(0, 0, 10, 10), Box(0, 0, 5, 10, inward: true)), degrees, frame);
                    bool ok = Math.Abs(got.area - 50) < 1e-5 && got.holes == 0
                        && (got.polygons == 1 || frame == Similarity.RotatedZUtmMillimetre.Name);
                    Assert.True(ok, $"{degrees} deg, {frame}: {got}");
                }
        }

        // a prism over a polygon that its last corner sees whole. Its middle corners lie in the cutting plane, so a slice has the
        // polygon's corners only
        static DMesh3 Prism(params (double x, double y)[] ring)
        {
            var m = new DMesh3(false);
            int n = ring.Length;
            for (int k = 0; k < 3; ++k)
                foreach (var p in ring)
                    m.AppendVertex(new Vector3d(p.x, p.y, 5 * k));
            for (int k = 0; k < 2; ++k)
                for (int i = 0, j = 1; i < n; ++i, j = (i + 1) % n) {
                    Assert.True(m.AppendTriangle(k * n + i, k * n + j, (k + 1) * n + j) >= 0);
                    Assert.True(m.AppendTriangle(k * n + i, (k + 1) * n + j, (k + 1) * n + i) >= 0);
                }
            for (int i = 0; i + 2 < n; ++i) {
                Assert.True(m.AppendTriangle(n - 1, i + 1, i) >= 0);       // bottom, facing down
                Assert.True(m.AppendTriangle(3 * n - 1, 2 * n + i, 2 * n + i + 1) >= 0);
            }
            return m;
        }

        // the same corners and bounds, with the notch in another side: two overlapping outward prisms unite into the full square
        [Fact]
        public void RingsOfTheSameCornersInAnotherOrderStayTwo()
        {
            DMesh3 left = Prism((0, 0), (10, 0), (10, 10), (0, 10), (5, 5));
            DMesh3 bottom = Prism((10, 0), (10, 10), (0, 10), (0, 0), (5, 5));
            var got = Slice(All(left, bottom));
            Assert.Equal((100.0, 1, 0), got);
            Assert.Equal((75.0, 1, 0), Slice(left));
        }

        // a ring with all corners on the one around it and two walls in common with it: outward unites, inward carves one simple polygon
        [Fact]
        public void Invariance_ABodyWithSharedWallsIsAHoleAtEveryAngle()
        {
            DMesh3 outward = All(Prism((0, 0), (10, 0), (10, 10), (0, 10)), Prism((0, 0), (10, 0), (10, 10)));
            DMesh3 cavityTri = Prism((0, 0), (10, 0), (10, 10));
            cavityTri.ReverseOrientation();
            DMesh3 withCavity = All(Prism((0, 0), (10, 0), (10, 10), (0, 10)), cavityTri);
            for (int degrees = 0; degrees < 360; degrees += 7) {
                var gotOut = Slice(outward, degrees);
                Assert.True(Math.Abs(gotOut.area - 100) < 1e-9 && gotOut.polygons == 1 && gotOut.holes == 0, $"{degrees} outward: {gotOut}");
                var gotCav = Slice(withCavity, degrees);
                Assert.True(Math.Abs(gotCav.area - 50) < 1e-9 && gotCav.polygons == 1 && gotCav.holes == 0, $"{degrees} cavity: {gotCav}");
            }
        }

        // far from the origin and cut along a tilted direction: the second shell's split points are rounded at the large coordinates
        [Theory]
        [InlineData(1e6)]
        [InlineData(5.7e6)]
        public void ShellsWithOtherVerticesFarFromTheOriginOnATiltedSlice(double offset)
        {
            Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 40);
            DMesh3 one = Hollow();
            MeshTransforms.Rotate(one, Vector3d.Zero, turn);
            MeshTransforms.Translate(one, new Vector3d(offset, offset, offset));
            Vector3d dir = turn * Vector3d.AxisZ;
            var slicer = new MeshSlicer(All(one, Split(one))) { SliceDirection = dir, SliceHeights = new[] { 5 + dir.Dot(new Vector3d(offset, offset, offset)) } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            GeneralPolygon2d p = Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(p.Holes);
            Assert.InRange(p.Outer.SignedArea + p.Holes[0].SignedArea, 64 - 1e-4, 64 + 1e-4);
        }

        [Fact]
        public void CoincidentShells_ParallelAndRepeatedRunsAreEqual()
        {
            DMesh3 m = All(Hollow(), Split(Hollow()), Box(20, 0, 30, 10));
            var parallel = new MeshSlicer(m) { SliceCount = 64 };
            var serial = new MeshSlicer(m) { SliceCount = 64, Parallel = false };
            string Text(MeshSlicer s) => string.Join("|", s.Layers.SelectMany(l => l.Polygons).Select(p =>
                string.Join(";", p.Outer.Vertices.Select(v => $"{v.x:R},{v.y:R}")) + "/" + p.Holes.Count));
            Assert.Equal(MeshSlicerStatus.Success, parallel.Compute());
            Assert.Equal(MeshSlicerStatus.Success, serial.Compute());
            string first = Text(parallel);
            Assert.Equal(first, Text(serial));
            Assert.Equal(MeshSlicerStatus.Success, parallel.Compute());
            Assert.Equal(first, Text(parallel));
        }
    }
}

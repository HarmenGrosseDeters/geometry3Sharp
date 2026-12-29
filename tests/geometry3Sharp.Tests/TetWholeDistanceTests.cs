using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // TetMeshFidelity.WholeSurfaceDistance: the distance between the surfaces themselves. SurfaceDistance looks at vertices only and said 0.96 % where it was 2.05 % (#2964)
    public class TetWholeDistanceTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
        static DMesh3 Together(params DMesh3[] parts) { var all = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(all, p); return all; }
        static DMesh3 Reversed(DMesh3 m) { m.ReverseOrientation(); return m; }
        // the tets of a box itself
        static TetMesh3 BoxTets(DMesh3 box) { var t = new MeshTetrahedralization(box) { KeepInputSurface = true }; Assert.True(t.Compute(), t.Error); return t.Result; }
        static TetMesh3 Cube => BoxTets(Box(0, 0, 0, 10, 10, 10));
        // the cube with a groove 2 deep and 2 wide along its top. All its vertices lie on the cube, its floor does not (the tets have a vertex over it, 0.89 from its walls)
        static DMesh3 Grooved(double slope = 0)
        {
            var profile = new[] { (5.0, 8.0), (4.0, 10.0), (0.0, 10.0), (0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (6.0, 10.0) }; int n = profile.Length;
            var m = new DMesh3(); foreach (double y in new[] { 0.0, 10.0 }) foreach (var (x, z) in profile) m.AppendVertex(new Vector3d(x, y, z));
            m.SetVertex(n, new Vector3d(5, 10, 8 - slope));
            for (int i = 1; i + 1 < n; ++i) { m.AppendTriangle(0, i, i + 1); m.AppendTriangle(n, n + i + 1, n + i); }
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(i, n + i, n + j); m.AppendTriangle(i, n + j, j); }
            Assert.True(m.IsClosed()); double v = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; Assert.InRange(v, 970, 980.000001); return m;
        }
        static TetMeshFidelity Measured(TetMesh3 tets, DMesh3 input, bool hollowsFilled = false)
        {
            var f = TetMeshFidelity.Measure(tets, input); f.Judge(tets, input); Assert.True(double.IsNaN(f.WholeSurfaceDistance)); f.MeasureWholeDistance(tets, input, hollowsFilled); return f;
        }
        // an upper bound, at most 0.01 % of the diagonal too large
        static void AssertDistance(double expected, TetMeshFidelity f, DMesh3 input, double scale = 1)
        {
            Assert.InRange(f.WholeSurfaceDistance / scale, expected * (1 - 1e-12), expected + 1.001e-4 * input.GetBounds().DiagonalLength / scale);
        }

        [Fact]
        public void AFilledGroove_BetweenVertices_IsSeen()
        {
            DMesh3 input = Grooved(); TetMeshFidelity f = Measured(Cube, input);
            Assert.Equal(2 / Math.Sqrt(5), f.SurfaceDistance, 12); AssertDistance(2, f, input);
            // a floor that slopes: the farthest point is where the top is as far as the end, at 3 / 11 of the length
            input = Grooved(1); AssertDistance(30 / 11.0, Measured(Cube, input), input);
        }

        [Fact]
        public void BothWays()
        {
            // the tets have the groove and the input does not: only a point of the input is far from the tets' surface (the top over the groove, 2 / sqrt 5 from its walls), and the floor is 2 deep
            DMesh3 input = Box(0, 0, 0, 10, 10, 10); AssertDistance(2, Measured(BoxTets(Grooved()), input), input);
            // a lost part: far from the tets, while the tets are near the input
            input = Together(Box(0, 0, 0, 10, 10, 10), Box(20, 0, 0, 22, 2, 2)); AssertDistance(12, Measured(Cube, input), input);
        }

        [Fact]
        public void FacesInsideTheSolid_DoNotCount()
        {
            DMesh3 crossing = Together(Box(0, 0, 0, 6, 10, 10), Box(4, 0, 0, 10, 10, 10)), nested = Together(Box(0, 0, 0, 10, 10, 10), Box(3, 3, 3, 7, 7, 7));
            foreach (DMesh3 input in new[] { crossing, nested }) AssertDistance(0, Measured(Cube, input), input);
        }

        // an open box with a box inside it: the exact solid is not known, the inner box still is not its surface
        [Fact]
        public void FacesInsideAnOpenInput_DoNotCount()
        {
            DMesh3 open = Box(0, 0, 0, 10, 10, 10); int lid = open.TriangleIndices().First(t => open.GetTriCentroid(t).z > 9.9); open.RemoveTriangle(lid);
            DMesh3 input = Together(open, Box(4, 4, 1, 6, 6, 3)); AssertDistance(0, Measured(Cube, input), input);
            // (nor does one just under the surface)
            input = Together(open, Box(4, 4, 0.3, 6, 6, 0.5)); AssertDistance(0, Measured(Cube, input), input);
            // (one that sticks out does)
            input = Together(open, Box(4, 4, -2, 6, 6, 3)); AssertDistance(2, Measured(Cube, input), input);
            // (a spike, its base 3 deep inside, its tip 2 outside: of each of its sides only a part counts, whichever corner the tip is)
            for (int turn = 0; turn < 3; ++turn) {
                var spike = new DMesh3(); foreach (var p in new[] { new Vector3d(4, 4, 3), new Vector3d(6, 4, 3), new Vector3d(5, 6, 3), new Vector3d(5, 5, -2) }) spike.AppendVertex(p);
                foreach (int[] t in new[] { new[] { 0, 1, 2 }, new[] { 0, 3, 1 }, new[] { 1, 3, 2 }, new[] { 2, 3, 0 } }) spike.AppendTriangle(t[turn], t[(turn + 1) % 3], t[(turn + 2) % 3]);
                Assert.True(spike.IsClosed() && BooleanOracle.Volume(spike) > 0); input = Together(open, spike); AssertDistance(2, Measured(Cube, input), input);
            }
        }

        // four blocks and a wedge through all of them: the farthest point is where the gaps between the blocks cross, in the middle of the wedge's top triangle, whose corners are inside the blocks
        [Fact]
        public void TheMiddleOfATriangle_WithItsCornersInside_Counts()
        {
            DMesh3 blocks = Together(Box(0, 0, 0, 20, 20, 20), Box(30, 0, 0, 50, 20, 20), Box(0, 30, 0, 20, 50, 20), Box(30, 30, 0, 50, 50, 20)); TetMesh3 tets = BoxTets(blocks);
            var open = new DMesh3(blocks, true); open.RemoveTriangle(open.TriangleIndices().First(t => open.GetTriCentroid(t).z > 19.9));
            var wedge = new DMesh3(); foreach (var p in new[] { new Vector3d(10, 10, 11), new Vector3d(42, 10, 11), new Vector3d(10, 44, 11), new Vector3d(12, 12, 9) }) wedge.AppendVertex(p);
            wedge.AppendTriangle(0, 1, 2); wedge.AppendTriangle(0, 3, 1); wedge.AppendTriangle(1, 3, 2); wedge.AppendTriangle(2, 3, 0); Assert.True(wedge.IsClosed() && BooleanOracle.Volume(wedge) > 0);
            DMesh3 input = Together(open, Box(8, 8, 8, 12, 12, 12), wedge); AssertDistance(5 * Math.Sqrt(2), Measured(tets, input), input);
            // (the same bits again, on one core, and with the loops run in other orders)
            double given = Measured(tets, input).WholeSurfaceDistance; Assert.Equal(given, Measured(tets, input).WholeSurfaceDistance); bool before = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) { gParallel.SerialOrderOnThisThread = order; Assert.Equal(given, Measured(tets, input).WholeSurfaceDistance); }
            }
            finally { gParallel.SerialOnThisThread = before; gParallel.SerialOrderOnThisThread = 0; }
        }

        // only whether the distance is above a limit: the same answer for limits on both sides of it, the distance itself above the limit, and an upper bound below
        [Fact]
        public void WithALimit_TheAnswerIsThatOfTheDistance()
        {
            DMesh3 open = Box(0, 0, 0, 10, 10, 10); open.RemoveTriangle(open.TriangleIndices().First(t => open.GetTriCentroid(t).z > 9.9)); DMesh3 slit = Together(Box(0, 0, 0, 4.99975, 10, 10), Box(5.00025, 0, 0, 10, 10, 10), Box(3, 3, 3, 7, 7, 7));
            foreach (var (input, expected) in new[] { (Grooved(), 2.0), (Together(open, Box(4, 4, -2, 6, 6, 3)), 2), (Together(open, Ball(5, 5, 5, 1), Box(4, 4, -2, 6, 6, 3)), 2), (Together(slit, Box(20, 0, 0, 22, 2, 2)), 12), (slit, 0), (Box(0, 0, 0, 10, 10, 10), 0) }) {
                double size = input.GetBounds().DiagonalLength;
                foreach (double limit in new[] { 0.01, 0.5, 1.9, 1.99, 2.01, 2.1, 4, 6, 11.9, 12.1 }) {
                    var f = TetMeshFidelity.Measure(Cube, input); f.Judge(Cube, input); Assert.True(f.MeasureWholeDistance(Cube, input, false, new TetInputStructures(), null, limit / size)); double d = f.WholeSurfaceDistance;
                    if (expected > limit) AssertDistance(expected, f, input); else Assert.InRange(d, expected * (1 - 1e-12), limit * (1 + 1e-12));
                    // (which faces count is not asked below the limit: the walls of the slit, up to 3 from the tets, are in it then)
                    if (ReferenceEquals(input, slit)) Assert.InRange(d, Math.Min(limit, 3) * (1 - 1e-12), Math.Min(limit, 3.01) * (1 + 1e-12));
                }
            }
        }

        // the second try misses the volume and the distance, the third, made for the volume, has both
        [Fact]
        public void MaxWholeDistance_DoesNotStopTheTryForTheVolume()
        {
            DMesh3 input = Together(Box(0, 0, 0, 6, 10, 3), Box(6.4, 0, 0, 12, 10, 3));
            MeshTetrahedralization coarse(int retries, double limit) { var t = new MeshTetrahedralization(input) { RelativeAlpha = 20, RelativeOffset = 10, FidelityRetries = retries, MaxWholeDistance = limit, RequireSameTopology = false }; t.Compute(); return t; }
            MeshTetrahedralization second = coarse(2, 0.008), without = coarse(3, 0), with = coarse(3, 0.008);
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, second.Status); Assert.Contains("MaxVolumeError", second.Error); Assert.Contains("MaxWholeDistance", second.Error);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, without.Status); Assert.True(with.Status == MeshTetrahedralization.TetStatus.Success, with.Error); Assert.Equal(without.Result.Tets, with.Result.Tets);
        }

        // the tets stick out by 3, more than the limit, and the walls of the slit, up to 5 from the tets, do not count: the 3 stay
        [Fact]
        public void WithALimit_TheOtherWayIsKept()
        {
            DMesh3 input = Together(Box(0, 0, 0, 4.99975, 10, 10), Box(5.00025, 0, 0, 10, 10, 10)); double size = input.GetBounds().DiagonalLength;
            TetMesh3 tets = Cube, tower = BoxTets(Box(4.5, 4.5, 10, 5.5, 5.5, 13)); int n = tets.Vertices.Count; tets.Vertices.AddRange(tower.Vertices);
            tets.Tets.AddRange(tower.Tets.Select(t => new Index4i(t.a + n, t.b + n, t.c + n, t.d + n))); tets.BoundaryTriangles.AddRange(tower.BoundaryTriangles.Select(t => new Index3i(t.a + n, t.b + n, t.c + n)));
            foreach (double limit in new[] { 0, 1, 2.9, 4 }) {
                var f = TetMeshFidelity.Measure(tets, input); f.Judge(tets, input); Assert.True(f.MeasureWholeDistance(tets, input, false, new TetInputStructures(), null, limit / size));
                Assert.InRange(f.WholeSurfaceDistance, Math.Max(3, limit) * (1 - 1e-12), Math.Max(3.01, limit * (1 + 1e-12)));
            }
        }

        // the walls of a slit 3.3 % of the diagonal deep: without a limit of its own the measure asks from 2 % on whether they count
        [Fact]
        public void MeasureDistance_AsksFromTwoPercentOn()
        {
            DMesh3 rod = Together(Box(0, 0, 0, 29.99975, 4, 4), Box(30.00025, 0, 0, 60, 4, 4)); double size = rod.GetBounds().DiagonalLength;
            var t = new MeshTetrahedralization(rod) { MeasureDistance = true, FidelityRetries = 0, MaxVolumeError = 0.3, RequireSameTopology = false }; Assert.True(t.Compute(), t.Error);
            Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.02 * (1 - 1e-12), 0.02 * (1 + 1e-12));
        }

        // a rod of two halves with a slit of no width between them, which a third body bridges: its walls lie 0.9 % of the diagonal (134) inside the tets. A limit below that must not count them
        [Fact]
        public void MaxWholeDistance_BelowTwoPercent_DoesNotCountTheWallsOfASlit()
        {
            DMesh3 rod = Together(Box(0, 0, 0, 59.99975, 4, 4), Box(60.00025, 0, 0, 134, 4, 4), Box(50, 1, 1, 70, 3, 3)); double size = rod.GetBounds().DiagonalLength;
            var t = new MeshTetrahedralization(rod) { MaxWholeDistance = 0.005, FidelityRetries = 0, MaxVolumeError = 0.3 }; Assert.True(t.Compute(), t.Error); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 1e-6, 0.005);
            var f = TetMeshFidelity.Measure(t.Result, rod); f.Judge(t.Result, rod); Assert.True(f.MeasureWholeDistance(t.Result, rod, false, new TetInputStructures(), null, 0.02)); Assert.InRange(f.WholeSurfaceDistance / size, 0.007, 0.02);
        }

        [Theory, InlineData(0), InlineData(0.002)]
        public void MaxWholeDistance_RefusesWhatIsFarther(double tolerance)
        {
            // the floor of the groove lies between vertices: at the vertices the tets are near enough
            DMesh3 input = Grooved(); double size = input.GetBounds().DiagonalLength; MeshTetrahedralization make(double limit, int retries) => new MeshTetrahedralization(input) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, SurfaceTolerance = tolerance, MaxWholeDistance = limit, FidelityRetries = retries };
            MeshTetrahedralization t = make(0, 0); Assert.True(t.Compute()); Assert.True(double.IsNaN(t.Fidelity.WholeSurfaceDistance));
            // a limit nothing meets: the distance is in the message, and the tets are there to be looked at
            t = make(1e-6, 1); Assert.False(t.Compute()); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status); Assert.Contains("MaxWholeDistance", t.Error); Assert.NotNull(t.Result); Assert.True(t.Fidelity.WholeSurfaceDistance > 1e-6 * size);
            if (tolerance > 0) { t = make(0.01, 0); Assert.True(t.Compute(), t.Error); Assert.InRange(t.Fidelity.WholeSurfaceDistance, 0, 0.01 * size); return; }
            // the first wrap fills the groove too far, a finer one does not
            t = make(0.02, 0); Assert.False(t.Compute()); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.03, 0.05); Assert.True(t.Fidelity.SurfaceDistance < 0.01 * size);
            t = make(0.02, 3); Assert.True(t.Compute(), t.Error); Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.001, 0.02); Assert.True(t.Counts["fidelity_retries"] > 0);
            // twice on one instance, and the only limit
            var first = t.Result; Assert.True(t.Compute()); Assert.Equal(first.Vertices, t.Result.Vertices);
            t = make(0.02, 3); t.MaxVolumeError = 0; t.RequireSameTopology = false; Assert.True(t.Compute()); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.001, 0.02);
        }

        static DMesh3 Ball(double x, double y, double z, double radius)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 11, NoSharedVertices = false }; DMesh3 m = g.Generate().MakeDMesh(); MeshTransforms.Translate(m, x, y, z);
            Assert.True(m.IsClosed()); if (BooleanOracle.Volume(m) < 0) m.ReverseOrientation(); return m;
        }
        // more pieces than are asked at once: a fine ball deep inside, whose triangles are asked first and do not count, and one that sticks out by 3
        [Fact]
        public void ManyPieces_InAnyOrderOfTheLoops()
        {
            DMesh3 open = Box(0, 0, 0, 10, 10, 10); open.RemoveTriangle(open.TriangleIndices().First(t => open.GetTriCentroid(t).z > 9.9));
            DMesh3 input = Together(open, Ball(5, 5, 5, 1), Ball(5, 5, -1, 2)); Assert.True(input.TriangleCount > 2000); double far = -input.GetBounds().Min.z; Assert.InRange(far, 2.9, 3);
            TetMesh3 tets = Cube; AssertDistance(far, Measured(tets, input), input);
            // the same pieces for every order in which the loops run
            DMesh3 boundary = tets.ToSurfaceMesh(); var own = new DMeshAABBTree3(input, true); var tree = new DMeshAABBTree3(boundary, true); double size = input.GetBounds().DiagonalLength;
            (double, double[]) pieces()
            {
                double least = 0; DMesh3 m = TetMeshFidelity.exposed_farther_than(ref least, input, false, own, tree, 1e-4 * size, 3e-3 * size, null);
                return (least, m.Vertices().SelectMany(v => new[] { v.x, v.y, v.z }).ToArray());
            }
            var given = pieces(); bool before = gParallel.SerialOnThisThread; Assert.InRange(given.Item1, 0.9 * far, far * (1 + 1e-12)); Assert.True(given.Item2.Length > 0);
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) { gParallel.SerialOrderOnThisThread = order; var other = pieces(); Assert.Equal(given.Item1, other.Item1); Assert.Equal(given.Item2, other.Item2); }
            }
            finally { gParallel.SerialOnThisThread = before; gParallel.SerialOrderOnThisThread = 0; }
        }

        // two halves with a slit between them, held together by a bar: the walls of the slit are 5 deep
        [Theory, InlineData(0.0005, 0), InlineData(0.05, 3)]
        public void SlitsWithoutWidth_DoNotCount(double slit, double expected)
        {
            DMesh3 input = Together(Box(0, 0, 0, 5 - slit / 2, 10, 10), Box(5 + slit / 2, 0, 0, 10, 10, 10), Box(3, 3, 3, 7, 7, 7)); AssertDistance(expected, Measured(Cube, input), input);
        }

        [Fact]
        public void AFilledHollow_CountsUnlessItIsMeantToBeFilled()
        {
            DMesh3 input = Together(Box(0, 0, 0, 10, 10, 10), Reversed(Box(3, 3, 3, 7, 7, 7)));       // (the middle of a side of the hollow is 3 from the cube)
            AssertDistance(3, Measured(Cube, input), input); AssertDistance(0, Measured(Cube, input, true), input);
        }

        [Fact]
        public void AnOpenInput_IsMeasuredToTheTetsOnly()
        {
            // the cube without its top: the tets close it, 5 from the nearest side
            DMesh3 open = Box(0, 0, 0, 10, 10, 10); foreach (int t in open.TriangleIndices().ToArray()) if (open.GetTriCentroid(t).z > 9.9) open.RemoveTriangle(t);
            AssertDistance(0, Measured(Cube, open), open);
            open = Grooved(); foreach (int t in open.TriangleIndices().ToArray()) if (open.GetTriCentroid(t).z < 0.1) open.RemoveTriangle(t);
            Assert.False(open.IsClosed()); AssertDistance(2, Measured(Cube, open), open);
        }

        [Fact]
        public void ATriangleSoup_IsReadAsClosed()
        {
            var soup = new DMesh3(); DMesh3 m = Box(0, 0, 0, 10, 10, 10);
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); soup.AppendTriangle(soup.AppendVertex(m.GetVertex(i.a)), soup.AppendVertex(m.GetVertex(i.b)), soup.AppendVertex(m.GetVertex(i.c))); }
            AssertDistance(2, Measured(BoxTets(Grooved()), soup), soup);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ItMovesWithTheFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame); DMesh3 input = Together(Grooved(), Box(1, 1, 1, 12, 9, 3)); TetMesh3 tets = Cube; double scale = s.Apply(new Vector3d(1, 0, 0)).Distance(s.Apply(Vector3d.Zero));
            double at_home = Measured(tets, input).WholeSurfaceDistance;
            for (int i = 0; i < tets.Vertices.Count; ++i) tets.Vertices[i] = s.Apply(tets.Vertices[i]);
            DMesh3 moved = Invariance.Transformed(input, s); TetMeshFidelity f = Measured(tets, moved);
            if (s.IsExact) Assert.Equal(at_home * scale, f.WholeSurfaceDistance); else Assert.InRange(f.WholeSurfaceDistance / scale, 2 - 1e-6, 2 + 3e-3);
        }

        [Fact]
        public void Compute_FillsIt_AndTheTetsAreTheSameWithoutIt()
        {
            DMesh3 input = Grooved(); MeshTetrahedralization make(bool measure) => new MeshTetrahedralization(input) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, MeasureDistance = measure, MaxWholeDistance = 0 };
            Assert.False(new MeshTetrahedralization(input).MeasureDistance);
            MeshTetrahedralization with = make(true), without = make(false); Assert.True(with.Compute()); Assert.True(without.Compute());
            Assert.Equal(without.Result.Vertices, with.Result.Vertices); Assert.Equal(without.Result.Tets, with.Result.Tets); Assert.True(double.IsNaN(without.Fidelity.WholeSurfaceDistance));
            double d = with.Fidelity.WholeSurfaceDistance; Assert.InRange(with.Fidelity.SurfaceDistance, 0.02, 0.03); Assert.InRange(d, 0.6, 0.8);      // (the wrap rounds the floor of the groove off)
            Assert.Equal(Measured(with.Result, input).WholeSurfaceDistance, d);
            Assert.True(with.Compute()); Assert.Equal(d, with.Fidelity.WholeSurfaceDistance);
            // no limit: nothing is compared with the input
            var off = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, MeasureDistance = true }; Assert.True(off.Compute()); Assert.True(double.IsNaN(off.Fidelity.WholeSurfaceDistance));
        }

        [Fact]
        public void AFilledHollow_OfCompute_FollowsItsOption()
        {
            DMesh3 input = Together(Box(0, 0, 0, 10, 10, 10), Reversed(Box(3, 3, 3, 7, 7, 7)));
            var t = new MeshTetrahedralization(input) { FillEnclosedCavities = true, MeasureDistance = true, MaxWholeDistance = 0 }; Assert.True(t.Compute(), t.Error); Assert.InRange(t.Fidelity.WholeSurfaceDistance, 0.001, 0.3);
            // a hollow between crossing walls, 3 from its middle to a wall
            input = Together(Box(0, 0, 0, 40, 40, 17), Box(0, 0, 23, 40, 40, 40), Box(0, 0, 10, 17, 40, 30), Box(23, 0, 10, 40, 40, 30), Box(10, 0, 10, 30, 17, 30), Box(10, 23, 10, 30, 40, 30));
            foreach (bool fill in new[] { false, true }) {
                t = new MeshTetrahedralization(input) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, FillEnclosedCavities = fill, MeasureDistance = true, MaxWholeDistance = 0, RequireSameSolid = false }; Assert.True(t.Compute(), t.Error);
                Assert.InRange(t.Fidelity.WholeSurfaceDistance, fill ? 0.001 : 16.9, fill ? 1 : 18);
            }
        }

        [Theory, InlineData(false, false), InlineData(true, false), InlineData(false, true), InlineData(false, false, 0.02), InlineData(true, false, 0.02), InlineData(false, true, 0.02)]
        public void ACancelWhileMeasuring_EndsCompute(bool tolerance, bool keep, double limit = 0)
        {
            int asked = 0; var t = new MeshTetrahedralization(Grooved()) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, SurfaceTolerance = tolerance ? 0.002 : 0, KeepInputSurface = keep, MeasureDistance = limit == 0, MaxWholeDistance = limit };
            t.CancelF = () => new System.Diagnostics.StackTrace().ToString().Contains("MeasureWholeDistance") && ++asked > 0;
            Assert.False(t.Compute()); Assert.True(asked > 0); Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, t.Status); Assert.Equal(tolerance || keep, t.Result == null);
        }
    }
}

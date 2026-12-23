using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2609 (owner decision 2026-12-11): the repair and the operations that orient by WindingContouring.OrientedCopy read the shells of an input by the
    /// nonzero winding number rule. The solid is where the winding number of the shells as given is not 0; an outward shell inside another outward
    /// shell, and an inward shell inside an inward one, merge instead of being read as a cavity (parity of nesting). Only an input whose parity reading
    /// differs from the union by more than half of it (an inner shell of more than half of the volume around it: a hollow body whose inner wall has the
    /// wrong orientation, the thin-wall models of the Thingi10K corpus) is refused, with ResultReason NestingAmbiguous. The usual cavity (inward inside
    /// outward) and the cavity of an inverted body are unchanged. The procedural analogues of the corpus groups: a thin-wall hollow body, small identical
    /// inner shells, shells inside an inside-out body.
    /// </summary>
    public class NonzeroNestingRuleTests
    {
        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // the outer cube (half size 1, volume 8, centre (1, 1, 1)) with the given inner cubes (half size, oriented inward or not) and the outer reversed or not
        static DMesh3 Scene(bool outerInward, params (double half, bool inward, Vector3d at)[] inner)
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1), 1.0);
            if (outerInward)
                m.ReverseOrientation(false);
            foreach (var i in inner) {
                DMesh3 n = Box(i.at, i.half);
                if (i.inward)
                    n.ReverseOrientation(false);
                MeshEditor.Append(m, n);
            }
            return m;
        }

        static (double, bool, Vector3d) In(double half, bool inward = false) { return (half, inward, new Vector3d(1, 1, 1)); }

        static int Flips(DMesh3 m) { return MeshPostRepairCleanup.OrientationFlips(m, null).Count; }

        static double Vol(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }

        static double SolidVolume(DMesh3 m)
        {
            // the volume of the solid the shells enclose (nonzero winding number), sampled on a grid: the shells overlap, so the signed sum is not it
            var tree = new DMeshAABBTree3(m, true);
            tree.FastWindingNumber(Vector3d.Zero);
            int n = 40, inside = 0;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    for (int k = 0; k < n; k++) {
                        var p = new Vector3d(2.0 * (i + 0.5) / n, 2.0 * (j + 0.5) / n, 2.0 * (k + 0.5) / n);
                        if (Math.Abs(tree.FastWindingNumber(p)) > 0.5) inside++;
                    }
            return 8.0 * inside / (n * n * n);
        }

        // ---- the rule: which components OrientationFlips reverses (and what the parity reading, FindInvertedComponents, does) ----

        [Fact]
        public void OutwardInsideOutward_IsNotFlipped_ByTheRule_ButByTheParityReading()
        {
            DMesh3 m = Scene(false, In(0.5));
            Assert.Equal(0, Flips(m));
            Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(m));
            Assert.Equal(1, MeshRepairMetrics.ComponentsFlippedByNesting(m));
        }

        [Fact]
        public void InwardInsideOutward_IsTheCavity_InBothReadings()
        {
            DMesh3 m = Scene(false, In(0.5, true));
            Assert.Equal(0, Flips(m));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(m));
            Assert.Equal(0, MeshRepairMetrics.ComponentsFlippedByNesting(m));
        }

        [Fact]
        public void InwardInsideInward_BothFlipped_ByTheRule_TheInnerStaysACavityByParity()
        {
            // (#2609 decision b: nonzero for both. The outer is inside out by itself; the parity reading reverses it only, so the inner shell is a cavity of it)
            DMesh3 m = Scene(true, In(0.5, true));
            Assert.Equal(2, Flips(m));
            Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(m));
            Assert.Equal(1, MeshRepairMetrics.ComponentsFlippedByNesting(m));
            DMesh3 copy = WindingContouring.OrientedCopy(m);
            Assert.Equal(9.0, Invariance.Volume(copy), 9);        // (both outward: 8 + 1 as a signed sum)
        }

        [Fact]
        public void OutwardInsideInward_TheCavityOfAnInvertedBody_IsKept()
        {
            // the outer shell is inside out, the inner one outward: where the winding number of the shells is 0 is the cavity of an inverted body: both
            // reversed, the copy is the hollow solid (8 - 1), in both readings
            DMesh3 m = Scene(true, In(0.5, false));
            Assert.Equal(2, Flips(m));
            DMesh3 copy = WindingContouring.OrientedCopy(m);
            Assert.Equal(7.0, Invariance.Volume(copy), 9);
            Assert.Equal(0, MeshRepairMetrics.ComponentsFlippedByNesting(m));
        }

        [Fact]
        public void IslandInACavity_IsAKeptSolid()
        {
            // outward A, inward B inside it (cavity), outward C inside B (an island): the winding numbers are 1, 0, 1: nothing to reverse
            DMesh3 m = Scene(false, In(0.7, true), In(0.3, false));
            Assert.Equal(0, Flips(m));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(m));
        }

        [Fact]
        public void TwoOutwardShellsInsideOutward_AreAllMerged()
        {
            // depth 2 with the signs (+, +): a union, nothing reversed (the parity reading reverses the innermost: an even depth keeps it, the middle is reversed)
            DMesh3 m = Scene(false, In(0.7), In(0.3));
            Assert.Equal(0, Flips(m));
        }

        [Fact]
        public void WithoutNesting_TheRuleIsTheParityReading()
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1), 1.0);
            DMesh3 n = Box(new Vector3d(5, 1, 1), 1.0);
            n.ReverseOrientation(false);
            MeshEditor.Append(m, n);
            Assert.Equal(1, Flips(m));
            Assert.Equal(1, MeshPostRepairCleanup.FindInvertedComponents(m).Count);
            Assert.Equal(0, MeshRepairMetrics.ComponentsFlippedByNesting(m));
        }

        // ---- the volume: a thin-wall hollow body is refused, small inner shells merge ----

        static MeshRobustRepair Repair(DMesh3 m) { return Repair(m, out bool ok); }

        static MeshRobustRepair Repair(DMesh3 m, out bool ok)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { MeasureResultVolumeIoU = true };
            ok = r.Apply();
            return r;
        }

        public static IEnumerable<object[]> ThinWallInner() { yield return new object[] { 0.9086 }; yield return new object[] { 0.9439 }; yield return new object[] { 0.95 }; }

        [Theory]
        [MemberData(nameof(ThinWallInner))]
        public void ThinWall_OutwardInnerShell_AboveHalfOfTheVolume_IsRefused(double inner)
        {
            // (the analogue of 61457, 70558 and 87151: an inner shell of 75 %, 84 % and 86 % of the volume around it, a thin gap)
            DMesh3 m = Scene(false, In(inner));
            MeshRobustRepair r = Repair(m, out bool ok);
            Assert.False(ok);
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, r.ResultReason);
            Assert.Equal(1, r.ComponentsFlippedByNesting);
            var s = new MeshWindingNumberSolidify(new DMesh3(m)) { GridResolution = 24, Adaptive = true };
            Assert.False(s.Compute());
            Assert.Equal(MeshWindingNumberSolidify.NestingAmbiguous, s.ResultReason);
        }

        [Theory]
        [InlineData(0.6)]
        [InlineData(0.8)]
        [InlineData(0.95)]
        public void InwardInInward_AboveHalfOfTheVolume_IsNotRefused_ItMerges(double inner)
        {
            // the refusal is for an outward shell inside an outward one only (owner decision 2026-12-11). Two inward shells of the same orientation merge
            // like two outward ones (the nonzero winding number is not 0 in both): the result is the solid cube, not a hollow one (an inside-out body with a
            // cavity has the opposite orientations: outer inward, inner outward)
            DMesh3 m = Scene(true, In(inner, true));
            Assert.Equal(1, MeshRepairMetrics.ComponentsFlippedByNesting(m));
            MeshRobustRepair r = Repair(m, out bool ok);
            Assert.True(ok, r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.Equal(8.0, SolidVolume(r.Mesh), 1);
            var s = new MeshWindingNumberSolidify(new DMesh3(m)) { GridResolution = 24, Adaptive = true };
            Assert.True(s.Compute(), s.ResultReason);
            Assert.Equal(8.0, Invariance.Volume(s.Result), 1);
            var b = new MeshWindingNumberBoolean(new DMesh3(m), Box(new Vector3d(5, 1, 1), 0.5), MeshWindingNumberBoolean.Operations.Union) { GridResolution = 24 };
            Assert.True(b.Compute(), b.ResultReason);
        }

        [Fact]
        public void Solidify_CubeInCube_MergesAt079_IsRefusedAt080()
        {
            // the volume ratio is 0.79^3 = 49.3 % and 0.80^3 = 51.2 % of the outer cube
            var below = new MeshWindingNumberSolidify(new DMesh3(Scene(false, In(0.79)))) { GridResolution = 24, Adaptive = true };
            Assert.True(below.Compute(), below.ResultReason);
            var above = new MeshWindingNumberSolidify(new DMesh3(Scene(false, In(0.80)))) { GridResolution = 24, Adaptive = true };
            Assert.False(above.Compute());
            Assert.Equal(MeshWindingNumberSolidify.NestingAmbiguous, above.ResultReason);
        }

        [Fact]
        public void OutwardCube_InsideTwoInwardCubes_IsNotFlipped_TheTwoInwardOnesAre()
        {
            // around = -2 at the innermost cube: not the single inward shell around it that the rule flips an outward shell for (triangle ids 24 to 35)
            DMesh3 m = Scene(true, In(0.8, true), In(0.5, true) );
            MeshEditor.Append(m, Box(new Vector3d(1, 1, 1), 0.2));
            // the outer cube is inward too (Scene(true)), the two inner ones inward, the innermost outward: depth 0, 1, 2 with around 0, -1, -2
            var flagged = MeshPostRepairCleanup.OrientationFlips(m, null);
            Assert.Equal(3, flagged.Count);
            Assert.DoesNotContain(flagged, c => c.Contains(36));
        }

        [Fact]
        public void NearlyClosedBody_WithAnInwardSphere_AndAFarSphere_KeepsTheCavity()
        {
            // the exemption of an open body that nearly encloses an inward shell, with a far shell next to it
            DMesh3 m = Box(new Vector3d(1, 1, 1), 1.0);
            m.RemoveTriangle(0);
            DMesh3 inner = new Sphere3Generator_NormalizedCube() { Radius = 0.4, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(inner, new Vector3d(1, 1, 1));
            inner.ReverseOrientation(false);
            MeshEditor.Append(m, inner);
            DMesh3 far = new Sphere3Generator_NormalizedCube() { Radius = 0.4, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(far, new Vector3d(9, 1, 1));
            MeshEditor.Append(m, far);
            Assert.Equal(0, Flips(m));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CrossingPairInAShell_KeepsItsOrientation_ByTheRule(bool cubeInwards)
        {
            // a shell, an inward sphere in it and a cube whose corners poke out of the sphere: the cube crosses the sphere, has no nesting and keeps its orientation
            DMesh3 mesh = Box(Vector3d.Zero, 5.0);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh();
            sphere.ReverseOrientation(false);
            MeshEditor.Append(mesh, sphere);
            DMesh3 cube = Box(Vector3d.Zero, 0.62);
            if (cubeInwards) cube.ReverseOrientation(false);
            MeshEditor.Append(mesh, cube);
            Assert.Equal(0, Flips(mesh));
        }

        static DMesh3 CavityScene(bool secondBody, bool openBody)
        {
            DMesh3 m = Box(new Vector3d(0, 0, 0), 5.0);
            if (openBody)
                m.RemoveTriangle(m.TriangleIndices().First());      // a small hole in the body wall: not a closed container
            DMesh3 v = Box(new Vector3d(1, 0, 0), 0.5);
            v.ReverseOrientation(false);
            MeshEditor.Append(m, v);
            MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(5, 0, 0), new Vector3d(1.5, 0.3, 0.3)), NoSharedVertices = false }.Generate().MakeDMesh());
            if (secondBody)
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(-4, 3, 0), new Vector3d(2, 2.5, 2)), NoSharedVertices = false }.Generate().MakeDMesh());
            return m;
        }

        [Theory]
        [InlineData(false, false, 999.54)]
        [InlineData(true, false, 1025.54)]
        [InlineData(false, true, 999.54)]
        public void SmallCavity_SurvivesTheExactResolve_OfAnInputWithACrossingBar(bool secondBody, bool openBody, double signedVolume)
        {
            // (found by the corpus A/B: the repair stage turns every component outward, the cavity of the input became an outward shell inside the body, which the nonzero
            // rule merges, and the exact resolve filled it. The orientation evidence is the input's: a small void of 0.1 % of the volume is below the volume check's bound.
            // Also with a body that is not closed, and with MinVolumeIoU 0)
            foreach (double minIoU in new[] { 0.99, 0 }) {
                var r = new MeshRobustRepair(new DMesh3(CavityScene(secondBody, openBody))) { MinVolumeIoU = minIoU };
                bool ok = r.Apply();
                Assert.True(ok, r.ResultReason);
                var cc = new MeshConnectedComponents(r.Mesh);
                cc.FindConnectedT();
                Assert.True(cc.Count == 2, $"minIoU {minIoU}: {cc.Count} parts, path {r.ResultPath}");
                Assert.Equal(signedVolume, MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x, 2);
            }
        }

        // an inward (or mixed) body with a void and a bar that crosses its wall; bodyInward, voidInward and barInward say how each one is oriented
        static DMesh3 CrossingBarScene(bool bodyInward, bool voidInward, bool barInward, double barCenterX = 5)
        {
            DMesh3 m = Box(new Vector3d(0, 0, 0), 5.0);
            if (bodyInward) m.ReverseOrientation(false);
            DMesh3 v = Box(new Vector3d(1, 0, 0), 0.5);
            if (voidInward) v.ReverseOrientation(false);
            MeshEditor.Append(m, v);
            DMesh3 bar = new TrivialBox3Generator { Box = new Box3d(new Vector3d(barCenterX, 0, 0), new Vector3d(1.5, 0.3, 0.3)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (barInward) bar.ReverseOrientation(false);
            MeshEditor.Append(m, bar);
            return m;
        }

        public static IEnumerable<object[]> CrossingBarCases()
        {
            // (the bar's centre: 5.0 puts exactly half of it in the body, a tie of the share that every frame must break the same way; 5.2 less than half, 4.7 more, 4.1 and 3.8 nearly all of it: the share inside must not matter)
            foreach (object[] nm in Similarity.Names())
                foreach (var c in new[] { (false, true, false), (true, false, true), (true, true, true), (false, true, true) })
                    foreach (double x in new[] { 5.2, 5.0, 4.7, 4.1, 3.8 })
                        yield return new object[] { nm[0], c.Item1, c.Item2, c.Item3, x };
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CavityDentedThroughTheWall_StaysACavity_InEveryFrame(string name)
        {
            // an inward box in an outward body, poking through the wall with 75 % of it inside (found by the corpus A/B on 42322): a cavity, not flipped. A same-orientation part would stand alone
            DMesh3 m = Box(new Vector3d(0, 0, 0), 5.0);
            DMesh3 v = Box(new Vector3d(4.5, 0, 0), 1.0);
            v.ReverseOrientation(false);
            MeshEditor.Append(m, v);
            DMesh3 t = Invariance.Transformed(m, Similarity.ByName(name));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(t, null));
        }

        static DMesh3 Fine(DMesh3 m)
        {
            // (every triangle poked twice: many small triangles of about the same size)
            for (int round = 0; round < 2; ++round)
                foreach (int t in m.TriangleIndices().ToList())
                    m.PokeTriangle(t, out _);
            return m;
        }

        static DMesh3 InwardIn(DMesh3 inner, double bodyHalf)
        {
            DMesh3 m = Box(Vector3d.Zero, bodyHalf);
            inner.ReverseOrientation(false);
            MeshEditor.Append(m, inner);
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACavityPokingOut_IsACavityAboveHalfInside_AndFlippedBelow_InEveryFrame(string name)
        {
            Similarity sim = Similarity.ByName(name);
            // an inward cube of half size 1 at x = 4.6 is 70 % inside the body (a cavity, no flip), at 5.4 only 30 % (a part that crosses the wall: it stands alone and flips)
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(InwardIn(Fine(Box(new Vector3d(4.6, 0, 0), 1.0)), 5.0), sim), null));
            Assert.Single(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(InwardIn(Fine(Box(new Vector3d(5.4, 0, 0), 1.0)), 5.0), sim), null));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACavityInACorner_TouchingThreeWalls_IsACavity_InEveryFrame(string name)
        {
            // the corner cavity touches the body's walls on three sides from inside: its points lie inside the body, not outside it
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(InwardIn(Box(new Vector3d(4, 4, 4), 1.0), 5.0), Similarity.ByName(name)), null));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AThinSlabPokingOutOfALargeBody_IsFlipped_InEveryFrame(string name)
        {
            // a slab 0.25 thick in a body of half size 50, 60 % inside: the points of its surface lie a depth of the samples inside it (here far below a triangle's size,
            // which the samples need), so the points of the slab's own faces are the ones tested
            var slab = new TrivialBox3Generator { Box = new Box3d(new Vector3d(49.975, 0, 0), new Vector3d(0.125, 10, 10)), NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 m = InwardIn(slab, 50.0);
            DMesh3 t = Invariance.Transformed(m, Similarity.ByName(name));
            Assert.Single(MeshPostRepairCleanup.OrientationFlips(t, null));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AnInsideOutBody_WithItsCavityTouchingTheWall_MirrorKeepsTheCavity(string name)
        {
            // the mirror of an outward body with an inward cavity that touches its wall (4.0) or dents it (4.6): both shells are reversed, the cavity stays
            Similarity sim = Similarity.ByName(name);
            foreach (double x in new[] { 4.0, 4.6 }) {
                DMesh3 mirror = Box(Vector3d.Zero, 5.0);
                DMesh3 inner = Box(new Vector3d(x, 0, 0), 1.0);
                inner.ReverseOrientation(false);
                MeshEditor.Append(mirror, inner);
                DMesh3 m = new DMesh3(mirror);
                m.ReverseOrientation(false);
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(mirror, sim), null));
                // (the inside-out body is a limit: its outward cavity that touches the wall keeps its orientation like a crossing part, so only the body is reversed
                // and the cavity is not kept as for the mirror; the flips pin the check that a flagged shell meeting its container keeps its orientation)
                Assert.Single(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, sim), null));
            }
        }

        [Theory]
        [InlineData(4.0)]
        [InlineData(4.6)]
        public void AnInsideOutBody_WithItsCavityTouchingTheWall_RepairsCleanly(double x)
        {
            DMesh3 mirror = Box(Vector3d.Zero, 5.0);
            DMesh3 inner = Box(new Vector3d(x, 0, 0), 1.0);
            inner.ReverseOrientation(false);
            MeshEditor.Append(mirror, inner);
            DMesh3 m = new DMesh3(mirror);
            m.ReverseOrientation(false);
            var a = new MeshRobustRepair(new DMesh3(mirror)); Assert.True(a.Apply(), a.ResultReason);
            var b = new MeshRobustRepair(m); Assert.True(b.Apply(), b.ResultReason);
            double va = MeshMeasurements.VolumeArea(a.Mesh, a.Mesh.TriangleIndices(), a.Mesh.GetVertex).x, vb = MeshMeasurements.VolumeArea(b.Mesh, b.Mesh.TriangleIndices(), b.Mesh.GetVertex).x;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(a.Mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b.Mesh));
            Assert.True(va < 1000 - 4, $"the cavity is kept: volume {va}");
            // (the body is reversed and the cavity that touches its wall keeps its orientation, so it merges into the body. A cavity that lies in the body, up to its wall, is
            // then cut out again (HollowSpacesPutBack): 992. One that dents the wall is not: 1002.4, by the part of the cavity outside the body, where its own volume would
            // give 994.4)
            Assert.Equal(x == 4.0 ? 992.0 : 1002.4, vb, 6);
            Assert.Equal(x == 4.0, b.HollowSpacesPutBack);
        }

        [Fact]
        public void OverlappingBoxes_AreTheOnesThePairwiseTestFinds_ForEveryKeptPair()
        {
            // boxes that touch, have no extent, repeat or are NaN, against the pairwise Intersects; the kept pairs only (here: i + j odd, and all)
            var rng = new Random(1234);
            for (int round = 0; round < 40; ++round) {
                int n = 2 + rng.Next(40);
                var boxes = new List<AxisAlignedBox3d>();
                for (int k = 0; k < n; ++k) {
                    int kind = rng.Next(12);
                    double x = rng.Next(0, 8), y = rng.Next(0, 8), z = rng.Next(0, 8);
                    double wx = rng.Next(0, 3), wy = rng.Next(0, 3), wz = rng.Next(0, 3);
                    var b = new AxisAlignedBox3d(new Vector3d(x, y, z), new Vector3d(x + wx, y + wy, z + wz));
                    if (kind == 0 && boxes.Count > 0) b = boxes[rng.Next(boxes.Count)];
                    if (kind == 1) b = new AxisAlignedBox3d(new Vector3d(double.NaN, y, z), new Vector3d(double.NaN, y + wy, z + wz));
                    boxes.Add(b);
                }
                foreach (Func<int, int, bool> keep in new Func<int, int, bool>[] { (a, c) => true, (a, c) => (a + c) % 2 == 1 }) {
                    var found = MeshPostRepairCleanup.overlapping_boxes(boxes, keep);
                    for (int i = 0; i < n; ++i) {
                        var expected = Enumerable.Range(0, n).Where(j => j != i && boxes[j].Intersects(boxes[i]) && keep(i, j)).ToList();
                        Assert.Equal(expected, found[i].OrderBy(v => v).ToList());
                    }
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACavityTouchingOneOfTwoOverlappingBodies_KeepsItsOrientation_InEveryFrame(string name)
        {
            // an inward cube touching the wall of one outward body from inside, and inside a second, overlapping outward body: the winding number around it is 2, the
            // rule would reverse it and merge it, but it meets the first body, so it keeps its orientation (a cavity, found on corpus models 42322 and 1017013)
            DMesh3 m = Box(Vector3d.Zero, 5.0);
            MeshEditor.Append(m, Box(new Vector3d(3, 0, 0), 6.0));
            DMesh3 cav = Box(new Vector3d(4, 0, 0), 1.0);
            cav.ReverseOrientation(false);
            MeshEditor.Append(m, cav);
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, Similarity.ByName(name)), null));
        }

        static DMesh3 Cuboids(params (Vector3d c, double half, bool inward)[] parts)
        {
            DMesh3 m = new DMesh3();
            foreach (var part in parts) {
                DMesh3 b = Box(part.c, part.half);
                if (part.inward) b.ReverseOrientation(false);
                MeshEditor.Append(m, b);
            }
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TwoShellsThatAreEachMostlyInsideTheOther_AreCrossing_TheSameForTheMirror(string name)
        {
            // an outward cube of half size 3 at x = 1.9 and an inward one at x = 2.4: each holds most of the other's surface, so neither encloses the other: they stand
            // alone, and the mirror (the orientations swapped) gives the mirror result, not a difference in one and a union in the other
            Similarity sim = Similarity.ByName(name);
            DMesh3 a = Cuboids((new Vector3d(1.9, 0.3, 0), 3.0, false), (new Vector3d(2.4, 0.1, 0), 3.0, true));
            DMesh3 b = Cuboids((new Vector3d(1.9, 0.3, 0), 3.0, true), (new Vector3d(2.4, 0.1, 0), 3.0, false));
            var fa = MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(a, sim), null);
            var fb = MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(b, sim), null);
            // each stands alone: the inward one is the one that is reversed (the first box has the triangles 0..11)
            Assert.Equal(1, fa.Count);
            Assert.Equal(1, fb.Count);
            Assert.True(fa[0].All(t => t >= 12), "the inward second box is reversed");
            Assert.True(fb[0].All(t => t < 12), "the inward first box is reversed");
        }

        [Fact]
        public void TwoShellsThatAreEachMostlyInsideTheOther_RepairToTheSameVolume_InBothOrientations_AndAreNotRefused()
        {
            DMesh3 a = Cuboids((new Vector3d(1.9, 0.3, 0), 3.0, false), (new Vector3d(2.4, 0.1, 0), 3.0, true));
            DMesh3 b = Cuboids((new Vector3d(1.9, 0.3, 0), 3.0, true), (new Vector3d(2.4, 0.1, 0), 3.0, false));
            var ra = new MeshRobustRepair(a); Assert.True(ra.Apply(), ra.ResultReason);
            var rb = new MeshRobustRepair(b); Assert.True(rb.Apply(), rb.ResultReason);
            double va = MeshMeasurements.VolumeArea(ra.Mesh, ra.Mesh.TriangleIndices(), ra.Mesh.GetVertex).x, vb = MeshMeasurements.VolumeArea(rb.Mesh, rb.Mesh.TriangleIndices(), rb.Mesh.GetVertex).x;
            Assert.Equal(va, vb, 6);
            // (the union: 2 * 216 - 5.5 * 5.8 * 6)
            Assert.Equal(432 - 5.5 * 5.8 * 6, va, 2);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ra.Mesh));
        }

        [Theory]
        [InlineData(40)]
        [InlineData(160)]
        public void ABodyWithManyCavities_BuildsOneTree_NotOnePerCavity(int n)
        {
            // work bound: the cavities are inside the body and each one's box lies in it, but the body's overlap list holds them all: no tree is built for a cavity
            // (its box cannot hold half of the body's surface), and the surface test is made last, so the number of trees does not grow with n
            DMesh3 m = Box(Vector3d.Zero, 50.0);
            for (int k = 0; k < n; ++k) {
                DMesh3 c = Box(new Vector3d(-45 + 90.0 * (k % 20) / 20, -45 + 90.0 * ((k / 20) % 20) / 20, -40 + 5.0 * (k / 400)), 0.5);
                c.ReverseOrientation(false);
                MeshEditor.Append(m, c);
            }
            MeshPostRepairCleanup.ContainerTreesBuilt = 0;
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
            Assert.InRange(MeshPostRepairCleanup.ContainerTreesBuilt, 1, 2);
            Assert.True(MeshPostRepairCleanup.ContainerTreesBuilt <= 2, $"{MeshPostRepairCleanup.ContainerTreesBuilt} trees for {n} cavities");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACavityThatFillsTheBodyAndTouchesOneWall_IsACavity_InEveryFrame(string name)
        {
            // a cavity of half size 5 - 1e-5 at (1e-5, 0, 0) in a body of half size 5: its box lies in the body's, one wall touches, the other five are 2e-5 thick. The body's
            // surface lies mostly inside the cavity too (below the depth of the samples), but the cavity is in the box of the body, so it is a cavity, not a crossing part
            // (found on corpus model 42322; the mutual test must not apply to the enclosing candidates)
            DMesh3 m = Box(Vector3d.Zero, 5.0);
            DMesh3 c = Box(new Vector3d(1e-5, 0, 0), 5.0 - 1e-5);
            c.ReverseOrientation(false);
            MeshEditor.Append(m, c);
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, Similarity.ByName(name)), null));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACavityMostlyInsideTheBody_ButBelowTheThreshold_IsNotFlipped_InEveryFrame(string name)
        {
            // an inward cube of half size 1 at x = 4.85 pokes 0.85 out of a body of half size 5: 57.5 % of its surface lies inside, more than half, so it is a cavity (the
            // share must exceed 0.5, not 0.6)
            DMesh3 m = InwardIn(Fine(Box(new Vector3d(4.85, 0, 0), 1.0)), 5.0);
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, Similarity.ByName(name)), null));
        }

        [Fact]
        public void CavitiesPokingThroughTheWall_BuildNoTreePerCavity()
        {
            // cavities whose box pokes out of the body's (they are no candidates) and most of whose surface lies in the body's box: the box share is tested first,
            // so only the body's tree is built, one for all of them
            foreach (int n in new[] { 30, 120 }) {
                DMesh3 m = Box(Vector3d.Zero, 50.0);
                for (int k = 0; k < n; ++k) {
                    DMesh3 c = Box(new Vector3d(49.9, -45 + 90.0 * (k % 20) / 20, -45 + 90.0 * (k / 20) / 20), 0.3);
                    c.ReverseOrientation(false);
                    MeshEditor.Append(m, c);
                }
                MeshPostRepairCleanup.ContainerTreesBuilt = 0;
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
                Assert.Equal(1, MeshPostRepairCleanup.ContainerTreesBuilt);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AClosedFlatBox_InAnInsideOutBody_IsNotReversedWithIt(string name)
        {
            // a closed box of zero thickness has volume 0, no orientation: it is no outward cavity of the inside-out body (the flag needs a positive volume), only the body is reversed
            DMesh3 m = Box(Vector3d.Zero, 5.0);
            m.ReverseOrientation(false);
            var flat = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0)), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(m, flat);
            Assert.Single(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, Similarity.ByName(name)), null));
        }

        [Fact]
        public void TouchingCavities_BuildNoTreePerCavity()
        {
            // cavities that touch the body's wall from inside: the mutual test is made on boxes first, so no tree is built for them either (and at least the body's is built)
            foreach (int n in new[] { 30, 120 }) {
                DMesh3 m = Box(Vector3d.Zero, 50.0);
                for (int k = 0; k < n; ++k) {
                    DMesh3 c = Box(new Vector3d(49.5, -45 + 90.0 * (k % 20) / 20, -45 + 90.0 * (k / 20) / 20), 0.5);
                    c.ReverseOrientation(false);
                    MeshEditor.Append(m, c);
                }
                MeshPostRepairCleanup.ContainerTreesBuilt = 0;
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
                Assert.InRange(MeshPostRepairCleanup.ContainerTreesBuilt, 1, 2);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACubeMostlyInTheBoxOfASphere_ButMostlyOutsideIt_StandsAlone_InEveryFrame(string name)
        {
            // the cube pokes out of the box of the sphere (so it is no candidate), most of its surface lies inside that box (the box test passes) but most of it
            // outside the sphere itself, in the corner of the box: it is no cavity of the sphere, it stands alone and is reversed
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 5, EdgeVertices = 16 }.Generate().MakeDMesh();
            DMesh3 c = Box(new Vector3d(3.4, 3.4, 4.4), 1.0);
            c.ReverseOrientation(false);
            MeshEditor.Append(m, c);
            Assert.Single(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, Similarity.ByName(name)), null));
        }

        [Theory]
        [MemberData(nameof(CrossingBarCases))]
        public void CrossingBar_FlipsAndRepair_AreTheSameInEveryFrame(string name, bool bodyInward, bool voidInward, bool barInward, double barCenterX)
        {
            // the bar crosses the wall of the body (its surface meets the body's): it has no nesting in the body, whichever way the vote of the samples inside the
            // body falls in a rotated frame (about half of the bar is inside): the shells that are flipped and the volume of the repair do not depend on the frame
            Similarity sim = Similarity.ByName(name);
            DMesh3 m = CrossingBarScene(bodyInward, voidInward, barInward, barCenterX);
            DMesh3 t = Invariance.Transformed(m, sim);
            var fa = MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Length).OrderBy(x => x).ToList();
            var fb = MeshPostRepairCleanup.OrientationFlips(t, null).Select(c => c.Length).OrderBy(x => x).ToList();
            Assert.Equal(fa, fb);
            var a = new MeshRobustRepair(new DMesh3(m)); bool okA = a.Apply();
            double scale = Vol(t) / Vol(m);       // (before the repair, which works in place on the mesh it gets)
            var b = new MeshRobustRepair(new DMesh3(t)); bool okB = b.Apply();
            Assert.Equal(okA, okB);
            Assert.Equal(a.ResultPath, b.ResultPath);
            double va = MeshMeasurements.VolumeArea(a.Mesh, a.Mesh.TriangleIndices(), a.Mesh.GetVertex).x, vb = MeshMeasurements.VolumeArea(b.Mesh, b.Mesh.TriangleIndices(), b.Mesh.GetVertex).x;
            // (the volume scales with the frame: the input's ratio brings it back)
            Assert.True(Math.Abs(va - vb / scale) < 1e-4 * Math.Abs(va), $"{name}: volume {va} against {vb / scale}");
            if (sim.IsExact)
                Assert.Equal(a.Mesh.TriangleCount, b.Mesh.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SmallCavity_Repair_IsTheSameInEveryFrame(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 m = CavityScene(false, false);
            var a = new MeshRobustRepair(new DMesh3(m)); bool okA = a.Apply();
            DMesh3 t = Invariance.Transformed(m, sim);
            double scale = Vol(t) / Vol(m);       // (before the repair, which works in place on the mesh it gets)
            var b = new MeshRobustRepair(new DMesh3(t)); bool okB = b.Apply();
            Assert.Equal(okA, okB);
            Assert.Equal(a.ResultPath, b.ResultPath);
            var ca = new MeshConnectedComponents(a.Mesh); ca.FindConnectedT();
            var cb = new MeshConnectedComponents(b.Mesh); cb.FindConnectedT();
            Assert.Equal(ca.Count, cb.Count);
            double va = MeshMeasurements.VolumeArea(a.Mesh, a.Mesh.TriangleIndices(), a.Mesh.GetVertex).x, vb = MeshMeasurements.VolumeArea(b.Mesh, b.Mesh.TriangleIndices(), b.Mesh.GetVertex).x;
            // (the volume scales with the frame: the input's ratio brings it back)
            Assert.True(Math.Abs(va - vb / scale) < 1e-4 * Math.Abs(va), $"{name}: volume {va} against {vb / scale}");
            if (sim.IsExact)
                Assert.Equal(a.Mesh.TriangleCount, b.Mesh.TriangleCount);
        }

        static bool OrientedByInput(DMesh3 m)
        {
            var r = new MeshRobustRepair(new DMesh3(m));
            r.Apply();
            return r.PhaseMilliseconds.ContainsKey("repair_orient");
        }

        static DMesh3 Bar(Vector3d at)
        {
            // (a bar through the wall of the body at the origin: the input is not clean, so that the repair stage and its checks run instead of the pass-through)
            return new TrivialBox3Generator { Box = new Box3d(at, new Vector3d(1.5, 0.3, 0.3)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        [Fact]
        public void OrientationByTheInput_RunsOnlyForAnInwardClosedPartNextToAnotherPart()
        {
            // the gate of the repair result's orientation by the input (the phase repair_orient): the cavity scenes pass it, ...
            Assert.True(OrientedByInput(CavityScene(false, false)));
            Assert.True(OrientedByInput(CavityScene(false, true)));
            // ... an outward body with a crossing bar and a second outward box do not (no inward part) ...
            DMesh3 two = Box(new Vector3d(0, 0, 0), 5.0);
            MeshEditor.Append(two, Bar(new Vector3d(5, 0, 0)));
            MeshEditor.Append(two, Box(new Vector3d(0, 20, 0), 1.0));
            Assert.False(OrientedByInput(two));
            // ... nor an inward part that is not closed (an open box with a missing triangle, reversed) next to them
            DMesh3 open = Box(new Vector3d(0, 20, 0), 1.0);
            open.RemoveTriangle(open.TriangleIndices().First());
            open.ReverseOrientation(false);
            DMesh3 mixed = Box(new Vector3d(0, 0, 0), 5.0);
            MeshEditor.Append(mixed, Bar(new Vector3d(5, 0, 0)));
            MeshEditor.Append(mixed, open);
            Assert.False(OrientedByInput(mixed));
            // ... nor a single defective inward box (a corner pushed through the opposite face: the part has no other part next to it)
            DMesh3 single = Box(new Vector3d(0, 0, 0), 5.0);
            int corner = single.VertexIndices().OrderBy(v => single.GetVertex(v).x + single.GetVertex(v).y + single.GetVertex(v).z).First();
            single.SetVertex(corner, new Vector3d(7, 6, 6.5));
            single.ReverseOrientation(false);
            Assert.False(OrientedByInput(single));
        }

        [Fact]
        public void MinVolumeIoU_One_StillMergesAnInnerShellBelowHalf()
        {
            // the bound is min(MinVolumeIoU, 0.5) up to 1: only a value above 1 refuses every outward shell inside an outward one
            var r = new MeshRobustRepair(new DMesh3(Scene(false, In(0.5)))) { MinVolumeIoU = 1.0 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            var above = new MeshRobustRepair(new DMesh3(Scene(false, In(0.5)))) { MinVolumeIoU = 1.0000001 };
            Assert.False(above.Apply());
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, above.ResultReason);
        }

        [Fact]
        public void JustBelowHalf_Merges_JustAbove_IsRefused()
        {
            // the readings' IoU is 1 - (inner / outer): the inner cube of half size 0.79 is 49.3 %, 0.80 is 51.2 %
            Assert.Equal("", Repair(Scene(false, In(0.79))).ResultReason);
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, Repair(Scene(false, In(0.80))).ResultReason);
        }

        [Fact]
        public void SmallIdenticalInnerShells_Merge_AndAreCounted()
        {
            // (the analogue of 46647, 46648, 59375 and 72323: an outer shell with six equal small shells inside it, each a fraction of a percent)
            var inner = new List<(double, bool, Vector3d)>();
            for (int i = 0; i < 6; i++)
                inner.Add((0.1, false, new Vector3d(0.4 + 0.24 * i, 1, 1)));
            DMesh3 m = Scene(false, inner.ToArray());
            Assert.Equal(0, Flips(m));
            Assert.Equal(6, MeshRepairMetrics.ComponentsFlippedByNesting(m));
            MeshRobustRepair r = Repair(m);
            Assert.Equal("", r.ResultReason);
            Assert.Equal(6, r.ComponentsFlippedByNesting);
            Assert.True(r.ResultVolumeIoU >= 0.99, "" + r.ResultVolumeIoU);
            // the result is the solid cube, not a cube with six voids: the volume of what the result encloses
            Assert.Equal(8.0, SolidVolume(r.Mesh), 1);
        }

        [Fact]
        public void InwardInInward_SmallInnerShell_IsTheUnion()
        {
            // (the repro of #2609, both inward: the silent cavity before)
            DMesh3 m = Scene(true, In(0.5, true));
            var s = new MeshWindingNumberSolidify(new DMesh3(m)) { GridResolution = 24, Adaptive = true };
            Assert.True(s.Compute());
            Assert.Equal(1, s.ComponentsFlippedByNesting);
            Assert.Equal(8.0, Invariance.Volume(s.Result), 1);
            MeshRobustRepair r = Repair(m);
            Assert.Equal("", r.ResultReason);
            Assert.Equal(8.0, SolidVolume(r.Mesh), 1);
        }

        [Fact]
        public void RealCavity_AndTheCavityOfAnInvertedBody_StayHollow()
        {
            foreach (DMesh3 m in new[] { Scene(false, In(0.5, true)), Scene(true, In(0.5, false)) }) {
                var s = new MeshWindingNumberSolidify(new DMesh3(m)) { GridResolution = 24, Adaptive = true };
                Assert.True(s.Compute());
                Assert.Equal(0, s.ComponentsFlippedByNesting);
                Assert.Equal(7.0, Invariance.Volume(s.Result), 1);
                Assert.Equal(7.0, SolidVolume(Repair(m).Mesh), 1);
            }
        }

        [Fact]
        public void OutwardShellInsideInwardShellOfAnOpenBody_StillTheOpenBodyRule()
        {
            // an inward shell inside a nearly closed open outward body stays a cavity of it (the exemption of OpenBodies.Encloses is kept for the rule)
            DMesh3 m = Box(new Vector3d(1, 1, 1), 1.0);
            m.RemoveTriangle(0);
            DMesh3 n = Box(new Vector3d(1, 1, 1), 0.5);
            n.ReverseOrientation(false);
            MeshEditor.Append(m, n);
            Assert.Equal(0, Flips(m));
        }

        // ---- invariance, reuse, determinism ----

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_OfTheRuleAndTheRepair(string name)
        {
            Similarity sim = Similarity.ByName(name);
            foreach (DMesh3 m in new[] { Scene(false, In(0.5)), Scene(true, In(0.5, true)), Scene(false, In(0.9)), Scene(true, In(0.5, false)) }) {
                DMesh3 t = Invariance.Transformed(m, sim);
                Assert.Equal(Flips(m), Flips(t));
                Assert.Equal(MeshRepairMetrics.ComponentsFlippedByNesting(m), MeshRepairMetrics.ComponentsFlippedByNesting(t));
                MeshRobustRepair a = Repair(m), b = Repair(t);
                Assert.Equal(a.ResultReason, b.ResultReason);
                Assert.Equal(a.ComponentsFlippedByNesting, b.ComponentsFlippedByNesting);
                if (sim.IsExact && a.Mesh.TriangleCount > 0)
                    Assert.Equal("", Invariance.Difference(a.Mesh, Invariance.MappedBack(b.Mesh, sim)));
            }
        }

        [Fact]
        public void Repair_Reuse_SameResultTwice()
        {
            foreach (DMesh3 m in new[] { Scene(false, In(0.5)), Scene(false, In(0.9)), Scene(true, In(0.5, true)) }) {
                var r = new MeshRobustRepair(new DMesh3(m));
                bool a = r.Apply();
                string reason = r.ResultReason;
                int n = r.ComponentsFlippedByNesting;
                r.Mesh = new DMesh3(m);
                bool b = r.Apply();
                Assert.Equal(a, b);
                Assert.Equal(reason, r.ResultReason);
                Assert.Equal(n, r.ComponentsFlippedByNesting);
            }
        }

        [Fact]
        public void Flips_ParallelEqualsSerial_AndRepeatable()
        {
            DMesh3 m = Scene(false, In(0.3), In(0.5), In(0.7, true));
            var first = MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Length).ToList();
            Assert.Equal(first, MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Length).ToList());
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal(first, MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Length).ToList());
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }
    }
}

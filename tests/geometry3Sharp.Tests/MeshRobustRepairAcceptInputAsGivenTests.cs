using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2429: MeshRobustRepair.AcceptInputAsGiven: a result that differs from the welded, re-oriented reading of the input is accepted if it
    /// agrees with the input as given, after every exact attempt has failed against the reading, unless it lacks a part or fills a cavity
    /// </summary>
    public class MeshRobustRepairAcceptInputAsGivenTests
    {
        static DMesh3 Box(double cx, double halfExtent)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(cx, 0, 0), new Vector3d(halfExtent, halfExtent, halfExtent)) }.Generate().MakeDMesh();
        }

        static DMesh3 Without(DMesh3 m, params int[] triangles)
        {
            var r = new DMesh3(m);
            foreach (int t in triangles)
                r.RemoveTriangle(t);
            return new DMesh3(r, true);
        }

        // (copy: a little away from the triangle, also in a rounded frame; copies that are equal bit for bit are dropped before the input is read)
        static void AppendLoose(DMesh3 to, DMesh3 from, int t, bool copy = false)
        {
            Index3i tri = from.GetTriangle(t);
            double f = copy ? 1 + 1.0 / (1 << 14) : 1;
            to.AppendTriangle(to.AppendVertex(f * from.GetVertex(tri.a)), to.AppendVertex(f * from.GetVertex(tri.b)), to.AppendVertex(f * from.GetVertex(tri.c)));
        }

        // a box of volume 8 without two of its triangles, and with two others modelled twice: the reading of the input drops the copies, which moves
        // the surface of its winding number solid at the holes (IoU with the box at most 0.982 in every frame, as given at least 0.994)
        internal static DMesh3 OpenBoxWithDoubledTriangles()
        {
            DMesh3 box = Box(0, 1);
            DMesh3 m = Without(box, 0, 11);
            AppendLoose(m, box, 9, true);
            AppendLoose(m, box, 10, true);
            return m;
        }

        // a closed soup box and, touching it, an inside-out box without two triangles, both of volume 1
        static DMesh3 BoxBesideAnInsideOutOpenBox()
        {
            DMesh3 open = Box(1, 0.5);
            open.ReverseOrientation();
            DMesh3 m = Without(open, 1, 4);
            DMesh3 closed = Box(0, 0.5);
            foreach (int t in closed.TriangleIndices())
                AppendLoose(m, closed, t);
            return m;
        }

        // the given volume, clean and closed
        static void AssertSolid(MeshRobustRepair r, double volume)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal(volume, Invariance.Volume(r.Mesh), 9);
        }

        [Fact]
        public void AResultThatAgreesOnlyWithTheInputAsGiven_IsAccepted()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            var on = new MeshRobustRepair(new DMesh3(input));
            Assert.True(on.AcceptInputAsGiven);
            Assert.False(on.RawInputReference);
            Assert.True(on.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, on.ResultPath);
            Assert.Equal("", on.FallbackReason);
            AssertSolid(on, 8);
            Assert.InRange(on.RepairVolumeIoU, 0.99, 1);
            Assert.True(on.AcceptedAsGiven);
            Assert.False(on.UsedSolidify || on.UsedExactResolve || on.UsedInput);
            // the last check was that against the input as given, not the reading (two triangles less)
            Assert.Equal(input.TriangleCount, on.VolumeReferenceTriangles);

            // off, only the reading counts: the exact box is refused, the solidified one is too small
            var off = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = false };
            Assert.True(off.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            Assert.False(off.AcceptedAsGiven);
            Assert.Equal("volume differs from the input", off.FallbackReason);
            Assert.InRange(Invariance.Volume(off.Mesh), 7, 7.97);
        }

        [Fact]
        public void EveryFrame_TheSamePathAndSolid_Pow2ScalesBitForBit()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim));
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.ResultPath == MeshRobustRepair.ResultPaths.Repair, sim.Name + ": " + r.ResultPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.Equal(8, Invariance.Volume(back), 5);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Fact]
        public void AResultThatLacksAnInsideOutOpenPart_IsRefusedAsBefore()
        {
            // as given, the inside-out box has no solid, so the closed box alone (the exact result) agrees with the input as given; the reading has both.
            DMesh3 input = BoxBesideAnInsideOutOpenBox();
            foreach (double scale in new[] { 1.0, 1024.0, System.Math.Pow(2, 350) }) {
                DMesh3 m = new DMesh3(input);
                MeshTransforms.Scale(m, scale);
                var on = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = 64 };
                var off = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = 64, AcceptInputAsGiven = false };
                Assert.True(on.Apply());
                Assert.True(off.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, on.ResultPath);
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
                MeshTransforms.Scale(on.Mesh, 1 / scale);
                Assert.True(Invariance.Volume(on.Mesh) > 1.7, "both boxes: " + Invariance.Volume(on.Mesh));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            }
        }

        [Fact]
        public void InsideOutParts_ACavityOrAKeptPartIsNotALoss()
        {
            DMesh3 closed = Box(0, 0.5), open = Without(Box(1, 0.5), 1, 4);
            DMesh3 insideOut = new DMesh3(open);
            insideOut.ReverseOrientation();
            DMesh3 given = new DMesh3(closed), reading = new DMesh3(closed);
            MeshEditor.Append(given, insideOut);
            MeshEditor.Append(reading, open);
            DMesh3 both = new DMesh3(closed);
            MeshEditor.Append(both, Box(1, 0.5));
            // (also where the volumes of the parts overflow or underflow)
            foreach (double scale in new[] { 1, System.Math.Pow(2, 600), System.Math.Pow(2, -600) }) {
                MeshRepairMetrics.SolidReference Solid(DMesh3 mesh)
                {
                    var scaled = new DMesh3(mesh);
                    MeshTransforms.Scale(scaled, scale);
                    return MeshRepairMetrics.SolidReference.Unoriented(scaled);
                }
                bool Loses(DMesh3 readingMesh, DMesh3 result) => MeshRepairMetrics.LosesInsideOutParts(Solid(readingMesh), Solid(given), Solid(result), 0.01);
                Assert.True(Loses(reading, closed), "the part is lost");
                Assert.False(Loses(reading, both), "the part is kept");
                Assert.False(Loses(closed, closed), "the reading has no solid there, eg a cavity");
            }
        }

        [Fact]
        public void AResultThatDiffersFromBothReadings_IsStillRefused()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            // (a box that is too small, and one that is too large)
            foreach (double halfExtent in new[] { 0.8, 1.2 }) {
                var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, halfExtent), SolidifyResolution = 64 };
                Assert.True(r.Apply());
                Assert.Equal("volume differs from the input", r.FallbackReason);
                Assert.NotEqual(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            }
        }

        static MeshRepairMetrics.SolidReference Solid(params DMesh3[] parts)
        {
            var m = new DMesh3(parts[0]);
            foreach (DMesh3 p in parts.Skip(1))
                MeshEditor.Append(m, p);
            return MeshRepairMetrics.SolidReference.Unoriented(m);
        }

        static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }

        [Fact]
        public void APartWithFacesBothWays_IsNotLost()
        {
            // review of PR 3303: a closed box of volume 1 and, apart from it, a sphere (0.465) without every third triangle, every second one reversed: as
            // given the sphere has a winding number near 0, so the box alone agrees with the input as given
            var input = new DMesh3();
            DMesh3 box = Box(0, 0.5), sphere = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 4 }.Generate().MakeDMesh();
            if (Invariance.Volume(sphere) < 0)
                sphere.ReverseOrientation();
            MeshTransforms.Translate(sphere, new Vector3d(1.1, 0, 0));
            DMesh3 reversed = Reversed(sphere);
            foreach (int t in box.TriangleIndices())
                AppendLoose(input, box, t);
            foreach (int t in sphere.TriangleIndices())
                if (t % 3 != 2)
                    AppendLoose(input, t % 2 == 1 ? reversed : sphere, t);
            var r = new MeshRobustRepair(input);
            Assert.True(r.Apply());
            Assert.True(Invariance.Volume(r.Mesh) > 1.4, "the sphere is lost: " + Invariance.Volume(r.Mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        [Fact]
        public void ACavityWhoseWallHasFacesBothWays_IsNotFilled()
        {
            // a closed box with a cavity of 0.216 of its volume, 8 of the wall's 48 faces reversed and a few missing: as given the wall has a winding number
            // far from -1, so a filled box agrees with the input as given
            DMesh3 outer = Box(0, 1);
            DMesh3 wall = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.6, 0.6, 0.6)), EdgeVertices = 1 }.Generate().MakeDMesh();
            if (Invariance.Volume(wall) > 0)
                wall.ReverseOrientation();
            DMesh3 outward = Reversed(wall);
            var input = new DMesh3(outer);
            foreach (int t in wall.TriangleIndices())
                if (t % 11 != 5)
                    AppendLoose(input, t % 5 < 2 ? outward : wall, t);
            // the repair stage gives the filled box
            var on = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, 1), SolidifyResolution = 64, PassThroughCleanParts = false };
            Assert.True(on.Apply());
            Assert.False(on.AcceptedAsGiven);
            Assert.InRange(Invariance.Volume(on.Mesh), 5.5, 7.2);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
        }

        // where the open box lacks triangles: the winding number of the reading, which drops the doubled ones too, does not say there whether the box is solid
        static DMesh3 SmallBoxAtTheHole()
        {
            DMesh3 m = Box(0, 0.1);
            MeshTransforms.Translate(m, new Vector3d(-0.8, 0.8, -0.8));
            return m;
        }

        // the open box of volume 8 with a small cavity (0.1 % of it) whose wall lacks a triangle; crossed: and a closed box across one of its faces
        static DMesh3 OpenBoxWithASmallCavity(bool crossed)
        {
            DMesh3 m = OpenBoxWithDoubledTriangles();
            DMesh3 wall = Without(Reversed(SmallBoxAtTheHole()), 3);
            MeshEditor.Append(m, wall);
            if (crossed)
                MeshEditor.Append(m, Box(1, 0.3));
            return m;
        }

        [Theory]
        [InlineData(false, 8 - 0.008)]
        [InlineData(true, 8 + 0.108 - 0.008)]
        public void ASmallCavityWithAHoleInItsWall_IsKept(bool crossed, double volume)
        {
            // the repair stage closes the wall and turns it outward, and 0.1 % of the volume is below what the volume check sees
            DMesh3 input = OpenBoxWithASmallCavity(crossed), first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim));
                for (int run = 0; run < (first == null ? 2 : 1); ++run) {
                    r.Mesh = Invariance.Transformed(input, sim);
                    Assert.True(r.Apply(), sim.Name);
                    Assert.True(r.AcceptedAsGiven, sim.Name);
                    Assert.Equal(crossed ? MeshRobustRepair.ResultPaths.ExactResolve : MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                    DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                    Assert.True(System.Math.Abs(Invariance.Volume(back) - volume) < 1e-5, sim.Name + ": " + Invariance.Volume(back));
                    if (sim.IsExact) {
                        first = first ?? back;
                        Assert.Equal("", Invariance.Difference(first, back));
                    }
                }
            }
        }

        [Fact]
        public void ACavityThatTheRepairTurnedOutward_IsResolvedAgainAsTheInputHasIt()
        {
            // the parts of the repaired mesh cross, so the wall is merged into the body by the exact resolve: turning the result is too late, the repaired mesh
            // is turned and resolved again
            DMesh3 repaired = Box(0, 1);
            MeshEditor.Append(repaired, SmallBoxAtTheHole());
            MeshEditor.Append(repaired, Box(1, 0.3));
            var r = new MeshRobustRepair(OpenBoxWithASmallCavity(true)) { RepairF = (m) => new DMesh3(repaired) };
            Assert.True(r.Apply());
            Assert.True(r.AcceptedAsGiven);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            AssertSolid(r, 8 + 0.108 - 0.008);
        }

        [Fact]
        public void ACandidateOrientedByTheInputAsGivenAndRefused_LeavesTheOutputsOfTheAttemptsBefore()
        {
            // the repair stage gives a body that is too small, the closed wall of the cavity outward in it: resolved again with the wall inward, it is refused too
            DMesh3 input = OpenBoxWithASmallCavity(true);
            MeshRobustRepair Run(bool on)
            {
                var repaired = Box(-0.1, 0.89);
                MeshEditor.Append(repaired, SmallBoxAtTheHole());
                MeshEditor.Append(repaired, Box(0.8, 0.3));
                var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => repaired, AcceptInputAsGiven = on, SolidifyResolution = 32 };
                Assert.True(r.Apply());
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.False(with.AcceptedAsGiven);
            Assert.True(with.ExactResolveRoundsUsed > without.ExactResolveRoundsUsed, "resolved again");
            Assert.Equal(without.ExactResolveReason, with.ExactResolveReason);
            Assert.Equal(without.FallbackReason, with.FallbackReason);
            Assert.Equal(without.RepairVolumeIoU, with.RepairVolumeIoU);
            Assert.Equal(Invariance.Volume(without.ExactResolveRounding.Mesh), Invariance.Volume(with.ExactResolveRounding.Mesh));
            Assert.Equal(without.ThinComponentsRemoved, with.ThinComponentsRemoved);
            Assert.Equal(without.ResultPath, with.ResultPath);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        // a box as loose triangles, 6 of 108 missing and 9 modelled twice, around an intact round cavity
        static DMesh3 LooseBoxAroundACavity(out double volume)
        {
            var grid = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 4, NoSharedVertices = false };
            DMesh3 box = grid.Generate().MakeDMesh(), wall = new Sphere3Generator_NormalizedCube() { Radius = 0.2, EdgeVertices = 3 }.Generate().MakeDMesh(), input = new DMesh3();
            if (Invariance.Volume(box) < 0)
                box.ReverseOrientation();
            if (Invariance.Volume(wall) > 0)
                wall.ReverseOrientation();
            int[] missing = { 2, 4, 11, 59, 68, 96 }, doubled = { 0, 1, 54, 62, 71, 72, 76, 89, 103 };
            foreach (int t in box.TriangleIndices().Except(missing)) {
                AppendLoose(input, box, t);
                if (doubled.Contains(t))
                    AppendLoose(input, box, t, true);
            }
            MeshEditor.Append(input, wall);
            volume = 8 + Invariance.Volume(wall);
            return input;
        }

        [Fact]
        public void ALooseBoxWithHolesAndCopies_KeepsItsCavity()
        {
            DMesh3 input = LooseBoxAroundACavity(out double volume), first = null;
            foreach (Similarity sim in Similarity.All().Where(s => s.IsExact)) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim)) { SolidifyResolution = 32 };
                Assert.True(r.Apply(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.True(r.Mesh.IsClosed());
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.Equal(volume, Invariance.Volume(back), 2);      // (the copies lie 6e-5 away)
                first = first ?? back;
                Assert.Equal("", Invariance.Difference(first, back));
            }
        }

        [Fact]
        public void ACandidateTurnedTheWrongWayAndRefused_LeavesTheRoundingOfTheAttemptBefore()
        {
            // no result has RepairVolumeIoU above MinVolumeIoU here
            DMesh3 input = OpenBoxWithASmallCavity(true);
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = on, MinVolumeIoU = 0.99999, SolidifyResolution = 32 };
                r.Apply();
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.False(with.AcceptedAsGiven);
            Assert.True(with.ExactResolveRoundsUsed > without.ExactResolveRoundsUsed, "resolved again");
            Assert.Equal(Invariance.Volume(without.ExactResolveRounding.Mesh), Invariance.Volume(with.ExactResolveRounding.Mesh));
        }

        // the repair stage's result for OpenBoxWithASmallCavity(true), with the wall of the cavity outward and a sheet of two sides, which has no volume and is dropped by the resolve
        static DMesh3 RepairedWithAFlatPart()
        {
            DMesh3 m = Box(0, 1);
            MeshEditor.Append(m, SmallBoxAtTheHole());
            MeshEditor.Append(m, Box(1, 0.3));
            int a = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.1)), b = m.AppendVertex(new Vector3d(0.1, -0.5, 0.1));
            int c = m.AppendVertex(new Vector3d(0.1, 0.5, 0.1)), d = m.AppendVertex(new Vector3d(-0.5, 0.5, 0.1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            m.AppendTriangle(b, a, d);
            m.AppendTriangle(b, d, c);
            return m;
        }

        [Fact]
        public void TheAreaOfThePartsDroppedByTheSecondResolve_IsInTheUnitsOfTheInput()
        {
            // (the repair works on the input scaled into its own frame)
            foreach (double scale in new[] { 1.0, 1.0 / 1024, 1024 }) {
                DMesh3 input = OpenBoxWithASmallCavity(true);
                int a = input.AppendVertex(new Vector3d(-0.5, -0.5, 0.1)), b = input.AppendVertex(new Vector3d(0.5, -0.5, 0.1));
                int c = input.AppendVertex(new Vector3d(0.5, 0.5, 0.1)), d = input.AppendVertex(new Vector3d(-0.5, 0.5, 0.1));
                input.AppendTriangle(a, b, c);
                input.AppendTriangle(a, c, d);
                MeshTransforms.Scale(input, scale);
                var r = new MeshRobustRepair(input);
                Assert.True(r.Apply());
                Assert.True(r.AcceptedAsGiven);
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
                Assert.Equal(8 + 0.108 - 0.008, Invariance.Volume(r.Mesh) / (scale * scale * scale), 6);
                Assert.Equal(1, r.ThinComponentsRemoved);
                Assert.Equal(2, r.ThinComponentsArea / (scale * scale), 9);
            }
        }

        [Fact]
        public void ACandidateThatOnlyTheLastCheckRefuses_LeavesTheOutputsOfTheAttemptsBefore()
        {
            // a sheet apart that the repair stage lost: resolved again with the wall of the cavity inward the volume agrees, so that resolve sets its outputs, and the lost sheet refuses it
            DMesh3 input = OpenBoxWithASmallCavity(true);
            DMesh3 sheet = new TriangulatedPolygonGenerator() { Polygon = new GeneralPolygon2d(Polygon2d.MakeCircle(1, 12)) }.Generate().MakeDMesh();
            MeshTransforms.Translate(sheet, new Vector3d(6, 0, 0));
            MeshEditor.Append(input, sheet);
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = (m) => RepairedWithAFlatPart(), AcceptInputAsGiven = on, SolidifyResolution = 32 };
                r.Apply();
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.False(with.AcceptedAsGiven);
            Assert.True(with.ExactResolveRoundsUsed > without.ExactResolveRoundsUsed, "resolved again");
            Assert.Equal(without.RepairVolumeIoU, with.RepairVolumeIoU);
            Assert.Equal(without.ThinComponentsRemoved, with.ThinComponentsRemoved);
            Assert.Equal(without.ThinComponentsArea, with.ThinComponentsArea);
            Assert.Equal(Invariance.Volume(without.ExactResolveRounding.Mesh), Invariance.Volume(with.ExactResolveRounding.Mesh));
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        [Fact]
        public void LosesAPartOrCavity_JudgesEachPartByItsOwnSpace()
        {
            DMesh3 body = Box(0, 1), open = Without(Box(3, 0.2), 1, 4), wall = Reversed(Box(0, 0.4)), inner = Box(0.1, 0.3);
            MeshRepairMetrics.SolidReference reading = Solid(body, open);
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(reading, Solid(body)), "the small open part is lost (0.8 % of the solid)");
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(reading, Solid(body, Box(3, 0.2))), "kept");
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(reading, Solid(body, Box(3, 0.19))), "kept, a little smaller");
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, wall), Solid(body)), "the cavity is filled");
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, wall), Solid(body, wall)), "the cavity is kept");
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, inner), Solid(body)), "a part inside another has no space of its own");
            // a part that is 70 % inside the body: the 30 % that only it makes solid are lost
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, Box(0.92, 0.2)), Solid(body)));
            // the larger part lost, the smaller kept
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(reading, Solid(Box(3, 0.2))));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, Box(3, 0.0005)), Solid(body)), "a speck");
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, Box(3, 0.05)), Solid(body)), "a part of a twentieth of the body's size");
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(reading, Solid(body, Box(3, 0.14))), "about a third of the part is left");
            // a slab across its box fills about 2 % of it, so only some 40 of the 2048 samples lie in it
            double c = System.Math.Sqrt(0.5);
            DMesh3 slab = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(4, 0, 0), new Vector3d(c, 0, c), Vector3d.AxisY, new Vector3d(-c, 0, c), new Vector3d(1, 1, 0.01)) }.Generate().MakeDMesh();
            Assert.True(Invariance.Volume(slab) > 0);
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, slab), Solid(body)), "a slender slab");
            // two triangles in the body, facing inward: next to them the winding number of the pair is just below -1/2, which is no cavity (50272 and 1313550)
            DMesh3 face = Box(0.1, 0.2);
            DMesh3 sheet = Without(face, face.TriangleIndices().Skip(2).ToArray());
            var turned = new DMesh3(sheet);
            turned.ReverseOrientation();
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, sheet), Solid(body)));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, turned), Solid(body)));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(Box(3, 1), sheet), Solid(Box(3, 1))), "the same sheet outside");
            // a flat pyramid without its base, facing inward (winding number at most -0.63 under its tip): still no cavity
            var tent = new DMesh3();
            foreach (var q in new[] { new Vector3d(-0.5, -0.5, 0), new Vector3d(0.5, -0.5, 0), new Vector3d(0.5, 0.5, 0), new Vector3d(-0.5, 0.5, 0), new Vector3d(0, 0, 0.15) })
                tent.AppendVertex(q);
            for (int k = 0; k < 4; ++k)
                tent.AppendTriangle((k + 1) % 4, k, 4);
            Assert.True(Solid(tent).Tree.FastWindingNumber(new Vector3d(0, 0, 0.12)) < -0.5);
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(body, tent), Solid(body)));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(Solid(Box(3, 1), turned), Solid(Box(3, 1))));
        }

        [Fact]
        public void InsideOutParts_CountFromAWindingNumberOfMinusOneHalf_InTheShareOfTheWhole()
        {
            // an inside-out box without two of its faces (winding number -2/3 in the centre), or without four (-1/3)
            DMesh3 body = Box(0, 0.5), whole = Box(3, 0.5);
            int[] byFace = whole.TriangleIndices().OrderBy(t => whole.GetTriNormal(t).x).ThenBy(t => whole.GetTriNormal(t).y).ThenBy(t => whole.GetTriNormal(t).z).ToArray();
            MeshRepairMetrics.SolidReference reading = Solid(body, whole);
            bool Loses(int missing, double share, double extent = 0.5)
            {
                DMesh3 part = Box(3, extent);
                part.ReverseOrientation();
                return MeshRepairMetrics.LosesInsideOutParts(extent == 0.5 ? reading : Solid(body, Box(3, extent)), Solid(body, Without(part, byFace.Take(missing).ToArray())), Solid(body), share);
            }
            Assert.True(Loses(4, 0.25));
            Assert.False(Loses(8, 0.25));
            // a part of 0.8 % of the solid
            Assert.False(Loses(0, 0.05, 0.1));
        }

        [Fact]
        public void AnAttemptThatTheReadingAcceptsLater_ComesFirst()
        {
            // the repair stage gives a box that both refuse the reading's check, the exact resolve of the input passes it: the input as given is never asked,
            // so the calls that end in an exact result today are unchanged
            DMesh3 input = BoxSoup();
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, 0.5), AcceptInputAsGiven = on };
                Assert.True(r.Apply());
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, with.ResultPath);
            Assert.False(with.AcceptedAsGiven);
            Assert.Equal(without.VolumeCheckStats.Count, with.VolumeCheckStats.Count);
            Assert.Equal("volume differs from the input", with.FallbackReason);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
            Assert.Equal(8, Invariance.Volume(with.Mesh), 9);
        }

        // a closed box of volume 8, every triangle with its own vertices
        static DMesh3 BoxSoup()
        {
            DMesh3 box = Box(0, 1), soup = new DMesh3();
            foreach (int t in box.TriangleIndices())
                AppendLoose(soup, box, t);
            return soup;
        }

        [Fact]
        public void ALostClosedPart_IsAskedAgainstTheInputAsGiven_WithCheckLostComponents()
        {
            // a small closed box (0.1 % of the solid) beside the open box: the result without it agrees by volume. LosesAPartOrCavity sees it too, so only
            // the result counts here: the part is there with either setting
            DMesh3 input = OpenBoxWithDoubledTriangles();
            DMesh3 small = Box(1.5, 0.1);
            foreach (int t in small.TriangleIndices())
                AppendLoose(input, small, t);
            foreach (bool check in new[] { false, true }) {
                var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, 1), CheckLostComponents = check, SolidifyResolution = 64 };
                r.Apply();
                Assert.False(r.AcceptedAsGiven);
            }
        }

        [Fact]
        public void FlatSheetsAreLeftOutOfTheInputAsGiven()
        {
            // two flat sheets that cross each other through the top of the open box read as a solid wedge in the winding number of the input as given: left
            // out there, as in the reading, the box still agrees
            DMesh3 input = OpenBoxWithDoubledTriangles();
            foreach (double s in new[] { 1.0, -1.0 }) {
                int a = input.AppendVertex(new Vector3d(-0.8 * s, -0.9, 0.4)), b = input.AppendVertex(new Vector3d(-0.8 * s, 0.9, 0.4));
                int c = input.AppendVertex(new Vector3d(0.8 * s, 0.9, 2)), d = input.AppendVertex(new Vector3d(0.8 * s, -0.9, 2));
                input.AppendTriangle(a, b, c);
                input.AppendTriangle(a, c, d);
            }
            // (the sheets are a quarter of the surface: MaxLostSurfaceShare would refuse the box without them)
            var on = new MeshRobustRepair(input) { RepairF = (m) => Box(0, 1), MaxLostSurfaceShare = 1 };
            Assert.True(on.Apply());
            Assert.True(on.AcceptedAsGiven);
            AssertSolid(on, 8);
            Assert.Equal(12, on.VolumeReferenceTriangles);
        }

        [Fact]
        public void AResultThatPassesTheReading_IsNotComparedWithTheInputAsGiven()
        {
            // two overlapping boxes as a soup, one of its triangles twice: accepted by the reading, so one check and the same result with the option off
            DMesh3 input = new DMesh3();
            foreach (DMesh3 b in new[] { Box(0, 1), Box(0.7, 0.8) })
                foreach (int t in b.TriangleIndices())
                    AppendLoose(input, b, t);
            AppendLoose(input, Box(0, 1), 3, true);
            var on = new MeshRobustRepair(new DMesh3(input));
            var off = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = false };
            Assert.True(on.Apply());
            Assert.True(off.Apply());
            Assert.Equal(off.VolumeCheckStats.Count, on.VolumeCheckStats.Count);
            Assert.Equal(off.RepairVolumeIoU, on.RepairVolumeIoU);
            Assert.Equal(off.ResultPath, on.ResultPath);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
        }

        [Fact]
        public void WithoutAWeldedCopy_TheSameReferenceIsNotAskedTwice()
        {
            // a welded box: the reading is the input itself. The repair stage's half box is refused, and only the reading was asked
            var r = new MeshRobustRepair(Box(0, 1)) { RepairF = (m) => Box(0, 0.5), PassThroughCleanParts = false, ExactResolve = false, SolidifyResolution = 32 };
            Assert.True(r.Apply());
            Assert.Equal("volume differs from the input", r.FallbackReason);
            Assert.False(r.AcceptedAsGiven);
            Assert.Equal(r.VolumeChecksRun, r.VolumeCheckStats.Count);
        }

        [Fact]
        public void ARefusedResultOfTheCallBefore_IsNotUsed()
        {
            // the first call leaves a refused box (volume 1) and ends in an exact result; it would agree with the second input as given
            var r = new MeshRobustRepair(BoxSoup()) { RepairF = (m) => Box(0, 0.5), SolidifyResolution = 32 };
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            DMesh3 second = OpenBoxWithDoubledTriangles();
            MeshTransforms.Scale(second, 0.5);
            r.Mesh = second;
            r.RepairF = (m) => Box(0, 0.3);
            Assert.True(r.Apply());
            Assert.False(r.AcceptedAsGiven);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
        }

        [Fact]
        public void AnOpenSheetApart_ThatTheFinalCheckWouldMiss_KeepsTheFallback()
        {
            // a flat sheet (no solid) apart from the open box: the box alone agrees by volume, but Apply() would refuse it at the
            // end for the lost sheet; so it is not accepted here, and the outcome is that without the option
            DMesh3 input = OpenBoxWithDoubledTriangles();
            DMesh3 sheet = new TriangulatedPolygonGenerator() { Polygon = new GeneralPolygon2d(Polygon2d.MakeCircle(1, 12)) }.Generate().MakeDMesh();
            MeshTransforms.Translate(sheet, new Vector3d(6, 0, 0));
            MeshEditor.Append(input, sheet);
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = (m) => Box(0, 1), AcceptInputAsGiven = on, SolidifyResolution = 32 };
                r.Apply();
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.False(with.AcceptedAsGiven);
            Assert.Equal(without.ResultPath, with.ResultPath);
            Assert.Equal(without.ResultReason, with.ResultReason);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        static void AppendSoup(DMesh3 to, DMesh3 from)
        {
            foreach (int t in from.TriangleIndices())
                AppendLoose(to, from, t);
        }

        [Fact]
        public void AnAcceptedExactResult_ReportsItsOwnResolve()
        {
            // the open box and a closed one that crosses it: the exact resolve is refused by the reading, then accepted; a flat sheet in the box has no volume
            // once it is closed, is dropped before the resolve and reported
            DMesh3 input = OpenBoxWithDoubledTriangles();
            AppendSoup(input, Box(1.2, 0.5));
            int v = input.AppendVertex(new Vector3d(-0.5, -0.5, 0.1));
            input.AppendVertex(new Vector3d(0.5, -0.5, 0.1));
            input.AppendVertex(new Vector3d(0.5, 0.5, 0.1));
            input.AppendVertex(new Vector3d(-0.5, 0.5, 0.1));
            input.AppendTriangle(v, v + 1, v + 2);
            input.AppendTriangle(v, v + 2, v + 3);
            var on = new MeshRobustRepair(new DMesh3(input)) { MeasureResultVolumeIoU = true };
            Assert.True(on.Apply());
            Assert.True(on.AcceptedAsGiven);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            AssertSolid(on, 8 + 0.7);
            Assert.Equal("", on.ExactResolveReason);
            Assert.NotNull(on.ExactResolveRounding);
            Assert.Equal(1, on.ThinComponentsRemoved);
            // the IoU with the reading, which is what refused it
            Assert.InRange(on.ResultVolumeIoU, 0.9, 0.99);
            Assert.InRange(on.RepairVolumeIoU, 0.99, 1);
        }

        [Fact]
        public void InARepairPartByPart_OneAcceptedAsGiven_IsReported()
        {
            // two thin plates (MeshRobustRepairClusterRepairTests: refused as a whole, repaired one by one) and the open box
            DMesh3 box = OpenBoxWithDoubledTriangles();
            MeshTransforms.Translate(box, new Vector3d(100, 0, 0));
            DMesh3 input = MeshRobustRepairFarPartSolidifyTests.PlateScene(2);
            MeshEditor.Append(input, box);
            foreach (bool on in new[] { true, false }) {
                var r = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = on, ExactResolve = false, SolidifyResolution = 16 };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(3, r.ClusterCount);
                Assert.Equal(on, r.AcceptedAsGiven);
            }
        }

        [Fact]
        public void ReuseOfTheInstance_EqualsAFreshInstance()
        {
            DMesh3 a = OpenBoxWithDoubledTriangles(), b = BoxBesideAnInsideOutOpenBox();
            foreach (var pair in new[] { new[] { a, b }, new[] { b, a }, new[] { a, a } }) {
                var reused = new MeshRobustRepair(new DMesh3(pair[0]));
                Assert.True(reused.Apply());
                reused.Mesh = new DMesh3(pair[1]);
                Assert.True(reused.Apply());
                var fresh = new MeshRobustRepair(new DMesh3(pair[1]));
                Assert.True(fresh.Apply());
                Assert.Equal(fresh.ResultPath, reused.ResultPath);
                Assert.Equal(fresh.RepairVolumeIoU, reused.RepairVolumeIoU);
                Assert.Equal(fresh.AcceptedAsGiven, reused.AcceptedAsGiven);
                Assert.Equal("", Invariance.Difference(fresh.Mesh, reused.Mesh));
            }
        }
    }
}

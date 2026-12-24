using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The one-sided seam rule of <see cref="ExactDigWorld.SeamsAgreeWorld"/> (#3003) on hand-made seam faces, one condition per case: each case differs from the accepted one in exactly one condition,
    /// so a mutant that drops a condition is killed. Plane x = 100.5, along-plane coordinate y, height z.
    /// </summary>
    public class LigniteSeamRuleTests
    {
        const double V = 100.5;

        static DMesh3 Wall(params (double y, double z)[][] tris)
        {
            var m = new DMesh3();
            foreach (var t in tris) {
                int a = m.AppendVertex(new Vector3d(V, t[0].y, t[0].z)), b = m.AppendVertex(new Vector3d(V, t[1].y, t[1].z)), c = m.AppendVertex(new Vector3d(V, t[2].y, t[2].z));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        // larger wall: square y 100..102, z 50..52 around the centre vertex (101, 51): area 4
        static DMesh3 Large() => Wall(
            new[] { (100.0, 50.0), (102.0, 50.0), (101.0, 51.0) }, new[] { (102.0, 50.0), (102.0, 52.0), (101.0, 51.0) },
            new[] { (102.0, 52.0), (100.0, 52.0), (101.0, 51.0) }, new[] { (100.0, 52.0), (100.0, 50.0), (101.0, 51.0) });
        static DMesh3 LargeWithMoreVertices() => Wall(   // same square, other triangulation with an extra vertex on the bottom edge (the cutter's edge imprinted)
            new[] { (100.0, 50.0), (101.0, 50.0), (101.0, 51.0) }, new[] { (101.0, 50.0), (102.0, 50.0), (101.0, 51.0) }, new[] { (102.0, 50.0), (102.0, 52.0), (101.0, 51.0) },
            new[] { (102.0, 52.0), (100.0, 52.0), (101.0, 51.0) }, new[] { (100.0, 52.0), (100.0, 50.0), (101.0, 51.0) });
        static DMesh3 SmallInside() => Wall(new[] { (100.0, 50.0), (102.0, 50.0), (101.0, 51.0) });          // vertices all among the large wall's, area 1
        static DMesh3 SmallWithForeignVertex() => Wall(new[] { (100.0, 50.0), (102.0, 50.0), (101.0, 50.5) }); // (101, 50.5) is not a vertex of the large wall

        static (ExactDigWorld world, DigCutRecord rec) Setup(double cutterPlaneOffset)
        {
            var w = LigniteCutFuzzTests.World();
            double py = 100.0, ground = LigniteCutFuzz.GroundAt(w, V, py);
            var rec = new DigCutRecord { Px = V + cutterPlaneOffset, Py = py, Axis = Math.PI / 2 * 0, Lo = Math.PI / 2, Hi = Math.PI / 2, RIn = 0.5, ROut = 10, FloorZ = ground - 4, Window = 10, TanBatter = 1.0 };
            return (w.Store.EnsureExactWorld(), rec);
        }

        static bool Agree(ExactDigWorld world, DigCutRecord rec, DMesh3 a, DMesh3 b, DMesh3 preA, DMesh3 preB, List<(bool, double, int)> accepted = null) =>
            world.SeamsAgreeWorld(a, b, preA, preB, true, V, 6, 0, 1000, rec, accepted, out _);

        // the text of a seam mismatch goes into the log of a runner, which holds no coordinates: areas and distances only
        [Fact]
        public void TheTextOfASeamMismatch_HoldsNoCoordinates()
        {
            DMesh3 Box(double x0, double x1, double y1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, 7145.25, 0), new Vector3d(x1, y1, 2))) }.Generate().MakeDMesh();
            Assert.False(ExactDigWorld.SeamsAgree(Box(16.5, 20, 7149.25), Box(12, 16.5, 7149.75), true, 16.5, out string detail));
            Assert.Equal("seam area 8 vs 9 m2 a vertex only on the first side, 0.5 m from the nearest of the other a vertex only on the second side, 0.5 m from the nearest of the other", detail);
        }

        [Fact]
        public void OneSidedWall_IsAccepted_WhenEveryConditionHolds()
        {
            var (world, rec) = Setup(0.0);
            Assert.True(Agree(world, rec, Large(), SmallInside(), Large(), Large()));
            Assert.Equal(1, rec.OneSidedWalls);
        }

        [Fact]
        public void LargerWallRetriangulatedWithMoreVertices_ButSameArea_IsAccepted()
        {
            var (world, rec) = Setup(0.0);
            Assert.True(Agree(world, rec, LargeWithMoreVertices(), SmallInside(), Large(), Large()));
        }

        [Fact]
        public void SmallerFaceWithAVertexNotOnTheLargerFace_IsRejected() // a T-junction on the border of the exposed wall
        {
            var (world, rec) = Setup(0.0);
            Assert.False(Agree(world, rec, Large(), SmallWithForeignVertex(), Large(), Large()));
            Assert.Equal(0, rec.OneSidedWalls);
        }

        [Fact]
        public void LargerWallThatTheCutAlsoShrank_IsRejected() // the near-plane class: the cut took wall out of the larger chunk as well
        {
            var (world, rec) = Setup(0.0);
            Assert.False(Agree(world, rec, Large(), SmallInside(), LargeWithBiggerPre(), Large()));
        }
        static DMesh3 LargeWithBiggerPre() => Wall(   // the wall before the cut was bigger: 100..103
            new[] { (100.0, 50.0), (103.0, 50.0), (101.0, 51.0) }, new[] { (103.0, 50.0), (103.0, 52.0), (101.0, 51.0) },
            new[] { (103.0, 52.0), (100.0, 52.0), (101.0, 51.0) }, new[] { (100.0, 52.0), (100.0, 50.0), (101.0, 51.0) });

        [Fact]
        public void LargerWallThatLostAThousandthOfItsArea_IsRejected() // no tolerance band: any wall the cut took out of the larger chunk disqualifies the pair
        {
            var (world, rec) = Setup(0.0);
            var pre = Wall(
                new[] { (100.0, 50.0), (102.004, 50.0), (101.0, 51.0) }, new[] { (102.004, 50.0), (102.004, 52.0), (101.0, 51.0) },
                new[] { (102.004, 52.0), (100.0, 52.0), (101.0, 51.0) }, new[] { (100.0, 52.0), (100.0, 50.0), (101.0, 51.0) });
            Assert.False(Agree(world, rec, Large(), SmallInside(), pre, Large()));
        }

        static DMesh3 LargeLostATenMillionth() => Wall(   // before the cut 1e-7 relative bigger (right edge at 102.0000002 instead of 102)
            new[] { (100.0, 50.0), (102.0000002, 50.0), (101.0, 51.0) }, new[] { (102.0000002, 50.0), (102.0000002, 52.0), (101.0, 51.0) },
            new[] { (102.0000002, 52.0), (100.0, 52.0), (101.0, 51.0) }, new[] { (100.0, 52.0), (100.0, 50.0), (101.0, 51.0) });

        [Fact]
        public void LargerWallThatLostATenMillionthOfItsArea_IsRejected() // kills a loosened area tolerance (1e-3)
        {
            var (world, rec) = Setup(0.0);
            Assert.False(Agree(world, rec, Large(), SmallInside(), LargeLostATenMillionth(), Large()));
        }

        [Fact]
        public void CutterWhoseRadialFacesCrossThePlane_IsRejected() // apex in the plane, but both radial faces leave it: no face lies in the plane
        {
            var (world, rec) = Setup(0.0);
            rec.Axis = Math.PI / 4; rec.Lo = Math.PI / 8; rec.Hi = Math.PI / 8;
            Assert.False(Agree(world, rec, Large(), SmallInside(), Large(), Large()));
        }

        [Fact]
        public void SmallerFaceThatIsOnlyARetriangulation_IsNotAOneSidedWall() // equal area, subset vertices: needs strictly more area on the larger side
        {
            var (world, rec) = Setup(0.0);
            Assert.False(Agree(world, rec, Large(), LargeWithMoreVertices(), Large(), Large()));
        }

        [Fact]
        public void AWallLeftOneSidedByAnEarlierCut_IsInherited_ByACutThatDidNotTouchThePlane()
        {
            var (world, rec) = Setup(1e-3);   // this cut has no face in the plane, and changed neither side's seam face
            Assert.True(Agree(world, rec, Large(), SmallInside(), Large(), SmallInside()));
            Assert.True(Agree(world, rec, Large(), SmallInside(), LargeWithBiggerPre(), SmallInside()), "the cut took a piece of the open wall only: rule (2c)");
            Assert.False(Agree(world, rec, LargeWithBiggerPre(), SmallInside(), Large(), SmallInside()), "a wall that grew");
            world.AcceptCutOpenWallForTests = false;
            Assert.True(Agree(world, rec, Large(), SmallInside(), Large(), SmallInside()));
            Assert.False(Agree(world, rec, Large(), SmallInside(), LargeWithBiggerPre(), SmallInside()), "a side whose seam face changed is not inherited");
        }

        [Fact]
        public void AnAcceptedPair_IsReportedToTheCaller_AndNotKnownToTheWorldUntilCommit()
        {
            var (world, rec) = Setup(0.0);
            var accepted = new List<(bool, double, int)>();
            Assert.True(Agree(world, rec, Large(), SmallInside(), Large(), Large(), accepted));
            Assert.Single(accepted);
            Assert.Equal(0, world.OneSidedWallPairs);   // a cut that is discarded or falls back leaves nothing in the world
            Assert.False(world.SeamsAgreePostHoc(Large(), SmallInside(), true, V, 6, out _));
        }

        [Fact]
        public void AcceptingOnePair_LeavesNoStateBehind() // an earlier accepted (or discarded speculative) pair must not waive the checks for the same pair later
        {
            var (world, rec) = Setup(0.0);
            Assert.True(Agree(world, rec, Large(), SmallInside(), Large(), Large()));
            Assert.False(Agree(world, rec, Large(), SmallInside(), LargeWithBiggerPre(), Large()), "same pair, but this cut also shrank the larger wall");
            var (_, noFace) = Setup(1e-3);
            Assert.False(Agree(world, noFace, Large(), SmallInside(), Large(), Large()), "same pair, but this cutter has no face in the plane");
        }

        [Fact]
        public void CutterWithoutAFaceInThePlane_IsRejected()
        {
            var (world, rec) = Setup(1e-3);   // the cutter's radial faces lie 1 mm beside the plane
            Assert.False(Agree(world, rec, Large(), SmallInside(), Large(), Large()));
        }

        [Fact]
        public void RuleOff_RejectsTheOneSidedWall()
        {
            var (world, rec) = Setup(0.0);
            world.AcceptOneSidedSeamWall = false;
            Assert.False(Agree(world, rec, Large(), SmallInside(), Large(), Large()));
        }
    }
}

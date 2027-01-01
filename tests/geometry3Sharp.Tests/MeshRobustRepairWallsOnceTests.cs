using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The walls of hollow spaces and the bodies in them are repaired once in an Apply() (MeshRobustRepairResolves.Closed), however many tries and results ask for them. The results are
    /// those without the kept ones, bit for bit
    /// </summary>
    public class MeshRobustRepairWallsOnceTests
    {
        static DMesh3 Ball(double radius, bool outward, bool holes)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, 0.01, 0.02, 0.5);
            if ((Invariance.Volume(m) > 0) != outward)
                m.ReverseOrientation();
            if (holes) {
                m.RemoveTriangle(7);
                m.RemoveTriangle(31);
            }
            return new DMesh3(m, true);
        }

        static DMesh3 Solid(double half) { return MeshRobustRepairResolvesTests.Box(Vector3d.Zero, half, 2); }

        // a space, a body in it with a space of its own, all with holes in their walls
        static DMesh3 Nested(double r = 1) { return MeshRobustRepairResolvesTests.Joined(Solid(5), Ball(4 * r, false, true), Ball(3 * r, true, true), Ball(1.5 * r, false, true)); }

        static DMesh3 WithWalls(DMesh3 input, DMesh3 result, MeshRobustRepairResolves keep)
        {
            return MeshRobustRepairHollows.WithWalls(input, input, result, true, () => false, keep);
        }

        [Fact]
        public void EachWall_IsRepairedOnce()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 input = Invariance.Transformed(Nested(), s), result = Invariance.Transformed(Solid(5), s), smaller = Invariance.Transformed(Solid(4.9), s);
                DMesh3 expected = WithWalls(input, result, null), expectedSmaller = WithWalls(input, smaller, null);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(expected));
                Assert.True(expected.IsClosed());

                var keep = new MeshRobustRepairResolves() { KeepsPutBack = true };
                DMesh3 first = WithWalls(input, result, keep);
                Assert.Equal("", Invariance.Difference(expected, first));
                int repaired = keep.WallsAsked - keep.WallHits;
                Assert.InRange(repaired, 2, 3);
                // (what is done to a result does not reach the kept walls. Another result has the same walls)
                first.ReverseOrientation();
                Assert.Equal("", Invariance.Difference(expected, WithWalls(input, result, keep)));
                Assert.Equal("", Invariance.Difference(expectedSmaller, WithWalls(input, smaller, keep)));
                Assert.Equal(repaired, keep.WallsAsked - keep.WallHits);
                Assert.True(keep.WallHits >= repaired && keep.PutBackHits == 1, keep.WallHits + " " + keep.PutBackHits);
            }
        }

        // two spaces far below a cell: the grid's face runs through the one just below the face of the box, so the walls are put back one by one, and the bodies in the other are asked for again
        [Fact]
        public void AnApply_IsTheSameWithoutTheKeptWalls()
        {
            DMesh3 below = Ball(0.5, false, false);
            MeshTransforms.Translate(below, 0, 0, 3.95);
            DMesh3 input = MeshRobustRepairResolvesTests.Joined(Nested(0.02), below, MeshRobustRepairResolvesTests.Box(new Vector3d(5, 0, 0), 1, 2));
            Func<bool, (bool, MeshRobustRepair)> run = anew => {
                MeshRobustRepair.DisableApplyCacheOnThisThread = anew;
                try {
                    var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 14 };
                    return (r.Apply(), r);
                } finally {
                    MeshRobustRepair.DisableApplyCacheOnThisThread = false;
                }
            };
            (bool ok, MeshRobustRepair expected) = run(true);
            (bool okNow, MeshRobustRepair now) = run(false);
            Assert.True(ok == okNow && expected.HollowSpacesPutBack);
            Assert.Equal(MeshRobustRepairResolvesTests.Report(expected), MeshRobustRepairResolvesTests.Report(now));
            Assert.Equal(0, expected.WallsAsked);
            Assert.True(now.WallsKept > 0, now.WallsKept + " " + now.WallsAsked);
        }

        [Fact]
        public void OnlyTheSameWall_IsKept_AndNoneOfACancelledRepair()
        {
            var keep = new MeshRobustRepairResolves();
            int calls = 0;
            bool cancel = false;
            // (the repair changes the mesh that it gets)
            Func<DMesh3, bool, DMesh3> ask = (wall, ofAWall) => keep.Closed(wall, ofAWall, () => cancel, (m, c, w) => {
                ++calls;
                m.ReverseOrientation();
                return w ? null : m;
            });
            DMesh3 ball = Ball(1, true, true), moved = Ball(1, true, true);
            moved.SetVertex(3, 1.0000001 * moved.GetVertex(3));
            DMesh3 a = ask(new DMesh3(ball), false);
            Assert.Equal((-1.0, 1), (Math.Sign(Invariance.Volume(a)), calls));
            a.SetVertex(0, new Vector3d(9, 9, 9));
            DMesh3 b = ask(new DMesh3(ball), false);
            Assert.Equal(1, calls);
            Assert.NotEqual(9, b.GetVertex(0).x);
            b.SetVertex(0, new Vector3d(9, 9, 9));
            Assert.NotEqual(9, ask(new DMesh3(ball), false).GetVertex(0).x);
            ask(new DMesh3(moved), false);
            Assert.Equal(2, calls);
            Assert.Null(ask(new DMesh3(ball), true));
            Assert.Null(ask(new DMesh3(ball), true));
            Assert.Equal((3, 6, 3), (calls, keep.WallsAsked, keep.WallHits));
            cancel = true;
            ask(Ball(2, true, true), false);
            cancel = false;
            ask(Ball(2, true, true), false);
            Assert.Equal(5, calls);
        }

        [Fact]
        public void PutBack_KeepsACopy_ByAllThatItDependsOn()
        {
            var keep = new MeshRobustRepairResolves { KeepsPutBack = true };
            int calls = 0;
            bool cancel = false, none = false;
            Func<double, bool, bool, DMesh3> ask = (radius, check, ofAWall) => keep.PutBack(new[] { Ball(1, true, true), Ball(radius, true, true) }, check, ofAWall, () => cancel, () => {
                ++calls;
                return none ? null : Ball(3, true, true);
            });
            // (what a caller does to its mesh does not reach the kept one, neither the first caller nor a later one)
            for (int k = 0; k < 3; ++k) {
                DMesh3 m = ask(2, true, false);
                Assert.NotEqual(9, m.GetVertex(0).x);
                m.SetVertex(0, new Vector3d(9, 9, 9));
            }
            Assert.Equal((1, 2), (calls, keep.PutBackHits));
            ask(2, false, false);
            ask(2, true, true);
            ask(4, true, false);
            Assert.Equal((4, 2), (calls, keep.PutBackHits));
            none = true;
            Assert.Null(ask(5, true, false));
            Assert.Null(ask(5, true, false));
            Assert.Equal((5, 3), (calls, keep.PutBackHits));
            cancel = true;
            ask(6, true, false);
            cancel = false;
            ask(6, true, false);
            Assert.Equal((7, 3), (calls, keep.PutBackHits));
        }
    }
}

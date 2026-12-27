using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Hollow spaces that MeshRobustRepair did not take for one, so that they came back solid without a mark (#3930, #3947): across the joint of several bodies, under a hole of the
    /// body around them, and with the same extent along x as that body
    /// </summary>
    public class MeshRobustRepairHollowReadingTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, bool outward = true, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) > 0 != outward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Ball(Vector3d center, double radius)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            if (Invariance.Volume(m) > 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Soup(DMesh3 mesh)
        {
            var m = new DMesh3();
            foreach (Index3i t in mesh.Triangles())
                m.AppendTriangle(m.AppendVertex(mesh.GetVertex(t.a)), m.AppendVertex(mesh.GetVertex(t.b)), m.AppendVertex(mesh.GetVertex(t.c)));
            return m;
        }
        static int Flips(DMesh3 m) { return MeshPostRepairCleanup.OrientationFlips(m, null).Count; }

        // two bodies that touch at x = 0
        static DMesh3 Left() { return Box(new Vector3d(-0.5, 0, 0), new Vector3d(0.5, 1, 1)); }
        static DMesh3 Right(int n = 2) { return Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1), true, n); }

        static MeshRobustRepair Repaired(DMesh3 input)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal("0 0", r.HollowSpacesFilled + " " + r.UnclearShellsFilled);
            return r;
        }

        [Fact]
        public void AHollowSpaceAcrossTheJointOfTwoBodies_IsKept()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), input = Joined(Left(), Right(), hollow);
            foreach (DMesh3 m in new[] { input, Joined(hollow, Right(4), Left()) }) {
                MeshRobustRepair r = Repaired(m);
                Assert.Equal(8 - 1.4 * 1.44, Invariance.Volume(r.Mesh), 6);
            }
            // two bodies that overlap: solid where both are, as the winding number says
            DMesh3 overlap = Joined(Box(new Vector3d(-0.4, 0, 0), new Vector3d(0.6, 1, 1)), Right(), hollow);
            Assert.Equal(8 - 1.2 * 1.44, Invariance.Volume(Repaired(overlap).Mesh), 6);
            // twice on one instance
            var again = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
            Assert.True(again.Apply());
            var first = new DMesh3(again.Mesh);
            again.Mesh = new DMesh3(input);
            Assert.True(again.Apply());
            Assert.Equal("", Invariance.Difference(first, again.Mesh));
        }

        [Fact]
        public void AHollowSpaceAcrossSeveralBodies_IsNoPartInsideOut()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false, 3), third = Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1));
            DMesh3 two = Joined(hollow, Left(), Right()), three = Joined(Left(), Box(new Vector3d(0.5, 0, 0), new Vector3d(1.3, 0.6, 0.6), false), Right(), third);
            // (a ball in the middle: its triangles at the joint lie in neither body by itself)
            DMesh3 ball = Joined(Left(), Right(), Ball(new Vector3d(0.001, 0, 0), 0.8));
            // it reaches out of the bodies: an inside-out part that crosses them
            DMesh3 outside = Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.5), new Vector3d(0.7, 0.6, 0.6), false, 3));
            // between two bodies with a gap: its middle lies in none
            DMesh3 gap = Joined(Left(), Box(new Vector3d(1.1, 0, 0), new Vector3d(0.5, 1, 1)), Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false, 7));
            // beside them
            DMesh3 free = Joined(Left(), Right(), Box(new Vector3d(5, 0, 0), new Vector3d(0.7, 0.6, 0.6), false));
            foreach (Similarity sim in Similarity.All()) {
                Assert.Equal(sim.Name + " 0 0 0 1 1 1", sim.Name + " " + string.Join(" ", new[] { two, three, ball, outside, gap, free }.Select(m => Flips(Invariance.Transformed(m, sim)))));
                // the mirror: two bodies inside out around an outward shell. Only the bodies are turned with it, or none and it stays their hollow
                DMesh3 mirror = Invariance.Transformed(two, sim);
                mirror.ReverseOrientation();
                Assert.Equal(sim.Name + " 3", sim.Name + " " + Flips(mirror));
            }
        }

        /// <summary> a hollow body with a thin wall, inside out as a whole, that touches another: its own inner wall is not around it, and both of its walls are turned </summary>
        [Fact]
        public void AThinHollowBodyInsideOut_BesideOneThatTouches_IsTurned()
        {
            foreach (double wall in new[] { 1e-4, 1e-3, 1e-1 }) {
                DMesh3 outer = Box(new Vector3d(-0.5, 0, 0), (1 + wall) * new Vector3d(0.5, 1, 1), false), inner = Left();
                foreach (Similarity sim in Similarity.All())
                    foreach (DMesh3 m in new[] { Joined(inner, outer, Right()), Joined(Right(3), outer, inner) })
                        Assert.Equal(sim.Name + " " + wall + " 2", sim.Name + " " + wall + " " + Flips(Invariance.Transformed(m, sim)));
                MeshRobustRepair r = Repaired(Joined(inner, outer, Right()));
                // (its walls and the other body, less what the wall reaches into that)
                Assert.Equal(4 * (Math.Pow(1 + wall, 3) - 1) + 4 - 2 * wall, Invariance.Volume(r.Mesh), 9);
            }
        }

        [Fact]
        public void AFilledHollowAcrossTwoBodies_IsCounted()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 input = Joined(Left(), Right(), hollow), outside = Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.46), new Vector3d(0.7, 0.6, 0.6), false));
            DMesh3 beside = Box(new Vector3d(0, 0, 1.55), new Vector3d(1, 1, 0.55));
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (m, result) => {
                    DMesh3 given = Invariance.Transformed(m, sim);
                    MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim), out int filled, out int unclear);
                    return filled + " " + unclear;
                };
                Assert.Equal(sim.Name + ": 1 0", sim.Name + ": " + count(input, body));
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(input, Joined(body, hollow)));
                // a part that reaches out of the two a little, also where a third part makes the box around them larger: it crosses them
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(outside, body));
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(Joined(outside, Box(new Vector3d(0, 0, 1.55), new Vector3d(0.01, 0.01, 0.5))), body));
            }
            Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6)))));      // (it runs outward)
            Assert.False(MeshRobustRepairHollows.HasInnerShell(outside));
        }

        // a body with a hole in its top and a hollow space below it. depth: of the hollow's top below the hole
        static DMesh3 UnderAHole(double hole, double depth, bool inward = true)
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1), true, 9);
            foreach (int t in body.TriangleIndices().ToArray()) {
                Vector3d c = body.GetTriCentroid(t);
                if (c.z > 0.99 && Math.Abs(c.x) < hole && Math.Abs(c.y) < hole)
                    body.RemoveTriangle(t);
            }
            return Joined(new DMesh3(body, true), Box(new Vector3d(0, 0, 0.8 - depth), new Vector3d(0.5, 0.5, 0.2), !inward));
        }

        [Theory]
        [InlineData(0.75, 0.06)]
        [InlineData(0.75, 0.2)]
        [InlineData(0.5, 0.03)]
        public void AHollowSpaceUnderAHole_IsKept(double hole, double depth)
        {
            MeshRobustRepair r = Repaired(UnderAHole(hole, depth));
            Assert.Equal(7.6, Invariance.Volume(r.Mesh), 6);
        }

        [Fact]
        public void AWallUnderAHole_IsAHollowSpace_IfTheResultHasItInItsSolid()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), input = UnderAHole(0.75, 0.06), outward = UnderAHole(0.75, 0.06, false);
            // (closed below the wall: a body by itself above a lower one)
            DMesh3 low = Joined(Box(new Vector3d(0, 0, -0.4), new Vector3d(1, 1, 0.6)), Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2)));
            // (closed below the top of the wall: most of the space is solid, but only half of the wall lies in it)
            DMesh3 half = Box(new Vector3d(0, 0, -0.1), new Vector3d(1, 1, 0.9));
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (m, result) => {
                    DMesh3 given = Invariance.Transformed(m, sim);
                    return MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim)).Filled + "";
                };
                Assert.Equal(sim.Name + ": 1 0 0 0 0", sim.Name + ": " + count(input, body) + " " + count(input, Joined(body, Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2), false)))
                    + " " + count(input, low) + " " + count(outward, body) + " " + count(input, half));
            }
        }

        /// <summary> the box of the body around it was looked for along x only: with the same extent there the order in the file decided </summary>
        [Fact]
        public void AWallAsWideAsTheBody_IsFound_WhateverTheOrder()
        {
            for (int axis = 0; axis < 3; ++axis)
                foreach (double other in new[] { 0.3, 1.0 }) {
                    var half = new Vector3d(0.3, 0.3, 0.3);
                    half[axis] = 1;
                    half[(axis + 1) % 3] = other;
                    DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), wall = Box(Vector3d.Zero, half, false);
                    foreach (DMesh3 m in new[] { Joined(body, wall), Joined(wall, body) }) {
                        Assert.True(MeshRobustRepairHollows.HasInnerShell(m), axis + " " + other);
                        MeshRobustRepairHollows.Count(m, m, body, out int filled, out _);
                        Assert.Equal(axis + " " + other + ": 1", axis + " " + other + ": " + filled);
                    }
                }
        }
    }
}

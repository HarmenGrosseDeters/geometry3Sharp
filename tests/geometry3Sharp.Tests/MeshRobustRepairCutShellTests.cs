using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Hollow bodies whose outer shell is cut into open pieces, and pockets whose wall runs partly one way and partly the other (#3930): the repair keeps the space, or says that it is gone
    /// </summary>
    public class MeshRobustRepairCutShellTests
    {
        const double Half = 0.7, HollowBody = 8 - 8 * Half * Half * Half;

        static DMesh3 Box(double half, int divisions, bool inward = false)
        {
            var grid = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half)), EdgeVertices = divisions + 1, NoSharedVertices = false };
            DMesh3 m = grid.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward)
                m.ReverseOrientation();
            return m;
        }

        // the surface of m in pieces: piece gives the direction in which the piece of a triangle is moved away by gap, and names it
        static DMesh3 Cut(DMesh3 m, Func<Vector3d, Vector3d, Vector3d> piece, double gap)
        {
            var result = new DMesh3();
            var ids = new Dictionary<(Vector3d, int), int>();
            foreach (int t in m.TriangleIndices()) {
                Vector3d away = piece(m.GetTriCentroid(t), m.GetTriNormal(t));
                int Vertex(int v)
                {
                    if (ids.TryGetValue((away, v), out int id) == false)
                        ids[(away, v)] = id = result.AppendVertex(m.GetVertex(v) + gap * away);
                    return id;
                }
                Index3i tri = m.GetTriangle(t);
                result.AppendTriangle(Vertex(tri.a), Vertex(tri.b), Vertex(tri.c));
            }
            return result;
        }

        static DMesh3 Halves(double gap) => Cut(Box(1, 4), (c, n) => c.x < 0 ? -Vector3d.AxisX : Vector3d.AxisX, gap);
        static DMesh3 SixFaces(double gap) => Cut(Box(1, 4), (c, n) => new Vector3d(Math.Round(n.x), Math.Round(n.y), Math.Round(n.z)), gap);

        static DMesh3 Together(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 part in parts)
                MeshEditor.Append(m, part);
            return m;
        }

        // the repair of input in this frame is a clean solid of this volume with the space kept; in the frames scaled by a power of two the same bit for bit as in its own, also run twice on one instance
        static void AssertKept(DMesh3 input, double volume, double tolerance, int solidifyResolution, string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 first = null;
            var r = new MeshRobustRepair(new DMesh3()) { SolidifyResolution = solidifyResolution };
            foreach (Similarity s in sim.IsExact ? new[] { Similarity.Identity, sim } : new[] { sim }) {
                r.Mesh = Invariance.Transformed(input, s);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.True(r.Mesh.IsClosed());
                Assert.Equal(0, r.HollowSpacesFilled);
                Assert.False(r.AcceptedAsGiven);
                DMesh3 back = Invariance.MappedBack(r.Mesh, s);
                Assert.True(Math.Abs(Invariance.Volume(back) - volume) < tolerance, "volume " + Invariance.Volume(back));
                first = first ?? back;
                Assert.Equal("", Invariance.Difference(first, back));
            }
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AHollowInAShellOfTwoHalves_IsKept(string frame)
        {
            AssertKept(Together(Halves(0.005), Box(Half, 2, true)), HollowBody, 0.05, 64, frame);
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AHollowInAShellOfSixLooseFaces_IsKept(string frame)
        {
            // the faces enclose nothing one by one: the wall of the hollow, inward, has the only volume, and the file as a whole looked inside out
            AssertKept(Together(SixFaces(0.01), Box(0.3, 2, true)), 8 - 8 * 0.027, 0.25, 32, frame);
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ABodyInTheHollow_IsKeptToo(string frame)
        {
            AssertKept(Together(Halves(0.005), Box(Half, 2, true), Box(0.3, 1)), HollowBody + 8 * 0.027, 0.05, 64, frame);
        }

        static void CountShells(DMesh3 input, DMesh3 result, out int filled, out int unclear)
        {
            MeshRobustRepairHollows.Count(input, input, result, out filled, out unclear);
            MeshRobustRepairHollows.Count(input, input, result, out int filledSerial, out int unclearSerial, false);
            Assert.Equal((filled, unclear), (filledSerial, unclearSerial));
        }

        [Fact]
        public void AFilledHollowInACutShell_IsCounted()
        {
            foreach (DMesh3 shell in new[] { Halves(0.005), SixFaces(0.01) }) {
                DMesh3 input = Together(shell, Box(Half, 2, true));
                Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
                CountShells(input, Box(1, 1), out int filled, out int unclear);
                Assert.Equal((1, 0), (filled, unclear));
                CountShells(input, Together(Box(1, 1), Box(Half, 1, true)), out filled, out unclear);
                Assert.Equal((0, 0), (filled, unclear));
                // the wall runs outward: a wall the wrong way round, or a body in the body
                CountShells(Together(shell, Box(Half, 2)), Box(1, 1), out filled, out unclear);
                Assert.Equal((0, 1), (filled, unclear));
            }
        }

        [Fact]
        public void PartsBesideACutShell_AreNotInIt()
        {
            DMesh3 beside = Box(0.3, 1, true);
            MeshTransforms.Translate(beside, new Vector3d(3, 0, 0));
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Together(Halves(0.005), beside)));
            // in the box of the pieces, but these leave most of the space around it open
            DMesh3 lids = Cut(Box(1, 4), (c, n) => new Vector3d(0, 0, Math.Round(n.z)), 0.01);
            lids = new DMesh3(new DSubmesh3(lids, lids.TriangleIndices().Where(t => Math.Abs(lids.GetTriNormal(t).z) > 0.5)).SubMesh, true);
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Together(lids, Box(0.3, 1, true))));
        }

        [Fact]
        public void TheWallOfAHollowInACutShell_DoesNotTurnTheWhole()
        {
            DMesh3 outward = SixFaces(0.01), inward = new DMesh3(outward);
            inward.ReverseOrientation();
            foreach (Similarity sim in Similarity.All()) {
                bool Turned(params DMesh3[] parts) => WindingContouring.InsideOutAsAWhole(Invariance.Transformed(Together(parts), sim));
                Assert.False(Turned(outward, Box(Half, 2, true)), sim.Name);
                Assert.False(Turned(outward, Box(Half, 2, true), Box(0.3, 1)), sim.Name);
                // a body in a shell that runs inward as well: all of it is inside out
                Assert.True(Turned(inward, Box(Half, 2, true)), sim.Name);
                DMesh3 beside = Box(0.9, 1, true);
                MeshTransforms.Translate(beside, new Vector3d(5, 0, 0));
                Assert.True(Turned(outward, Box(Half, 2, true), beside), sim.Name);
            }
        }

        // two pieces of three faces each, at opposite corners: the box of each holds that of the whole
        static DMesh3 Corners(double gap) => Cut(Box(1, 4), (c, n) => (n.x + n.y + n.z > 0 ? 1 : -1) * new Vector3d(1, 1, 1), gap);

        [Fact]
        public void AHollowInAShellOfTwoCorners_IsOneHollow()
        {
            // (its wall lies in the box of a piece and in the pieces together: it is counted once)
            DMesh3 input = Together(Corners(0.005), Box(0.95, 2, true));
            CountShells(input, Box(1, 1), out int filled, out int unclear);
            Assert.Equal((1, 0), (filled, unclear));
            // (three parts, and the wall has the larger volume)
            foreach (Similarity sim in Similarity.All())
                Assert.False(WindingContouring.InsideOutAsAWhole(Invariance.Transformed(input, sim)), sim.Name);
        }

        /// <summary> the pieces of the shell are several bodies around the hollow: the file does not say whether its wall is one or a body inside out, so HollowSpacesAcrossBodies names it </summary>
        [Theory]
        [InlineData(0.005, 1)]
        [InlineData(0, 0)]
        public void AKeptHollowInACutShell_IsCountedAsAcrossBodies(double gap, int across)
        {
            var r = new MeshRobustRepair(Together(gap > 0 ? Halves(gap) : Box(1, 4), Box(Half, 2, true)));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.InRange(Invariance.Volume(r.Mesh), HollowBody - 0.05, HollowBody + 0.05);
            Assert.Equal(across, r.HollowSpacesAcrossBodies);
            Assert.Equal(0, r.HollowSpacesFilled);
        }

        /// <summary> the two large faces of a flat plate without its rim, a hollow in the middle: only the hollow's wall has a volume, and the plate is not inside out </summary>
        [Fact]
        public void AHollowBetweenTheFacesOfAPlateWithoutRim_DoesNotTurnTheWhole()
        {
            DMesh3 box = Box(1, 6), wall = Box(0.3, 1, true);
            DMesh3 faces = new DMesh3(new DSubmesh3(box, box.TriangleIndices().Where(t => Math.Abs(box.GetTriNormal(t).z) > 0.5)).SubMesh, true);
            MeshTransforms.Scale(faces, 1, 1, 0.05);
            MeshTransforms.Scale(wall, 1, 1, 0.1);
            foreach (Similarity sim in Similarity.All())
                Assert.False(WindingContouring.InsideOutAsAWhole(Invariance.Transformed(Together(faces, wall), sim)), sim.Name);
        }

        /// <summary> a wall close to a wide crack: beside it the pieces have a winding number clearly below 1 </summary>
        [Fact]
        public void AWallCloseToAWideCrack_IsInThePieces()
        {
            Assert.Equal(1, InPieces(Together(Halves(0.02), Box(0.95, 6, true))));
        }

        /// <summary> a body with a hole in its surface that encloses the hollow by itself, another open piece beside it: the pieces together are not one more body around the hollow </summary>
        [Fact]
        public void AnOpenBodyThatEnclosesTheHollowItself_IsNotCountedTwice()
        {
            DMesh3 open = Box(1, 6), beside = Box(0.3, 4);
            open.RemoveTriangle(0);
            beside.RemoveTriangle(0);
            MeshTransforms.Translate(beside, new Vector3d(3, 0, 0));
            DMesh3 input = Together(open, Box(Half, 2, true), beside);
            foreach (Similarity sim in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(input, sim)));
        }

        // a box with a pocket that is open at the top, as loose triangles; turned: which triangles of the pocket's wall run the wrong way (by their number in it); without: one is missing
        static DMesh3 BoxWithPocket(Func<int, bool> turned, bool missing, out double volume)
        {
            double[] x = { -1, -0.6, 0, 0.6, 1 }, z = { -1, -0.5, 0.25, 1 };
            bool Solid(int i, int j, int k) => i >= 0 && j >= 0 && k >= 0 && i < 4 && j < 4 && k < 3 && !(i > 0 && i < 3 && j > 0 && j < 3 && k > 0);
            Vector3d At(int i, int j, int k) => new Vector3d(x[i], x[j], z[k]);
            var m = new DMesh3();
            int wall = 0;
            void Triangle(Vector3d a, Vector3d b, Vector3d c, bool pocket)
            {
                bool turn = pocket && turned(wall);
                if (pocket && wall++ == 0 && missing)
                    return;
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(turn ? c : b), m.AppendVertex(turn ? b : c));
            }
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    for (int k = 0; k < 3; ++k) {
                        if (Solid(i, j, k) == false)
                            continue;
                        for (int axis = 0; axis < 3; ++axis)
                            for (int side = 0; side < 2; ++side) {
                                var step = new Vector3i(axis == 0 ? 2 * side - 1 : 0, axis == 1 ? 2 * side - 1 : 0, axis == 2 ? 2 * side - 1 : 0);
                                if (Solid(i + step.x, j + step.y, k + step.z))
                                    continue;
                                bool pocket = i + step.x > 0 && i + step.x < 3 && j + step.y > 0 && j + step.y < 3 && k + step.z < 3 && k + step.z > 0;
                                Vector3i o = new Vector3i(i + (axis == 0 ? side : 0), j + (axis == 1 ? side : 0), k + (axis == 2 ? side : 0));
                                Vector3i u = axis == 0 ? new Vector3i(0, 1, 0) : axis == 1 ? new Vector3i(0, 0, 1) : new Vector3i(1, 0, 0);
                                Vector3i v = axis == 0 ? new Vector3i(0, 0, 1) : axis == 1 ? new Vector3i(1, 0, 0) : new Vector3i(0, 1, 0);
                                if (side == 0) (u, v) = (v, u);
                                Vector3d a = At(o.x, o.y, o.z), b = At(o.x + u.x, o.y + u.y, o.z + u.z), d = At(o.x + v.x, o.y + v.y, o.z + v.z);
                                Vector3d c = At(o.x + u.x + v.x, o.y + u.y + v.y, o.z + u.z + v.z);
                                Triangle(a, b, c, pocket);
                                Triangle(a, c, d, pocket);
                            }
                    }
            volume = 8 - 1.2 * 1.2 * 1.5;
            return m;
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void APocketWithAWallOfMixedDirections_IsNotFilled(string frame)
        {
            Assert.Equal(8 - 1.2 * 1.2 * 1.5, Invariance.Volume(BoxWithPocket(i => false, false, out double volume)), 9);
            AssertKept(BoxWithPocket(i => i % 4 != 0, true, out _), volume, 0.05 * volume, 32, frame);
        }

        // how many closed parts of m its open pieces enclose together
        static int InPieces(DMesh3 m)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            List<int[]> parts = comps.Components.Select(c => c.Indices).ToList();
            AxisAlignedBox3d[] boxes = parts.Select(part => {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in part) box.Contain(m.GetTriBounds(t));
                return box;
            }).ToArray();
            return MeshPostRepairCleanup.enclosed_by_open_together(m, parts, boxes).Count;
        }

        // the pieces have to run outward around it: where all walls of a file run inward, the inner one is no hollow of the shell
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void PiecesThatRunInward_EncloseNoHollow(string frame)
        {
            DMesh3 inward = Halves(1e-3);
            inward.ReverseOrientation();
            foreach (DMesh3 shell in new[] { Halves(1e-3), inward }) {
                DMesh3 m = Together(shell, Box(Half, 2, true));
                MeshTransforms.PerVertexTransform(m, Similarity.ByName(frame).Apply);
                Assert.Equal(ReferenceEquals(shell, inward) ? 0 : 1, InPieces(m));
            }
        }

        // a small inside-out body that reaches out of a shell cut into pieces is no hollow in it, also where most of it lies inside
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AnInsideOutPinThatReachesOutOfACutShell_IsNoHollow(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            // (a loose sheet far above, so that the box of the pieces holds the pin in any case)
            var sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(0, 0, 9)), sheet.AppendVertex(new Vector3d(1, 0, 9)), sheet.AppendVertex(new Vector3d(0, 1, 9)));
            foreach (double top in new[] { 0.95, 1.02, 1.1 }) {
                DMesh3 pin = Box(0.2, 1, true);
                MeshTransforms.Translate(pin, new Vector3d(0, 0, top - 0.2));
                DMesh3 m = Together(Halves(1e-3), pin, sheet);
                MeshTransforms.PerVertexTransform(m, sim.Apply);
                Assert.Equal(top < 1 ? 1 : 0, InPieces(m));
            }
        }
    }
}

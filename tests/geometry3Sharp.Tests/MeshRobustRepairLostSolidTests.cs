using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.LostSolidLength (#4098): a piece of the solid's surface that any step lost is marked from 1 / SolidifyResolution of the diagonal on, eg a corner that a hole fill cut off
    /// </summary>
    public class MeshRobustRepairLostSolidTests
    {
        const MeshRobustRepair.Losses None = MeshRobustRepair.Losses.None, Outer = MeshRobustRepair.Losses.OuterSurface;
        // (of a cube of 1, so a cell is 0.0135)
        static readonly double Diagonal = Math.Sqrt(3);

        /// <summary> how often a repair with this result asks CancelF for this mark, after the result stands (as MeshRobustRepairLostPiecesTests.Questions) </summary>
        internal static int Questions(DMesh3 given, MeshRobustRepair r)
        {
            if (double.IsNaN(r.LostSolidLength))
                return 0;
            int n = 1;
            var places = new MeshRobustRepairLostSolid(given, MeshRepairMetrics.TriangleBounds(given).DiagonalLength / r.SolidifyResolution);
            Assert.True(places.Look(r.Mesh, () => { System.Threading.Interlocked.Increment(ref n); return false; }));
            if (places.Largest(r.Mesh, new DMeshAABBTree3(r.Mesh, true), out _, out _)) {
                ++n;
                places.LeaveOutSheets(() => { System.Threading.Interlocked.Increment(ref n); return false; });
            }
            return n;
        }

        static DMesh3 Cube()
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
        }

        // the cube without the corner at (1, 1, 1): cut is the length that each of its three edges loses
        static DMesh3 WithoutCorner(double cut)
        {
            DMesh3 m = Cube();
            var plane = new MeshPlaneCut(m, new Vector3d(1 - cut, 1, 1), Vector3d.One.Normalized);
            Assert.True(plane.Cut());
            Assert.True(plane.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        // open: without the side z = 0, which the corner does not touch
        static DMesh3 Open(DMesh3 m)
        {
            m = new DMesh3(m);
            MeshEditor.RemoveTriangles(m, m.TriangleIndices().Where(t => m.GetTriNormal(t).z < -0.9).ToList());
            return m;
        }

        static MeshRobustRepair Run(DMesh3 given, DMesh3 result, Similarity f = null, bool leaveOut = false)
        {
            f = f ?? Similarity.Identity;
            DMesh3 made = Invariance.Transformed(result, f);
            var r = new MeshRobustRepair(Invariance.Transformed(given, f)) {
                RepairF = m => new DMesh3(made), ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0, NoLostPieces = leaveOut
            };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            return r;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACornerThatIsCutOff_IsMarked(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            MeshRobustRepair r = Run(Open(Cube()), WithoutCorner(0.05), f);
            Assert.Equal(Outer, r.ResultLosses);
            // (its tips lie closer than a quarter of a cell to the cut)
            Assert.InRange(r.LostSolidLength, 0.025, 0.05 * Math.Sqrt(3) / Diagonal);
            // (the longer limit of the other mark does not see it)
            Assert.InRange(r.LostPieceLength, 0, 0.99 * MeshRobustRepair.LostPieceMarkLength);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large)
                Assert.Equal(Run(Open(Cube()), WithoutCorner(0.05)).LostSolidLength, r.LostSolidLength);
        }

        // the repair turns a part that is inside out, and can lose a corner of it as of any other
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACornerOfAPartThatIsInsideOut_IsMarked(bool hole)
        {
            DMesh3 beside = Cube(), part = hole ? Open(Cube()) : Cube(), given = new DMesh3(beside), result = new DMesh3(beside), cut = WithoutCorner(0.08);
            part.ReverseOrientation();
            MeshTransforms.Translate(part, 2 * Vector3d.AxisX);
            MeshTransforms.Translate(cut, 2 * Vector3d.AxisX);
            MeshEditor.Append(given, part);
            MeshEditor.Append(result, cut);
            MeshRobustRepair r = Run(given, result);
            Assert.Equal(Outer, r.ResultLosses);
            Assert.InRange(r.LostSolidLength, 1.0 / r.SolidifyResolution, 0.08 * Math.Sqrt(3) / Math.Sqrt(11));
        }

        [Fact]
        public void KeptSurface_AndASmallerPiece_AreNotMarked()
        {
            MeshRobustRepair kept = Run(Open(Cube()), Cube());
            Assert.Equal(None, kept.ResultLosses);
            Assert.Equal(0.0, kept.LostSolidLength);
            // (0.006 deep, less than half a cell, and shorter than one where it is far enough away)
            MeshRobustRepair small = Run(Open(Cube()), WithoutCorner(0.011));
            Assert.Equal(None, small.ResultLosses);
            Assert.InRange(small.LostSolidLength, 0, 1.0 / small.SolidifyResolution);
        }

        // near an open sheet the winding number is about 1/2 on one side: no solid that could be lost
        [Fact]
        public void AnOpenSheet_IsNoSolid()
        {
            DMesh3 given = Open(Cube());
            // (a flat pyramid of four sides without a floor, 0.2 wide)
            var top = new Vector3d(0.5, 0.5, 1.23);
            var foot = new[] { new Vector3d(0.4, 0.4, 1.2), new Vector3d(0.6, 0.4, 1.2), new Vector3d(0.6, 0.6, 1.2), new Vector3d(0.4, 0.6, 1.2) };
            int t = given.AppendVertex(top);
            int[] v = foot.Select(p => given.AppendVertex(p)).ToArray();
            for (int k = 0; k < 4; ++k)
                given.AppendTriangle(v[k], v[(k + 1) % 4], t);
            Vector3d below = (top + foot[0] + foot[1]) / 3 - 1e-4 * Vector3d.AxisZ;
            Assert.InRange(new DMeshAABBTree3(given, true).WindingNumber(below), 0.51, 0.74);
            MeshRobustRepair r = Run(given, Cube());
            Assert.Equal(0.0, r.LostSolidLength);
            Assert.Equal(None, r.ResultLosses & Outer);
        }

        // the side of a square hole in the middle of the side z = 0, about four cells
        const double Hole = 0.055, Low = 0.5 - Hole / 2;

        // the cube with that hole
        static DMesh3 WithHole()
        {
            DMesh3 m = Open(Cube());
            Vector3d[] unit = { Vector3d.Zero, Vector3d.AxisY, new Vector3d(1, 1, 0), Vector3d.AxisX };
            int[] outer = unit.Select(u => m.VertexIndices().Single(v => m.GetVertex(v).Distance(u) < 1e-9)).ToArray();
            int[] inner = unit.Select(u => m.AppendVertex(new Vector3d(Low, Low, 0) + Hole * u)).ToArray();
            for (int k = 0; k < 4; ++k) {
                int n = (k + 1) % 4;
                Assert.True(m.AppendTriangle(outer[k], outer[n], inner[n]) >= 0 && m.AppendTriangle(outer[k], inner[n], inner[k]) >= 0);
            }
            return m;
        }

        // a square sheet before the hole, from its corner a along u and v
        static DMesh3 WithSheet(DMesh3 m, Vector3d a, Vector3d u, Vector3d v)
        {
            m = new DMesh3(m);
            int[] c = new[] { a, a + v, a + u + v, a + u }.Select(p => m.AppendVertex(p)).ToArray();
            m.AppendTriangle(c[0], c[1], c[2]);
            m.AppendTriangle(c[0], c[2], c[3]);
            return m;
        }
        static DMesh3 WithSheet(DMesh3 m) { return WithSheet(m, new Vector3d(Low, Low, -0.006), Hole * Vector3d.AxisX, Hole * Vector3d.AxisY); }

        // Before the hole the values beside the sheet are those of a solid and of free space. It is no wall of the cube: the cube is as it was
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ASheetBeforeAHole_IsNoSolid(string frame)
        {
            DMesh3 given = WithSheet(WithHole());
            var at = new Vector3d(0.5, 0.49, -0.006);
            var tree = new DMeshAABBTree3(given, true);
            Assert.True(tree.WindingNumber(at + 1e-5 * Vector3d.AxisZ) > 0.8 && tree.WindingNumber(at - 1e-5 * Vector3d.AxisZ) < 0.2);
            Similarity f = Similarity.ByName(frame);
            MeshRobustRepair r = Run(given, Cube(), f);
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, r.ResultLosses);
            Assert.InRange(r.LostSolidLength, 2.0 / r.SolidifyResolution, Hole * Math.Sqrt(2) / Diagonal);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large)
                Assert.Equal(Run(given, Cube()).LostSolidLength, r.LostSolidLength);
        }

        // a flap that touches the rim of the hole with one of its four sides is no wall either
        [Fact]
        public void AFlapAtTheRimOfAHole_IsNoSolid()
        {
            DMesh3 given = WithSheet(WithHole(), new Vector3d(Low, Low, -0.001), new Vector3d(Hole, 0, -0.012), Hole * Vector3d.AxisY);
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, Run(given, Cube()).ResultLosses);
        }

        // a body of loose walls, a little apart: each alone is an open sheet, together they are a solid. Its lost corner counts, and is all that is measured, also with a sheet before its hole
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACornerOfLooseWalls_IsMarked(bool withSheet)
        {
            var given = new DMesh3();
            DMesh3 cube = WithHole();
            foreach (IGrouping<Vector3d, int> wall in cube.TriangleIndices().GroupBy(t => { Vector3d n = cube.GetTriNormal(t); return new Vector3d(Math.Round(n.x), Math.Round(n.y), Math.Round(n.z)); }))
                foreach (int t in wall) {
                    Vector3d p = 0.001 * wall.Key;
                    given.AppendTriangle(given.AppendVertex(cube.GetTriVertex(t, 0) + p), given.AppendVertex(cube.GetTriVertex(t, 1) + p), given.AppendVertex(cube.GetTriVertex(t, 2) + p));
                }
            if (withSheet)
                given = WithSheet(given);
            MeshRobustRepair r = Run(given, WithoutCorner(0.03));
            Assert.Equal(Outer, r.ResultLosses & Outer);
            // (the lost sheet is longer: 0.045)
            Assert.InRange(r.LostSolidLength, 1.0 / r.SolidifyResolution, 0.033);
        }

        // cancelled at any question: the repair stands, without the mark or with the whole one
        [Fact]
        public void ACancel_EndsTheMarkOnly()
        {
            DMesh3 given = WithSheet(WithHole());
            Func<int, (MeshRobustRepair, int)> stopped = at => {
                int n = 0;
                var r = new MeshRobustRepair(new DMesh3(given)) { RepairF = m => Cube(), ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0, CancelF = () => System.Threading.Interlocked.Increment(ref n) >= at };
                bool ok = r.Apply();
                Assert.True(ok || at < 5);
                return (r, n);
            };
            (MeshRobustRepair whole, int all) = stopped(int.MaxValue);
            Assert.True(all > 10);
            int marked = 0;
            for (int k = 1; k <= all; ++k) {
                MeshRobustRepair r = stopped(k).Item1;
                Assert.Equal(double.IsNaN(r.LostSolidLength) ? None : whole.ResultLosses, r.ResultLosses);
                marked += double.IsNaN(r.LostSolidLength) ? 0 : 1;
            }
            // (the search for changed parts and that for thin new walls come after it: whether to look, and their own questions)
            int after = 1 + MeshRobustRepairThinNewWallTests.Questions(given, whole.Mesh);
            Func<bool> count = () => { ++after; return false; };
            MeshRobustRepair.thin_parts_not_kept(given, whole.Mesh, count, out _, out _);
            MeshRobustRepair.shrunk_parts(given, whole.Mesh, count);
            Assert.InRange(marked, 0, 3 + after);
        }

        [Fact]
        public void LeftOutForABoolean_AndNotKeptFromTheLastInput()
        {
            Assert.True(double.IsNaN(Run(Open(Cube()), WithoutCorner(0.05), null, true).LostSolidLength));
            var unmarked = new MeshRobustRepair(Open(Cube())) { RepairF = m => WithoutCorner(0.05), ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0, MarkLostSurface = false };
            Assert.True(unmarked.Apply());
            Assert.True(double.IsNaN(unmarked.LostSolidLength));
            Assert.Equal(None, unmarked.ResultLosses);
            MeshRobustRepair r = Run(Open(Cube()), WithoutCorner(0.05));
            Assert.True(r.LostSolidLength > 0);
            r.RepairF = null;
            r.Mesh = Cube();
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.LostSolidLength));
            Assert.Equal(None, r.ResultLosses);
        }
    }
}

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
            var places = new MeshRobustRepairGridPlaces(given, MeshRepairMetrics.TriangleBounds(given).DiagonalLength / r.SolidifyResolution, 0.75);
            Assert.True(places.Look(r.Mesh, () => { System.Threading.Interlocked.Increment(ref n); return false; }));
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

        [Fact]
        public void LeftOutForABoolean_AndNotKeptFromTheLastInput()
        {
            Assert.True(double.IsNaN(Run(Open(Cube()), WithoutCorner(0.05), null, true).LostSolidLength));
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

using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What MeshRobustRepairLoss counts as lost within MeshRobustRepairLoss.Layer of the result (#3248): a thin wall that is gone, and neither a sheet on top of a surface that is still there
    /// nor a surface that moved
    /// </summary>
    public class MeshRobustRepairNearLayerTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, int n = 3)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        // the block of size 2 and, on top of it with a gap, a plate or its upper side alone. thick and gap as shares of the block's diagonal
        static readonly double Diagonal = Math.Sqrt(12);
        static DMesh3 Block() => Box(Vector3d.Zero, Vector3d.One);
        static DMesh3 Plate(double thick, double gap) => Box(new Vector3d(0, 0, 1 + (gap + thick / 2) * Diagonal), new Vector3d(0.8, 0.8, thick / 2 * Diagonal));
        static DMesh3 Sheet(double gap)
        {
            DMesh3 m = Plate(1e-5, gap - 1e-5);
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriNormal(t).z < 0.5) m.RemoveTriangle(t);
            return m;
        }
        static double Share(DMesh3 input, DMesh3 result, double scale = 1, bool parallel = true, bool layers = true)
            => MeshRobustRepairLoss.Share(input, result, 1e-7 * scale, null, parallel, null, layers ? MeshRobustRepairLoss.Layer * Diagonal * scale : 0);

        [Theory]
        [InlineData(0.3)]
        [InlineData(0.98)]
        [InlineData(1.02)]
        [InlineData(5)]
        public void ASheetOnASurfaceThatIsStillThere_IsNotLost_OnlyWithinTheLayer(double gap)
        {
            DMesh3 input = Joined(Block(), Sheet(gap * 1e-4));
            Assert.InRange(Share(input, Block(), layers: false), 0.08, 0.12);
            // (a few samples lie above an edge of the block, where the number of crossings is uncertain)
            if (gap < 1)
                Assert.InRange(Share(input, Block()), 0, 0.005);
            else
                Assert.InRange(Share(input, Block()), 0.08, 0.12);
        }

        // stored twice, a sheet gives the gap below it the winding number of a solid; a plate stored twice is still a plate
        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        public void StoredMoreThanOnce_ASheetIsASheet_AndAPlateAPlate(int times)
        {
            DMesh3 sheets = Joined(Enumerable.Repeat(Sheet(0.5e-4), times).ToArray()), plates = Joined(Enumerable.Repeat(Plate(0.3e-4, 0.3e-4), times).ToArray());
            Assert.True(Share(Joined(Block(), sheets), Block(), layers: false) > 0.15);
            Assert.InRange(Share(Joined(Block(), sheets), Block()), 0, 0.005);
            Assert.True(Share(Joined(Block(), plates), Block()) > 0.25);
        }

        // far thinner than the layer, and on the block itself: both sides of the plate have a surface of the result within the layer
        [Theory]
        [InlineData(0.05, 0.05)]
        [InlineData(0.3, 0.3)]
        [InlineData(0.9, 0.05)]
        [InlineData(1.1, 0.05)]
        [InlineData(3, 3)]
        public void AThinPlateThatIsGone_IsLost_AlsoWithinTheLayer(double thick, double gap)
        {
            foreach (bool turned in new[] { false, true }) {
                DMesh3 plate = Plate(thick * 1e-4, gap * 1e-4);
                if (turned) plate.ReverseOrientation();
                DMesh3 input = Joined(Block(), plate);
                Assert.InRange(Share(input, Block()), 0.15, 0.2);
                // (the sides of the thinnest plate are needles: their nearest points are not exact)
                Assert.InRange(Share(input, Joined(Block(), Plate(thick * 1e-4, gap * 1e-4))), 0, 1e-5);
            }
        }

        [Fact]
        public void ASurfaceThatMovedWithinTheLayer_IsNotLost()
        {
            DMesh3 result = Box(Vector3d.Zero, (1 - 0.4e-4 * Diagonal) * Vector3d.One);
            Assert.InRange(Share(Block(), result, layers: false), 0.99, 1);
            Assert.InRange(Share(Block(), result), 0, 0.001);
            result = Box(Vector3d.Zero, (1 - 3e-4 * Diagonal) * Vector3d.One);
            Assert.InRange(Share(Block(), result), 0.99, 1);
        }

        [Fact]
        public void TheShare_IsTheSame_InEveryFrame_AndInSeries()
        {
            DMesh3 input = Joined(Block(), Sheet(0.5e-4), Box(new Vector3d(1 + 0.5e-4 * Diagonal, 0, 0), new Vector3d(0.3e-4 * Diagonal, 0.6, 0.6)));
            double share = Share(input, Block());
            Assert.InRange(share, 0.05, 0.12);
            Assert.Equal(share, Share(input, Block(), parallel: false));
            // (not where the coordinates' own rounding is near the tolerance)
            foreach (Similarity s in Similarity.All().Where(f => f.Resolution(4) < 1e-8)) {
                double moved = Share(Invariance.Transformed(input, s), Invariance.Transformed(Block(), s), s.Scale);
                if (s.IsExact) Assert.Equal(share, moved);
                else Assert.InRange(moved, share - 0.003, share + 0.003);
            }
        }

        // the block's triangles do not fit together (some stored twice), so a second repair may follow: not for the sheet on it, but for one that is farther away
        [Theory]
        [InlineData(0.5, false)]
        [InlineData(20, true)]
        public void ASecondRepair_FollowsOnlyWhereSomethingIsLost(double gap, bool second)
        {
            DMesh3 input = Joined(Block(), Sheet(gap * 1e-4)), block = Block();
            foreach (int tid in block.TriangleIndices().Where(t => t % 9 == 0)) {
                Index3i t = block.GetTriangle(tid);
                input.AppendTriangle(input.AppendVertex(block.GetVertex(t.a)), input.AppendVertex(block.GetVertex(t.b)), input.AppendVertex(block.GetVertex(t.c)));
            }
            MeshRobustRepair r = Repaired(input), again = Repaired(input), before = Repaired(input, true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.InRange(Invariance.Volume(r.Mesh), 8 * 0.999, 8 * 1.001);
            Assert.Equal(second, SecondRan(r));
            Assert.True(SecondRan(before));
            Assert.Equal("", Invariance.Difference(r.Mesh, again.Mesh));
        }
        static bool SecondRan(MeshRobustRepair r) => r.SecondReadingSkipped || r.PhaseMilliseconds.Keys.Any(k => k.StartsWith("full_", StringComparison.Ordinal));
        static MeshRobustRepair Repaired(DMesh3 input, bool layersLost = false)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, LayersCountAsLost = layersLost };
            Assert.True(r.Apply(), r.ResultReason);
            return r;
        }

        // on a block without a bottom, and on its upper side alone: the winding number in the plate is lower there, and the line through it leads into the block and never out
        [Theory]
        [InlineData(-0.5)]
        [InlineData(0.5)]
        public void AThinPlateThatIsGone_IsLost_AlsoOnAnOpenSurface(double lowest)
        {
            DMesh3 open = Block(), plate = Plate(0.3e-4, 0.3e-4);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriNormal(t).z < lowest) open.RemoveTriangle(t);
            double lost = Share(Joined(open, plate), open, layers: false);
            Assert.True(lost > 0.15);
            Assert.InRange(Share(Joined(open, plate), open), 0.99 * lost, 1.01 * lost);
            Assert.InRange(Share(Joined(open, Sheet(0.5e-4)), open), 0, 0.005);
        }

        // no wall is gone where only sheets are: one that faces the surface, two above each other that face the same way, and one of only 3 % of the surface
        [Fact]
        public void SheetsAlone_AreNoWall()
        {
            DMesh3 facing = Sheet(0.5e-4), small = Sheet(0.5e-4);
            facing.ReverseOrientation();
            foreach (int t in small.TriangleIndices().ToArray())
                if (small.GetTriCentroid(t).x > -0.3) small.RemoveTriangle(t);
            foreach (DMesh3 sheets in new[] { facing, Joined(Sheet(0.3e-4), Sheet(0.7e-4)), small }) {
                Assert.InRange(Share(Joined(Block(), sheets), Block(), layers: false), 0.02, 0.2);
                Assert.InRange(Share(Joined(Block(), sheets), Block()), 0, 0.005);
            }
        }
    }
}

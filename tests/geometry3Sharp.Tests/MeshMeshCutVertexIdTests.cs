using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

#pragma warning disable CS0618 // MeshMeshCut and MeshBoolean are obsolete; what they report as done must still be right

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshMeshCut put a face region back with new vertex ids and went on with the old ones: a later segment was taken for
    /// present or cut between wrong vertices, a piece inside CutMesh stayed, Status was Ok and no segment counted as failed.
    /// </summary>
    public class MeshMeshCutVertexIdTests
    {
        static readonly AxisAlignedBox3d TargetBox = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(10, 10, 10));

        static DMesh3 Box(AxisAlignedBox3d box) => new TrivialBox3Generator() { Box = new Box3d(box) }.Generate().MakeDMesh();

        static AxisAlignedBox3d Cutter(double x, double y, double z, double dx, double dy, double dz) =>
            new AxisAlignedBox3d(new Vector3d(x, y, z), new Vector3d(x + dx, y + dy, z + dz));

        /// <summary> boxes on half integers that cross the surface of the target box, without a coplanar face </summary>
        static List<AxisAlignedBox3d> CrossingCutters(int count)
        {
            var random = new Random(7);
            var list = new List<AxisAlignedBox3d>();
            while (list.Count < count) {
                var c = Cutter(random.Next(-5, 14) + 0.5, random.Next(-5, 14) + 0.5, random.Next(-5, 14) + 0.5,
                               random.Next(1, 10), random.Next(1, 10), random.Next(1, 10));
                if (TargetBox.Intersects(c) && !TargetBox.Contains(c) && !c.Contains(TargetBox))
                    list.Add(c);
            }
            return list;
        }

        static double Overlap(double a0, double a1, double b0, double b1) => Math.Max(0, Math.Min(a1, b1) - Math.Max(a0, b0));

        /// <summary> the surface of the target box outside c </summary>
        static double AreaOutside(AxisAlignedBox3d c)
        {
            double area = 0;
            for (int k = 0; k < 3; ++k) {
                int u = (k + 1) % 3, v = (k + 2) % 3;
                foreach (double plane in new[] { TargetBox.Min[k], TargetBox.Max[k] }) {
                    area += 100;
                    if (plane > c.Min[k] && plane < c.Max[k])
                        area -= Overlap(0, 10, c.Min[u], c.Max[u]) * Overlap(0, 10, c.Min[v], c.Max[v]);
                }
            }
            return area;
        }

        static MeshMeshCut Cut(MeshMeshCut op, DMesh3 target, DMesh3 tool)
        {
            op.Target = target;
            op.CutMesh = tool;
            op.Compute();
            op.RemoveContained();
            Assert.Equal(MeshMeshCut.CutStatus.Ok, op.Status);
            Assert.Equal(0, op.FailedSegmentInsertions);
            return op;
        }

        static double Area(DMesh3 mesh) => mesh.TriangleIndices().Sum(t => mesh.GetTriArea(t));

        /// <summary> the piece inside the tool is gone, and CutVertices has every vertex of the rim that leaves </summary>
        static void AssertCut(MeshMeshCut op, double expectedArea, string name)
        {
            Assert.True(Math.Abs(Area(op.Target) - expectedArea) < 1e-6 * expectedArea, name + ": area " + Area(op.Target) + ", expected " + expectedArea);
            var cutVertices = new HashSet<int>(op.CutVertices);
            Assert.True(MeshIterators.BoundaryVertices(op.Target).All(cutVertices.Contains), name + ": a rim vertex is not in CutVertices");
        }

        [Fact]
        public void CrossingBoxes_LoseEveryPieceInsideTheTool()
        {
            foreach (AxisAlignedBox3d c in CrossingCutters(150))
                AssertCut(Cut(new MeshMeshCut(), Box(TargetBox), Box(c)), AreaOutside(c), c.ToString());
        }

        [Fact]
        public void TheSameInstance_CutsAgain_LikeAFreshOne()
        {
            var op = new MeshMeshCut();
            foreach (AxisAlignedBox3d c in CrossingCutters(30)) {
                MeshMeshCut reused = Cut(op, Box(TargetBox), Box(c));
                MeshMeshCut fresh = Cut(new MeshMeshCut(), Box(TargetBox), Box(c));
                Assert.Equal("", Invariance.Difference(fresh.Target, reused.Target));
                Assert.Equal(fresh.CutVertices.OrderBy(v => v), reused.CutVertices.OrderBy(v => v));
            }
        }

        // (without the frame that is turned, tiny and far away at once: there this floating point cut can fail to insert a
        // segment, and says so in FailedSegmentInsertions)
        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void CrossingBoxes_AreCut_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (AxisAlignedBox3d c in CrossingCutters(30)) {
                DMesh3 tool = Invariance.Transformed(Box(c), s);
                MeshMeshCut op = Cut(new MeshMeshCut { VertexSnapTol = s.ApplyLength(1e-5) }, Invariance.Transformed(Box(TargetBox), s), tool);
                op.Target = Invariance.MappedBack(op.Target, s);
                AssertCut(op, AreaOutside(c), frame + " " + c);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(Cut(new MeshMeshCut(), Box(TargetBox), Box(c)).Target, op.Target));
            }
        }

        // MeshBoolean cuts both meshes with this class: the pieces left behind kept the two halves from closing
        [Fact]
        public void MeshBoolean_ClosesCrossingBoxes()
        {
            foreach (AxisAlignedBox3d c in CrossingCutters(150)) {
                var op = new MeshBoolean { Target = Box(TargetBox), Tool = Box(c) };
                Assert.True(op.Compute(), "open: " + c);
                double volume = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
                double shared = Overlap(0, 10, c.Min.x, c.Max.x) * Overlap(0, 10, c.Min.y, c.Max.y) * Overlap(0, 10, c.Min.z, c.Max.z);
                Assert.Equal(1000 + c.Volume - shared, volume, 6);
            }
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.LostParts (#3499): a refused repair names every separate part of the input that its result lacks. </summary>
    public class MeshRobustRepairNamedLostPartsTests
    {
        // a unit box without the first skip triangles
        static DMesh3 OpenBox(Vector3d lo, int skip)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(lo + 0.5 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (int t in m.TriangleIndices().Take(skip).ToList())
                m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

        static DMesh3 Disc(Vector3d c, double r, int n)
        {
            var m = new DMesh3();
            int o = m.AppendVertex(c);
            int[] v = Enumerable.Range(0, n).Select(i => m.AppendVertex(c + new Vector3d(r * Math.Cos(2 * Math.PI * i / n), r * Math.Sin(2 * Math.PI * i / n), 0))).ToArray();
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(o, v[i], v[(i + 1) % n]);
            return m;
        }

        // an open box and two loose discs; the triangles of the discs are 10..21 and 22..29
        static DMesh3 BoxWithTwoDiscs()
        {
            DMesh3 m = OpenBox(Vector3d.Zero, 2);
            MeshEditor.Append(m, Disc(new Vector3d(2, 2, 2), 0.01, 12));
            MeshEditor.Append(m, Disc(new Vector3d(-3, 0, 1), 0.02, 8));
            return m;
        }

        [Fact]
        public void EveryLostPart_IsNamed_WithItsTrianglesBoxAndShare()
        {
            DMesh3 input = BoxWithTwoDiscs();
            double area = MeshMeasurements.AreaT(input, input.TriangleIndices());
            var r = new MeshRobustRepair(new DMesh3(input));
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Equal(2, r.LostParts.Count);
            Assert.Equal(Enumerable.Range(10, 12), r.LostParts[0].TriangleIds);
            Assert.Equal(Enumerable.Range(22, 8), r.LostParts[1].TriangleIds);
            foreach (MeshRobustRepair.LostPart p in r.LostParts) {
                Assert.True(p.Open);
                Assert.Equal(MeshMeasurements.AreaT(input, p.TriangleIds) / area, p.AreaShare, 12);
                AxisAlignedBox3d box = MeshMeasurements.BoundsT(input, p.TriangleIds);
                Assert.Equal(box.Min, p.Bounds.Min);        // (in the input's coordinates: the working frame is a power of two)
                Assert.Equal(box.Max, p.Bounds.Max);
            }
        }

        [Fact]
        public void ASuccess_AndACancel_NameNothing_AndAReusedInstanceResets()
        {
            var r = new MeshRobustRepair(BoxWithTwoDiscs());
            Assert.False(r.Apply());
            int[][] first = r.LostParts.Select(p => p.TriangleIds.ToArray()).ToArray();
            r.Mesh = BoxWithTwoDiscs();
            Assert.False(r.Apply());
            Assert.Equal(first, r.LostParts.Select(p => p.TriangleIds.ToArray()));
            r.Mesh = OpenBox(Vector3d.Zero, 2);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Empty(r.LostParts);
            r.Mesh = BoxWithTwoDiscs();
            r.CancelF = () => true;
            Assert.False(r.Apply());
            Assert.Empty(r.LostParts);
            // (cancelled after the check has refused the result)
            r.Mesh = BoxWithTwoDiscs();
            r.CancelF = () => r.ResultPath != MeshRobustRepair.ResultPaths.None;
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Empty(r.LostParts);
        }

        [Fact]
        public void AClosedLostPart_IsNamedAsClosed()
        {
            DMesh3 input = OpenBox(Vector3d.Zero, 0), kept = new DMesh3(input);
            MeshEditor.Append(input, OpenBox(new Vector3d(5, 0, 0), 0));
            var r = new MeshRobustRepair(input) { RepairF = m => new DMesh3(kept), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, MinVolumeIoU = 0.1 };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostSeparatePart, r.ResultReason);
            MeshRobustRepair.LostPart lost = Assert.Single(r.LostParts);
            Assert.False(lost.Open);
            Assert.Equal(Enumerable.Range(12, 12), lost.TriangleIds);
            Assert.Equal(0.5, lost.AreaShare, 12);
        }

        [Fact]
        public void ALostPartWhoseHoleWasCapped_HasItsOwnTrianglesOnly()
        {
            // a box with a curved sheet through it (capped before the repair) and a box apart; the first is taken out of the result
            DMesh3 input = RobustRepairCurvedSheetFrameTests.BoxWithCurvedSheet();
            int own = input.TriangleCount;
            double size = input.GetBounds().MaxDim, middle = input.GetBounds().Max.x + size;
            MeshEditor.Append(input, OpenBox(new Vector3d(middle + size, 0, 0), 0));
            double end = input.GetBounds().Max.x;
            var r = new MeshRobustRepair(new DMesh3(input)) {
                AfterApplyCoreTestHook = result => {
                    double cut = result.GetBounds().Max.x * (middle / end);         // (in the working frame)
                    if (result.GetBounds().Min.x < cut)
                        foreach (int t in result.TriangleIndices().Where(t => result.GetTriCentroid(t).x < cut).ToList())
                            result.RemoveTriangle(t, true, false);
                }
            };
            Assert.False(r.Apply());
            Assert.Equal(1, r.CurvedSheetsCapped);
            Assert.Equal(Enumerable.Range(0, own), Assert.Single(r.LostParts).TriangleIds);
        }

        [Fact]
        public void Invariant_UnderSimilarities()
        {
            DMesh3 input = BoxWithTwoDiscs();
            foreach (Similarity s in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, s));
                Assert.False(r.Apply(), s.ToString());
                Assert.True(r.LostParts.Count == 2, s + ": " + r.ResultReason);
                Assert.Equal(Enumerable.Range(10, 12), r.LostParts[0].TriangleIds);
                AxisAlignedBox3d box = MeshMeasurements.BoundsT(Invariance.Transformed(input, s), r.LostParts[1].TriangleIds);
                Assert.True(box.Min.Distance(r.LostParts[1].Bounds.Min) <= 1e-12 * (box.DiagonalLength + box.Min.Length), s.ToString());
            }
        }
    }
}

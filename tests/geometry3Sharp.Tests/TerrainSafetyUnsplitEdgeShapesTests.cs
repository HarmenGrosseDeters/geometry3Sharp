using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>The safe part of a terrain triangle with an edge that cannot be split (two triangles on the same three
    /// corners), for each way the contour cuts it: one corner safe, two corners safe, many sources.</summary>
    public class TerrainSafetyUnsplitEdgeShapesTests
    {
        static TerrainSafetyLines Run(Vector3d[] corners, IEnumerable<List<Vector3d>> sources, TerrainSafetyLines.Modes mode, double tolerance)
        {
            var mesh = new DMesh3();
            foreach (Vector3d v in corners) mesh.AppendVertex(v);
            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(0, 2, 1);
            var lines = new TerrainSafetyLines(mesh, sources, 1.0) { Mode = mode, Tolerance = tolerance };
            lines.Compute();
            return lines;
        }

        static List<Vector3d> At(params Vector3d[] points) { return new List<Vector3d>(points); }

        static void AssertRefused(TerrainSafetyLines lines)
        {
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, lines.Status);
            Assert.False(lines.DistanceGuaranteed);
        }

        static void AssertKept(TerrainSafetyLines lines)
        {
            Assert.True(lines.Status == TerrainSafetyLines.Statuses.Success, lines.Error);
            Assert.True(lines.DistanceGuaranteed);
        }

        static readonly Vector3d[] Flat = { new Vector3d(0, 0, 0), new Vector3d(20, 0, 0), new Vector3d(0, 20, 0) };

        [Theory]
        [InlineData(TerrainSafetyLines.Modes.Horizontal)]
        [InlineData(TerrainSafetyLines.Modes.Guaranteed)]
        public void OneSafeCorner_SourceBesideItsEdge_Refuses(TerrainSafetyLines.Modes mode)
        {
            // the source on the narrow end leaves one corner safe; the second one lies beside the edge of that corner, far
            // from the contour
            Vector3d[] narrow = { new Vector3d(0, 0, 0), new Vector3d(20, -0.2, 0), new Vector3d(20, 0.2, 0) };
            foreach (int side in new[] { 1, -1 }) {
                AssertRefused(Run(narrow, new[] { At(new Vector3d(20, 0, 0)), At(new Vector3d(6, side * 0.56, 0)) }, mode, 0.05));
                AssertKept(Run(narrow, new[] { At(new Vector3d(20, 0, 0)), At(new Vector3d(6, side * 1.36, 0)) }, mode, 0.05));
            }
        }

        [Theory]
        [InlineData(TerrainSafetyLines.Modes.Horizontal)]
        [InlineData(TerrainSafetyLines.Modes.Guaranteed)]
        public void TwoSafeCorners_SourceBesideEitherCutEdge_Refuses(TerrainSafetyLines.Modes mode)
        {
            Vector3d[] narrow = { new Vector3d(0, 0, 0), new Vector3d(20, -1, 0), new Vector3d(20, 1, 0) };
            foreach (int side in new[] { 1, -1 }) {
                AssertRefused(Run(narrow, new[] { At(narrow[0]), At(new Vector3d(14, side * 1.2, 0)) }, mode, 0.05));
                AssertKept(Run(narrow, new[] { At(narrow[0]), At(new Vector3d(14, side * 2.0, 0)) }, mode, 0.05));
            }
        }

        [Theory]
        [InlineData(TerrainSafetyLines.Modes.Horizontal)]
        [InlineData(TerrainSafetyLines.Modes.Guaranteed)]
        public void TwoSafeCorners_OneSource_ContourKeepsTheDistance_IsNotRefused(TerrainSafetyLines.Modes mode)
        {
            Vector3d[] narrow = { new Vector3d(0, 0, 0), new Vector3d(14, -0.7, 0), new Vector3d(14, 0.7, 0) };
            AssertKept(Run(narrow, new[] { At(narrow[0]) }, mode, 0.05));
        }

        [Theory]
        [InlineData(TerrainSafetyLines.Modes.Horizontal)]
        [InlineData(TerrainSafetyLines.Modes.Guaranteed)]
        public void ManySources_SearchReachesTheWholeTriangle_Refuses(TerrainSafetyLines.Modes mode)
        {
            // more than 256 segments, so that the sources are searched with the grid
            var far = new List<List<Vector3d>>();
            for (int i = 0; i < 300; ++i)
                far.Add(At(new Vector3d(100 + 0.1 * i, 100, 0), new Vector3d(100.1 + 0.1 * i, 100, 0)));
            AssertKept(Run(Flat, far, mode, 0.05));
            var beside = new List<List<Vector3d>>(far) { At(new Vector3d(14, -0.5, 0)) };
            AssertRefused(Run(Flat, beside, mode, 0.05));
        }

        [Fact]
        public void SourceAboveTheTriangle_PromiseIsIn3dForGuaranteedAndInPlanForHorizontal()
        {
            // the source lies 3 above the triangle: far enough in 3D, not in plan
            var above = new[] { At(new Vector3d(5, 5, 3)) };
            AssertKept(Run(Flat, above, TerrainSafetyLines.Modes.Guaranteed, 0.05));
            AssertRefused(Run(Flat, above, TerrainSafetyLines.Modes.Horizontal, 0.05));
        }

        [Fact]
        public void VerticalTriangle_SourceBehindItsCutInPlan_IsNotRefused()
        {
            // without plan area the side tests are rounding noise; both sources lie outside the safe part by the safety distance
            Vector3d[] corners = {
                new Vector3d(1.1707325413032952, -1.6624446058805042, 1.068122432239103),
                new Vector3d(-2.214988234087354, 2.7978033357289633, 0.12836899032274685),
                new Vector3d(1.3448304490738, -1.8917960161964689, -1.027203967753613) };
            var sources = new[] {
                At(new Vector3d(0.5988764290247675, -0.9090983564713802, 0.09978429340038886)),
                At(new Vector3d(0.7763061789547707, -1.1428390366414007, -0.6162716517228874)) };
            AssertKept(Run(corners, sources, TerrainSafetyLines.Modes.Horizontal, 0.7));
        }
    }
}

using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LargeCellContour works out its quads ahead on several threads (#3201): the mesh and its ids must be those of the way one by one.
    /// </summary>
    [Collection("LargeCellContour switches")]     // (its statics)
    public class MeshOffsetLargeCellsPlannedQuadsTests
    {
        [Theory]
        [InlineData(0.15)] [InlineData(-0.12)]
        public void PlannedQuads_GiveTheMeshOfTheOnesMadeOneByOne(double d)
        {
            // a ball with waves on a thin plate, turned: cells of several sizes, saddles, long triangles
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 14 }.Generate().MakeDMesh();
            foreach (int v in ball.VertexIndices()) { Vector3d p = ball.GetVertex(v); ball.SetVertex(v, (1 + 0.12 * Math.Sin(7 * p.x) * Math.Cos(6 * p.y)) * p); }
            DMesh3 m = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(0, 0, -2), new Vector3d(3, 2, 0.4)) }.Generate().MakeDMesh();
            MeshEditor.Append(m, ball);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            Func<bool, MeshOffset> run = parallel => {
                var o = new MeshOffset(m, d) { RelativeCellSize = 0.5, UseParallel = parallel, LargerCells = true, MaxLargerShare = 1 };
                Assert.True(o.Compute() && o.UsedLargerCells, o.LargerReason);
                return o;
            };
            MeshOffset serial = run(false);
            Assert.True(serial.SelfIntersectionFree);
            Assert.True(serial.Result.TriangleCount > 4 * LargeCellContour.PlanLeast, serial.Result.TriangleCount + " triangles");
            Assert.True(serial.LargerMaker.CellShare < 1, "cells of one size only");
            int leastBefore = LargeCellContour.PlanLeast;
            LargeCellContour.PlanLeast = int.MaxValue;
            MeshOffset oneByOne;
            try { oneByOne = run(true); } finally { LargeCellContour.PlanLeast = leastBefore; }
            Assert.Equal("", Invariance.Difference(serial.Result, oneByOne.Result));
            int batchBefore = LargeCellContour.PlanBatch;
            try {
                foreach (int batch in new[] { batchBefore, 1000, 4097 }) {
                    LargeCellContour.PlanBatch = batch;
                    MeshOffset planned = run(true);
                    Assert.Equal("", Invariance.Difference(serial.Result, planned.Result));
                    Assert.Equal(serial.BandDeviation, planned.BandDeviation);
                    Assert.Equal(serial.NonManifoldTriangles, planned.NonManifoldTriangles);
                }
            } finally { LargeCellContour.PlanBatch = batchBefore; }
        }

        // Triangles below the area floor go away in place, also where the surface cuts only a corner of a large cell, so that the vertex of the cell has nowhere to go but inwards (#3201)
        [Fact]
        public void Needles_AreRemovedInPlace()
        {
            int found = 0;
            double before = LargeCellContour.AreaFloorFactor;
            LargeCellContour.AreaFloorFactor = 1e4;
            try {
                for (int k = 0; k < 12; ++k) {
                    DMesh3 m = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, new Vector3d(3, 2, 0.3)) }.Generate().MakeDMesh();
                    MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 20 + 5 * k));
                    var o = new MeshOffset(m, 0.2) { RelativeCellSize = 0.25, LargerCells = true, MaxLargerShare = 1 };
                    Assert.True(o.Compute() && o.UsedLargerCells, o.LargerReason);
                    if (o.LargerMaker.NeedlesFound == 0) continue;
                    ++found;
                    Assert.True(o.LargerMaker.NeedlesRemoved, k + ": " + o.LargerMaker.NeedlesFound + " needles stay");
                    Assert.True(o.BandCertified && o.SurfaceComplete);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
                }
            } finally { LargeCellContour.AreaFloorFactor = before; }
            Assert.True(found >= 3, found + " cases with needles");
        }
    }
}

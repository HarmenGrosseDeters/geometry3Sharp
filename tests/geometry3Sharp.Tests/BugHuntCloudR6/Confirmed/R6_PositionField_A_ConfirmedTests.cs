using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_PositionField_A_ConfirmedTests
    {
        // the flat square [0,2] x [0,2] in z = 0: vertex 0 is the centre, 1..8 the rim counterclockwise from (0,0); normal +z.
        // Rim: corners 1, 3, 5, 7 (turn 90 degrees) and edge middles 2, 4, 6, 8 (turn 0).
        static DMesh3 Square()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(2, 0, 0));
            m.AppendVertex(new Vector3d(2, 1, 0)); m.AppendVertex(new Vector3d(2, 2, 0)); m.AppendVertex(new Vector3d(1, 2, 0));
            m.AppendVertex(new Vector3d(0, 2, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            for (int i = 1; i <= 8; ++i) Assert.True(m.AppendTriangle(0, i, i % 8 + 1) >= 0, "premise: triangle " + i);
            return m;
        }

        static CrossField FieldOf(DMesh3 m)
        {
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            return cf;
        }

        // HasPosition: "vertex vid has a position (the last Compute() succeeded and the vertex has a field)". After a Compute() that ended with
        // InvalidInput the last Compute() did not succeed, so it is false for every vertex. The code keeps the vertex map of the failed run and
        // answers true (Origin(vid) then throws a NullReferenceException).
        [Fact]
        public void HasPosition_IsTrueAfterAFailedCompute()
        {
            DMesh3 m = Square();
            var pf = new PositionField(m, FieldOf(m)) { TargetEdgeLength = 1 };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.HasPosition(0), "premise: a position after the successful run");

            pf.SpacingFactors = new double[] { 1, 1 };      // too short: a documented refusal
            Assert.Equal(PositionFieldStatus.InvalidInput, pf.Compute());
            Assert.False(pf.Success);
            int has = 0;
            for (int v = 0; v < m.MaxVertexID; ++v) if (pf.HasPosition(v)) has++;
            Assert.True(has == 0, "HasPosition is true for " + has + " of 9 vertices although the last Compute() failed (" + pf.Error + "), expected 0");
        }

        static int Corners(DMesh3 m, CrossField cf, double cornerAngle)
        {
            var pf = new PositionField(m, cf) { TargetEdgeLength = 1, CornerAngleDegrees = cornerAngle };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.Equal(9, pf.L0.N);
            int corners = 0;
            for (int i = 0; i < pf.L0.N; ++i) if (pf.L0.Kind[i] == 2) corners++;
            return corners;
        }

        // Orientation: "the unit orientation q of the lattice at vid (cross direction 0 of the field; at a boundary or crease vertex the feature direction is
        // exact)". At the edge middle (1,0) direction 0 of the field is (0,1,0) (the edge to vertex 0, already exactly perpendicular to the
        // boundary), so nothing has to be snapped and Orientation is (0,1,0). The code returns (0,-1,0): with t = n x q along d the direction is
        // q = -n x t = -n x d, but Prepare() takes +n x d.
        [Fact]
        public void Orientation_IsTheOppositeOfFieldDirection0_WhereItIsPerpendicularToTheBoundary()
        {
            DMesh3 m = Square();
            CrossField cf = FieldOf(m);
            var pf = new PositionField(m, cf) { TargetEdgeLength = 1 };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.HasPosition(2));
            Vector3d q = cf.VertexDirection(2, 0), o = pf.Orientation(2);
            Assert.True(q.y > 0.999999, "premise: the field direction 0 at (1,0) is (0,1,0), it is " + q);
            Assert.True(Math.Abs(o.Length - 1) < 1e-9, "premise: a unit vector");
            Assert.True(o.Dot(q) > 0.999, "Orientation " + o + " against cross direction 0 " + q + ": dot product " + o.Dot(q) + ", expected 1");
        }
    }
}

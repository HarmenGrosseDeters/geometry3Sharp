using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_PositionField_B_ConfirmedTests
    {
        // flat 4 x 4 grid of unit squares in z = 0, normal +z, vertex (i, j) has the id 5 j + i; the diagonals run from (i+1, j) to (i, j+1),
        // so the neighbour of a vertex of the top row with the lowest id is the one straight below it
        static DMesh3 Grid()
        {
            var m = new DMesh3();
            for (int j = 0; j <= 4; ++j)
                for (int i = 0; i <= 4; ++i) m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i) {
                    int a = 5 * j + i, b = a + 1, c = a + 5, d = a + 6;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(b, d, c);
                }
            return m;
        }

        static CrossField FieldOf(DMesh3 m)
        {
            var cf = new CrossField(m);
            CrossFieldStatus st = cf.Compute();
            Assert.True(st == CrossFieldStatus.Success, "premise: cross field " + st + " " + cf.Error);
            return cf;
        }

        // Promise (PositionField.Orientation): "the unit orientation q of the lattice at vid (cross direction 0 of the field; at a boundary or crease
        // vertex the feature direction is exact)". Snapping turns q by at most 45 degrees, so q . direction0 >= 0.707; here the field already follows
        // the boundary, so it is 1. By hand at the vertex (2, 4) of the top boundary: n = z, direction 0 = -y, t = n x q = x, boundary along x.
        // The boundary is along t, so with t = d the orientation is q = t x n = -(n x d) = -y. Prepare() takes +(n x d) = +y: direction 2.
        [Fact]
        public void Orientation_IsTheOppositeOfDirection0_WhereTheBoundaryRunsAlongT()
        {
            DMesh3 m = Grid();
            CrossField cf = FieldOf(m);
            int v = 5 * 4 + 2;
            Vector3d q0 = cf.VertexDirection(v, 0), n = cf.VertexNormal(v);
            Assert.True(n.z > 0.999, "premise: normal " + n);
            Assert.True(Math.Abs(q0.y) > 0.999, "premise: direction 0 is perpendicular to the top boundary, it is " + q0);
            var pf = new PositionField(m, cf) { TargetEdgeLength = 2 };
            PositionFieldStatus st = pf.Compute();
            Assert.True(st == PositionFieldStatus.Success, "premise: position field " + st + " " + pf.Error);
            Assert.True(pf.HasPosition(v), "premise: the vertex has a position");
            Vector3d q = pf.Orientation(v);
            Assert.True(q.Dot(q0) > 0.7, "Orientation " + q + " is not cross direction 0 " + q0 + ": dot product " + q.Dot(q0) + ", expected 1");
        }

        // Promise (PositionField.HasPosition): "vertex vid has a position (the last Compute() succeeded and the vertex has a field)".
        // The second Compute() is refused (SpacingFactors shorter than the vertex ids), so no vertex has a position: false is right.
        [Fact]
        public void HasPosition_IsTrueAfterARefusedCompute()
        {
            DMesh3 m = Grid();
            CrossField cf = FieldOf(m);
            var pf = new PositionField(m, cf) { TargetEdgeLength = 2 };
            PositionFieldStatus st = pf.Compute();
            Assert.True(st == PositionFieldStatus.Success, "premise: position field " + st + " " + pf.Error);
            Assert.True(pf.HasPosition(0), "premise: the vertex has a position after the success");
            pf.SpacingFactors = new double[3];
            st = pf.Compute();
            Assert.True(st == PositionFieldStatus.InvalidInput, "premise: the short SpacingFactors are refused, status " + st);
            int count = 0;
            foreach (int v in m.VertexIndices()) if (pf.HasPosition(v)) count++;
            Assert.True(count == 0, "HasPosition is true for " + count + " of 25 vertices after a refused Compute(), expected 0");
        }

        // Promise (PositionField.CornerAngleDegrees): "a boundary or crease vertex where the feature curve turns by more than this angle is a corner";
        // Compute() accepts every angle >= 0 ("CornerAngleDegrees >= 0"). The boundary of the square turns by 90 degrees at the vertex 0, which is not
        // more than 300, so it is no corner (Kind 1), as with 180. The code tests cos(turn) < cos(300) = 0.5: cos(90) = 0 < 0.5 gives a corner (Kind 2).
        [Fact]
        public void CornerAngleAbove180_MakesASquareCornerALatticePoint()
        {
            DMesh3 m = Grid();
            CrossField cf = FieldOf(m);
            var pf = new PositionField(m, cf) { TargetEdgeLength = 2, CornerAngleDegrees = 180 };
            PositionFieldStatus st = pf.Compute();
            Assert.True(st == PositionFieldStatus.Success, "premise: position field " + st + " " + pf.Error);
            Assert.True(pf.L0.Kind[pf.ToCompact[0]] == 1, "premise: with 180 degrees nothing is a corner, kind " + pf.L0.Kind[pf.ToCompact[0]]);
            pf.CornerAngleDegrees = 300;
            st = pf.Compute();
            if (st == PositionFieldStatus.InvalidInput) return;     // refusing the angle, as QuadRemesher does, is a valid fix too
            Assert.True(st == PositionFieldStatus.Success, "premise: position field " + st + " " + pf.Error);
            int kind = pf.L0.Kind[pf.ToCompact[0]];
            Assert.True(kind == 1, "a turn of 90 degrees is a corner with CornerAngleDegrees = 300: kind " + kind + ", expected 1");
        }
    }
}

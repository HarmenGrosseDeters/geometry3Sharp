using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraph2OpenContractTests
    {
        // S8: SetVertexColor on a deleted vertex ID neither throws (as in Debug) nor ignores safely (as SetVertex does);
        // in Release it silently writes to colors and increments Timestamp.
        [Fact]
        public void SetVertexColor_OnDeletedVertexId_ThrowsOrDoesNotMutateTimestamp()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            int v1 = g.AppendVertex(new Vector2d(1, 0));
            int e0 = g.AppendEdge(v0, v1);
            g.EnableVertexColors(Vector3f.One);
            g.RemoveEdge(e0, true); // deletes v0 and v1

            Assert.False(g.IsVertex(v0));
            int tsBefore = g.Timestamp;

            bool threw = false;
            try {
                g.SetVertexColor(v0, new Vector3f(0.5f, 0.5f, 0.5f));
            } catch (Exception) {
                threw = true;
            }

            Assert.True(
                threw || g.Timestamp == tsBefore,
                string.Format("Expected exception or unchanged Timestamp ({0}) for deleted vID={1}, but silently mutated Timestamp to {2}.",
                    tsBefore, v0, g.Timestamp));
        }

        // S9: GetVertexColor on out-of-range invalid ID silently reads uninitialized slack memory (0,0,0) in Release.
        [Fact]
        public void GetVertexColor_OutOfRangeVertexIdWithColorsEnabled_ThrowsOrReturnsDefaultOne()
        {
            DGraph2 g = new DGraph2();
            g.AppendVertex(new Vector2d(0, 0));
            g.EnableVertexColors(new Vector3f(0.2f, 0.4f, 0.6f));

            // vID = 10 is out of range (MaxVertexID == 1), yet < 682 (first DVector block)
            bool threw = false;
            Vector3f color = Vector3f.Zero;
            try {
                color = g.GetVertexColor(10);
            } catch (Exception) {
                threw = true;
            }

            Assert.True(
                threw || color == Vector3f.One,
                string.Format("Expected exception or Vector3f.One for out-of-range vID=10, but silently returned ({0}, {1}, {2}).", color.x, color.y, color.z));
        }

        // S11: OpeningAngle on tiny but strictly non-zero edges (1e-17) returns invalidValue because Normalize uses absolute Epsilon.
        [Fact]
        public void OpeningAngle_VerySmallNonZeroEdges_Returns90Degrees()
        {
            DGraph2 g = new DGraph2();
            int vA = g.AppendVertex(new Vector2d(1e-17, 0));
            int vM = g.AppendVertex(new Vector2d(0, 0));
            int vB = g.AppendVertex(new Vector2d(0, 1e-17));
            g.AppendEdge(vA, vM);
            g.AppendEdge(vM, vB);

            double angle = g.OpeningAngle(vM);
            Assert.True(
                Math.Abs(angle - 90.0) < 1e-6,
                string.Format("Expected OpeningAngle == 90.0 for 1e-17 right angle, got {0}.", angle));
        }

        // S16: AppendPolygon(GeneralPolygon2d) throws NullReferenceException on default-constructed GeneralPolygon2d (Outer == null).
        [Fact]
        public void AppendPolygon_DefaultGeneralPolygonWithNullOuter_DoesNotThrowNullReference()
        {
            DGraph2 g = new DGraph2();
            GeneralPolygon2d empty = new GeneralPolygon2d();

            g.AppendPolygon(empty);

            Assert.Equal(0, g.VertexCount);
            Assert.Equal(0, g.EdgeCount);
        }

        // S18: AppendVertex(Vector2d, Vector3f) silently ignores the explicit color when vertex colors were not enabled.
        [Fact]
        public void AppendVertex_WithExplicitColorWhenColorsDisabled_PreservesColor()
        {
            DGraph2 g = new DGraph2();
            Vector3f red = new Vector3f(1f, 0f, 0f);
            int v = g.AppendVertex(new Vector2d(0, 0), red);

            Assert.Equal(red, g.GetVertexColor(v));
        }

        // S19: AppendPolygon with a 1-vertex Polygon2d leaves an orphan isolated vertex after a failed self-edge append.
        [Fact]
        public void AppendPolygon_SingleVertexPolygon_DoesNotLeaveOrphanVertex()
        {
            DGraph2 g = new DGraph2();
            Polygon2d single = new Polygon2d();
            single.AppendVertex(new Vector2d(1, 2));

            g.AppendPolygon(single);

            Assert.Equal(0, g.VertexCount);
            Assert.Equal(0, g.EdgeCount);
        }

        // S20: Copy constructor DGraph2(DGraph2 copy) does not preserve allocated unused MaxGroupID.
        [Fact]
        public void CopyConstructor_WithAllocatedUnusedEdgeGroups_PreservesMaxGroupId()
        {
            DGraph2 src = new DGraph2();
            src.AllocateEdgeGroup(); // 0
            src.AllocateEdgeGroup(); // 1
            src.AllocateEdgeGroup(); // 2 -> MaxGroupID == 3
            int v0 = src.AppendVertex(new Vector2d(0, 0));
            int v1 = src.AppendVertex(new Vector2d(1, 0));
            src.AppendEdge(v0, v1, 0);

            DGraph2 copy = new DGraph2(src);

            Assert.Equal(src.MaxGroupID, copy.MaxGroupID);
        }

        // S21: CheckValidity ignores NaN vertex colors when HasVertexColors is enabled.
        [Fact]
        public void CheckValidity_WithNaNVertexColor_ReturnsFalse()
        {
            DGraph2 g = new DGraph2();
            int v0 = g.AppendVertex(new Vector2d(0, 0));
            g.EnableVertexColors(Vector3f.One);
            g.SetVertexColor(v0, new Vector3f(float.NaN, 0f, 0f));

            bool ok = g.CheckValidity(DGraph.FailMode.ReturnOnly);
            Assert.False(ok, "Expected CheckValidity to return false when a vertex color contains NaN.");
        }
    }
}

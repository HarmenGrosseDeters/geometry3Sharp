using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reducer.PreventSelfIntersections keeps its grid current with in-place updates of the triangles that stay after a collapse, and keeps the finite and
    /// degenerate state of each candidate triangle with the grid entry's version (#2229). The reduction is bit for bit the one with the entries removed and
    /// inserted again (SelfIntersectionGridInPlace = false), and no stored state is stale.
    /// </summary>
    public class ReducerSiGridInPlaceTests
    {
        public static IEnumerable<object[]> Cases()
        {
            yield return new object[] { "flat ring with islands", 40 };
            yield return new object[] { "overlapping spheres", 800 };
            yield return new object[] { "touching boxes", 194 };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void InPlaceUpdate_SameReductionAsRemoveAndInsert(string name, int target)
        {
            DMesh3 input = DefectFreeReduceTests.UnionQueryMesh(name);
            DMesh3 reference = new DMesh3(input), fast = new DMesh3(input), unchecked_ = new DMesh3(input);
            new Reducer(reference) { PreventSelfIntersections = true, SelfIntersectionGridInPlace = false }.ReduceToTriangleCount(target);
            var r = new Reducer(fast) { PreventSelfIntersections = true };
            Assert.True(r.SelfIntersectionGridInPlace);        // the default
            r.ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(reference, fast));
            Assert.Equal("", r.TriangleGridDifference());
            Assert.Equal("", r.CandidateStateDifference());
            // the check refuses collapses here: without it the reduction differs
            new Reducer(unchecked_).ReduceToTriangleCount(target);
            Assert.NotEqual("", Invariance.Difference(unchecked_, fast));
        }

        // a Reducer that exposes the grid and the candidate state to the test
        sealed class Probe : Reducer
        {
            public Probe(DMesh3 m) : base(m) { PreventSelfIntersections = true; }
            public void Prepare() { ensure_triangle_grid(); }
            public bool Unusable(int tid)
            {
                Index3i t = mesh.GetTriangle(tid);
                Triangle3d C = new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
                return candidate_unusable(tid, ref C);
            }
            // moves a vertex and updates the grid entries of its triangles, as a collapse does for the kept vertex
            public void Move(int vid, Vector3d p, bool inPlace)
            {
                mesh.SetVertex(vid, p);
                foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                    Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero, p2 = Vector3d.Zero;
                    mesh.GetTriVertices(tid, ref p0, ref p1, ref p2);
                    var box = new AxisAlignedBox3d(p0); box.Contain(p1); box.Contain(p2);
                    if (inPlace) triangleGrid.Update(tid, box); else triangleGrid.Insert(tid, box);
                }
            }
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CandidateState_FollowsTheTriangleWhenItsGridEntryChanges(bool inPlace)
        {
            // a triangle that becomes degenerate (its vertex moved onto the line of the other two) and then healthy again; the state seen by the check follows
            DMesh3 m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.5, 0));
            int t = m.AppendTriangle(a, b, c);
            var p = new Probe(m);
            p.Prepare();
            Assert.False(p.Unusable(t));
            p.Move(c, new Vector3d(0.5, 0, 0), inPlace);
            Assert.True(p.Unusable(t));
            p.Move(c, new Vector3d(0.5, 0.25, 0), inPlace);
            Assert.False(p.Unusable(t));
            p.Move(c, new Vector3d(double.NaN, 0.25, 0), inPlace);
            Assert.True(p.Unusable(t));
            Assert.Equal("", p.CandidateStateDifference());
        }

        [Fact]
        public void GridVersion_CountsInsertsAndUpdatesOfOneId()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var box = new AxisAlignedBox3d(new Vector3d(0.1, 0.1, 0.1), new Vector3d(0.4, 0.4, 0.4));
            Assert.Equal(0, grid.VersionOf(3));
            grid.Insert(3, box);
            Assert.Equal(1, grid.VersionOf(3));
            grid.Insert(5, box);
            Assert.Equal(1, grid.VersionOf(5));
            Assert.Equal(1, grid.VersionOf(3));
            // the same cells: updated in place, still a new version
            grid.Update(3, new AxisAlignedBox3d(new Vector3d(0.2, 0.2, 0.2), new Vector3d(0.5, 0.5, 0.5)));
            Assert.Equal(2, grid.VersionOf(3));
            // other cells: inserted again
            grid.Update(3, new AxisAlignedBox3d(new Vector3d(2.2, 0.2, 0.2), new Vector3d(2.5, 0.5, 0.5)));
            Assert.Equal(3, grid.VersionOf(3));
            // a removed triangle keeps its count, a later insert goes on from it
            grid.Remove(3);
            Assert.Equal(3, grid.VersionOf(3));
            grid.Insert(3, box);
            Assert.Equal(4, grid.VersionOf(3));
            Assert.Equal(1, grid.VersionOf(5));
        }
    }
}

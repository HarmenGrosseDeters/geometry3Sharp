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
            new Reducer(reference) { PreventSelfIntersections = true, StepBackError = 0, SelfIntersectionGridInPlace = false }.ReduceToTriangleCount(target);
            var r = new Reducer(fast) { PreventSelfIntersections = true, StepBackError = 0 };
            Assert.True(r.SelfIntersectionGridInPlace);        // the default
            r.ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(reference, fast));
            // as clean as the input (closed and manifold where it is; the flat ring is open by construction), finite; the guard adds no intersection (the input of these cases may have some)
            Assert.Equal(MeshRobustRepair.NotCleanReason(input, false), MeshRobustRepair.NotCleanReason(fast, false));
            Assert.True(MeshRepairMetrics.SelfIntersections(fast) <= MeshRepairMetrics.SelfIntersections(input));
            Assert.True(Invariance.AllFinite(fast));
            Assert.Equal("", r.TriangleGridDifference());
            Assert.Equal("", r.CandidateStateDifference());
            // the check refuses collapses here: without it the reduction differs
            new Reducer(unchecked_) { CheckSelfIntersections = false, StepBackError = 0 }.ReduceToTriangleCount(target);
            Assert.NotEqual("", Invariance.Difference(unchecked_, fast));
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void LocalizedGrid_SameReductionAsRemoveAndInsert(string name, int target)
        {
            // the self-intersection check restricted to the vertices of one half (a localized grid, entries come and go with the marked region)
            DMesh3 input = DefectFreeReduceTests.UnionQueryMesh(name);
            bool[] mask = new bool[input.MaxVertexID];
            AxisAlignedBox3d bounds = input.GetBounds();
            foreach (int v in input.VertexIndices())
                mask[v] = input.GetVertex(v).x <= bounds.Center.x;
            DMesh3 reference = new DMesh3(input), fast = new DMesh3(input);
            new Reducer(reference) { PreventSelfIntersections = true, SelfIntersectionGridInPlace = false, LocalizedSelfIntersectionVertices = mask }.ReduceToTriangleCount(target);
            var r = new Reducer(fast) { PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = mask };
            r.ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(reference, fast));
            Assert.Equal(MeshRobustRepair.NotCleanReason(input, false), MeshRobustRepair.NotCleanReason(fast, false));
            Assert.Equal("", r.CandidateStateDifference());
        }

        // (Invariance.Difference compares with ==, which is false for NaN)
        static string BitDifference(DMesh3 a, DMesh3 b)
        {
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount || a.MaxVertexID != b.MaxVertexID)
                return "counts differ";
            foreach (int v in a.VertexIndices()) {
                if (b.IsVertex(v) == false) return "vertex " + v + " missing";
                Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
                if (BitConverter.DoubleToInt64Bits(p.x) != BitConverter.DoubleToInt64Bits(q.x) || BitConverter.DoubleToInt64Bits(p.y) != BitConverter.DoubleToInt64Bits(q.y)
                    || BitConverter.DoubleToInt64Bits(p.z) != BitConverter.DoubleToInt64Bits(q.z))
                    return "vertex " + v + " differs";
            }
            foreach (int t in a.TriangleIndices())
                if (b.IsTriangle(t) == false || a.GetTriangle(t) != b.GetTriangle(t)) return "triangle " + t + " differs";
            return "";
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void LocalizedGrid_WithNonFiniteVertex_SameReductionAsRemoveAndInsert(string name, int target)
        {
            // a collapse next to a NaN vertex gets a ring box that is not finite and touches no entry of the localized grid; the finite triangles
            // that then become non-finite must not keep a cached "usable" state (the exact predicates throw on non-finite input)
            for (int k = 1; k <= 4; ++k) {
                DMesh3 input = DefectFreeReduceTests.UnionQueryMesh(name);
                bool[] mask = new bool[input.MaxVertexID];
                AxisAlignedBox3d bounds = input.GetBounds();
                foreach (int v in input.VertexIndices())
                    mask[v] = input.GetVertex(v).x <= bounds.Center.x;
                var ids = input.VertexIndices().ToList();
                for (int i = 0; i < k; ++i)
                    input.SetVertex(ids[(i + 1) * ids.Count / (k + 1)], new Vector3d(double.NaN, 0, 0));
                DMesh3 reference = new DMesh3(input), fast = new DMesh3(input);
                new Reducer(reference) { PreventSelfIntersections = true, SelfIntersectionGridInPlace = false, LocalizedSelfIntersectionVertices = mask }.ReduceToTriangleCount(target);
                var r = new Reducer(fast) { PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = mask };
                r.ReduceToTriangleCount(target);
                Assert.Equal("", BitDifference(reference, fast));
                Assert.Equal("", r.CandidateStateDifference());
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void ReusedReducer_SameAsFreshOnesAfterTheMeshChanged(string name, int target)
        {
            // one instance reduces twice; between the two a vertex is moved onto a neighbour (its triangles become degenerate): the second grid counts its versions
            // from the start again, and a state kept from the first run must not be taken for the changed triangles
            DMesh3 input = DefectFreeReduceTests.UnionQueryMesh(name);
            DMesh3 reused = new DMesh3(input);
            var r = new Reducer(reused) { PreventSelfIntersections = true };
            r.ReduceToTriangleCount(2 * target);
            DMesh3 copy = new DMesh3(reused);
            foreach (int vid in new[] { reused.VertexIndices().ElementAt(reused.VertexCount / 3), reused.VertexIndices().ElementAt(2 * reused.VertexCount / 3) }) {
                int w = reused.VtxVerticesItr(vid).First();
                Vector3d p = reused.GetVertex(w);
                reused.SetVertex(vid, p); copy.SetVertex(vid, p);
            }
            DMesh3 fresh = new DMesh3(copy);
            r.ReduceToTriangleCount(target);
            new Reducer(fresh) { PreventSelfIntersections = true, SelfIntersectionGridInPlace = false }.ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(fresh, reused));
            Assert.Equal("", r.CandidateStateDifference());
            // (and the run is repeatable: the same input again gives the same bits)
            DMesh3 again = new DMesh3(copy);
            new Reducer(again) { PreventSelfIntersections = true }.ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(fresh, again));
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Reduction_IsTheSameInEveryFrame(string name, int target)
        {
            // the 2^k scales (and the other exact frames) give the reduction of the base frame, bit for bit
            DMesh3 source = DefectFreeReduceTests.UnionQueryMesh(name);
            DMesh3 reference = new DMesh3(source);
            new Reducer(reference) { PreventSelfIntersections = true }.ReduceToTriangleCount(target);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Invariance.Transformed(source, s);
                new Reducer(mesh) { PreventSelfIntersections = true }.ReduceToTriangleCount(target);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(reference, Invariance.MappedBack(mesh, s)));
                Assert.Equal(MeshRobustRepair.NotCleanReason(Invariance.Transformed(source, s), false), MeshRobustRepair.NotCleanReason(mesh, false));
            }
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

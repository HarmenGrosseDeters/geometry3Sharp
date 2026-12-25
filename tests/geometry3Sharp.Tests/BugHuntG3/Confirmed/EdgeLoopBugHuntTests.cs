using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class EdgeLoopBugHuntTests
    {
        private static DMesh3 MakeUnitQuadMesh()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        private static DMesh3 MakeEquilateralTriangleMesh(double side)
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(side, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0.5 * side, 0.5 * Math.Sqrt(3.0) * side, 0));
            mesh.AppendTriangle(v0, v1, v2);
            return mesh;
        }

        private static DMesh3 MakeBeveledUnitSquareMesh(double bevel)
        {
            DMesh3 mesh = new DMesh3();
            Vector3d[] pts = new Vector3d[] {
                new Vector3d(bevel, 0, 0),
                new Vector3d(1.0 - bevel, 0, 0),
                new Vector3d(1.0, bevel, 0),
                new Vector3d(1.0, 1.0 - bevel, 0),
                new Vector3d(1.0 - bevel, 1.0, 0),
                new Vector3d(bevel, 1.0, 0),
                new Vector3d(0, 1.0 - bevel, 0),
                new Vector3d(0, bevel, 0)
            };
            int center = mesh.AppendVertex(new Vector3d(0.5, 0.5, 0));
            int[] ring = new int[pts.Length];
            for (int i = 0; i < pts.Length; ++i)
                ring[i] = mesh.AppendVertex(pts[i]);
            for (int i = 0; i < ring.Length; ++i)
                mesh.AppendTriangle(center, ring[i], ring[(i + 1) % ring.Length]);
            return mesh;
        }

        private static string DescribeOutcome(Exception ex, bool result)
        {
            return ex != null ? ("threw " + ex.GetType().Name) : ("returned " + result);
        }

        // Root cause 1: CountWithinTolerance uses strict '< tol' instead of '<= tol',
        // rejecting exact matches at tol == 0 and exact-boundary matches at dist == tol
        // (contradicting IsSameLoop's own 'Distance > tolerance' verification loop).
        [Fact]
        public void CountWithinTolerance_And_IsSameLoop_ExactZeroAndBoundaryTolerance()
        {
            DMesh3 mesh1 = MakeUnitQuadMesh();
            EdgeLoop loop1 = EdgeLoop.FromVertices(mesh1, new int[] { 0, 1, 2, 3 });

            int lastZero;
            int countZero = loop1.CountWithinTolerance(new Vector3d(0, 0, 0), 0.0, out lastZero);

            DMesh3 mesh2 = MakeUnitQuadMesh();
            for (int v = 0; v < 4; ++v)
                mesh2.SetVertex(v, mesh2.GetVertex(v) + new Vector3d(0.25, 0, 0));
            EdgeLoop loop2 = EdgeLoop.FromVertices(mesh2, new int[] { 0, 1, 2, 3 });

            int lastExact;
            int countExact = loop2.CountWithinTolerance(new Vector3d(0, 0, 0), 0.25, out lastExact);

            bool sameAtZeroTol = loop1.IsSameLoop(loop1, false, 0.0);
            bool sameAtExactTol = loop1.IsSameLoop(loop2, false, 0.25);

            Assert.True(
                countZero == 1 && lastZero == 0 &&
                countExact == 1 && lastExact == 0 &&
                sameAtZeroTol && sameAtExactTol,
                string.Format(
                    "Expected countZero=1 (last=0), countExact=1 (last=0), sameAtZeroTol=True, sameAtExactTol=True; " +
                    "actual countZero={0} (last={1}), countExact={2} (last={3}), sameAtZeroTol={4}, sameAtExactTol={5}.",
                    countZero, lastZero, countExact, lastExact, sameAtZeroTol, sameAtExactTol));
        }

        // Root cause 2: IsSameLoop requires a unique (count == 1) starting vertex instead of trying
        // all candidate cyclic alignments, so loop.IsSameLoop(loop) returns false whenever every
        // vertex has a neighbor within tolerance.
        [Fact]
        public void IsSameLoop_IdenticalValidLoopsWithCloseNeighborsOrLargeTolerance_ReturnsTrue()
        {
            DMesh3 smallTriMesh = MakeEquilateralTriangleMesh(5e-9);
            EdgeLoop smallLoop = EdgeLoop.FromVertices(smallTriMesh, new int[] { 0, 1, 2 });
            bool smallSameDefaultTol = smallLoop.IsSameLoop(smallLoop);

            DMesh3 beveledMesh = MakeBeveledUnitSquareMesh(2e-9);
            EdgeLoop beveledLoop = EdgeLoop.FromVertices(beveledMesh, new int[] { 1, 2, 3, 4, 5, 6, 7, 8 });
            bool beveledSameDefaultTol = beveledLoop.IsSameLoop(beveledLoop);

            DMesh3 unitTriMesh = MakeEquilateralTriangleMesh(1.0);
            EdgeLoop unitLoop = EdgeLoop.FromVertices(unitTriMesh, new int[] { 0, 1, 2 });
            bool unitSameLargeTol = unitLoop.IsSameLoop(unitLoop, false, 1.5);

            Assert.True(
                smallSameDefaultTol && beveledSameDefaultTol && unitSameLargeTol,
                string.Format(
                    "Expected all identical loops to satisfy IsSameLoop==True; " +
                    "actual small5e-9(defaultTol)={0}, beveledUnitSquare(defaultTol)={1}, unitTri(tol=1.5)={2}.",
                    smallSameDefaultTol, beveledSameDefaultTol, unitSameLargeTol));
        }

        // Root cause 3: IsBoundaryLoop, IsInternalLoop, and CorrectOrientation call IsBoundaryEdge(eid)
        // on FindEdge(...) without checking IsVertex(...) or eid != DMesh3.InvalidID (relying on
        // Debug.Assert stripped in Release), crashing with ArgumentOutOfRangeException instead of returning false.
        [Fact]
        public void IsBoundaryLoop_IsInternalLoop_CorrectOrientation_MissingOrDeletedEdgeReturnsFalseInsteadOfThrowing()
        {
            DMesh3 mesh = MakeUnitQuadMesh();
            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2, 3 });

            // testMesh has all 4 live vertices 0..3, with triangle (0,1,2) removed so edges (0,1),(1,2) are absent.
            DMesh3 testMesh = new DMesh3(mesh);
            testMesh.RemoveTriangle(0, false, false);

            bool rTestMesh = false;
            Exception exTestMesh = Record.Exception(() => { rTestMesh = loop.IsBoundaryLoop(testMesh); });

            // Now remove triangle (0,1,2) from loop.Mesh itself (non-compact DMesh3 with deleted vertex 1 and edges).
            mesh.RemoveTriangle(0, true, false);

            bool rBoundary = false;
            Exception exBoundary = Record.Exception(() => { rBoundary = loop.IsBoundaryLoop(); });

            bool rInternal = false;
            Exception exInternal = Record.Exception(() => { rInternal = loop.IsInternalLoop(); });

            bool rOrient = false;
            Exception exOrient = Record.Exception(() => { rOrient = loop.CorrectOrientation(); });

            Assert.True(
                exTestMesh == null && !rTestMesh &&
                exBoundary == null && !rBoundary &&
                exInternal == null && !rInternal &&
                exOrient == null && !rOrient,
                string.Format(
                    "Expected all calls to return False without throwing; actual: " +
                    "IsBoundaryLoop(testMesh)={0}, IsBoundaryLoop()={1}, IsInternalLoop()={2}, CorrectOrientation()={3}.",
                    DescribeOutcome(exTestMesh, rTestMesh),
                    DescribeOutcome(exBoundary, rBoundary),
                    DescribeOutcome(exInternal, rInternal),
                    DescribeOutcome(exOrient, rOrient)));
        }

        // Root cause 4: GetVertexSpan range guard uses 'count > N - 1' and omits 'count < 0',
        // rejecting valid count == N (full loop / (N-1)-edge open span) and returning non-null span for count < 0.
        [Fact]
        public void GetVertexSpan_FullLoopCountAndNegativeCount()
        {
            DMesh3 mesh = MakeUnitQuadMesh();
            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2, 3 });

            int[] fullBuf = new int[4];
            int[] fullSpan = loop.GetVertexSpan(0, 4, fullBuf);

            int[] negBuf = new int[4];
            int[] negSpan = loop.GetVertexSpan(0, -1, negBuf);

            bool fullOk = fullSpan != null
                && fullSpan[0] == 0 && fullSpan[1] == 1 && fullSpan[2] == 2 && fullSpan[3] == 3;
            bool negOk = negSpan == null;

            Assert.True(
                fullOk && negOk,
                string.Format(
                    "Expected GetVertexSpan(0, 4, buf) to return [0,1,2,3] and GetVertexSpan(0, -1, buf) to return null; " +
                    "actual fullSpan={0}, negSpan={1}.",
                    fullSpan == null ? "null" : "[" + string.Join(",", fullSpan) + "]",
                    negSpan == null ? "null" : "non-null"));
        }

        // Root cause 5: CheckValidity(FailMode.ReturnOnly) does not stop/skip after recording is_ok = false
        // and never checks Mesh.IsEdge(Edges[ei]) before Mesh.GetEdgeV(Edges[ei]), so it throws
        // IndexOutOfRangeException / ArgumentOutOfRangeException instead of returning false.
        [Fact]
        public void CheckValidity_ReturnOnly_DoesNotThrowOnMismatchedLengthsOrInvalidIds()
        {
            DMesh3 mesh = MakeUnitQuadMesh();
            int e01 = mesh.FindEdge(0, 1);
            int e12 = mesh.FindEdge(1, 2);
            int e23 = mesh.FindEdge(2, 3);

            // Case 1: Vertices.Length != Edges.Length (explicitly checked on line 358).
            EdgeLoop mismatched = new EdgeLoop(mesh, new int[] { 0, 1, 2 }, new int[] { e01, e12 }, false);
            bool okMismatch = true;
            Exception exMismatch = Record.Exception(() => { okMismatch = mismatched.CheckValidity(FailMode.ReturnOnly); });

            // Case 2: Edges contains DMesh3.InvalidID produced by VertexLoopToEdgeLoop on non-adjacent vertices.
            int[] nonAdjVerts = new int[] { 0, 1, 3 };
            EdgeLoop invalidEdgeLoop = new EdgeLoop(mesh, nonAdjVerts, EdgeLoop.VertexLoopToEdgeLoop(mesh, nonAdjVerts), false);
            bool okInvalidEdge = true;
            Exception exInvalidEdge = Record.Exception(() => { okInvalidEdge = invalidEdgeLoop.CheckValidity(FailMode.ReturnOnly); });

            // Case 3: Vertices contains DMesh3.InvalidID produced by FromEdges on non-adjacent edges.
            EdgeLoop invalidVertLoop = EdgeLoop.FromEdges(mesh, new int[] { e01, e23 });
            bool okInvalidVert = true;
            Exception exInvalidVert = Record.Exception(() => { okInvalidVert = invalidVertLoop.CheckValidity(FailMode.ReturnOnly); });

            Assert.True(
                exMismatch == null && !okMismatch &&
                exInvalidEdge == null && !okInvalidEdge &&
                exInvalidVert == null && !okInvalidVert,
                string.Format(
                    "Expected CheckValidity(FailMode.ReturnOnly) to return False without throwing; actual: " +
                    "mismatchedLengths={0}, invalidEdgeId={1}, invalidVertexId={2}.",
                    DescribeOutcome(exMismatch, okMismatch),
                    DescribeOutcome(exInvalidEdge, okInvalidEdge),
                    DescribeOutcome(exInvalidVert, okInvalidVert)));
        }

        // Root cause 6: FromEdges does not check consecutive edge adjacency, closing wrap-around edge,
        // or repeated consecutive edges, silently returning corrupt EdgeLoops that fail CheckValidity().
        [Fact]
        public void FromEdges_UnclosedOrBacktrackingEdges_ShouldNotSilentlyReturnInvalidEdgeLoop()
        {
            DMesh3 mesh = MakeUnitQuadMesh();
            int e01 = mesh.FindEdge(0, 1);
            int e12 = mesh.FindEdge(1, 2);
            int e23 = mesh.FindEdge(2, 3);

            // Open chain of 3 connected edges (not closed: e23 connects 2-3, not 2-0).
            EdgeLoop openLoop = null;
            Exception exOpen = Record.Exception(() => { openLoop = EdgeLoop.FromEdges(mesh, new int[] { e01, e12, e23 }); });
            bool openValid = exOpen == null && openLoop.CheckValidity(FailMode.ReturnOnly);

            // Closed backtracking slit [e01, e12, e12, e01]: vertex 2 is lost (Vertices becomes [0,1,1,1]).
            EdgeLoop slitLoop = null;
            Exception exSlit = Record.Exception(() => { slitLoop = EdgeLoop.FromEdges(mesh, new int[] { e01, e12, e12, e01 }); });
            bool slitValid = exSlit == null && slitLoop.CheckValidity(FailMode.ReturnOnly);

            Assert.True(
                (exOpen != null || openValid) && (exSlit != null || slitValid),
                string.Format(
                    "FromEdges silently returned invalid EdgeLoops instead of throwing or producing valid loops: " +
                    "openChain V=[{0}] E=[{1}] CheckValidity={2}; " +
                    "backtrackingSlit V=[{3}] E=[{4}] CheckValidity={5}.",
                    openLoop == null ? "threw" : string.Join(",", openLoop.Vertices),
                    openLoop == null ? "threw" : string.Join(",", openLoop.Edges),
                    openValid,
                    slitLoop == null ? "threw" : string.Join(",", slitLoop.Vertices),
                    slitLoop == null ? "threw" : string.Join(",", slitLoop.Edges),
                    slitValid));
        }

        // Root cause 7: Missing minimum vertex-count (N < 3) validation in FromVertices (both overloads),
        // IsBoundaryLoop, IsInternalLoop, and CheckValidity lets 0-vertex and 2-vertex loops return
        // normally with contradictory/invalid results.
        [Fact]
        public void DegenerateShortLoops_ZeroAndTwoVertices_SilentlyProduceContradictoryInvalidResults()
        {
            DMesh3 mesh = MakeUnitQuadMesh();
            int e01 = mesh.FindEdge(0, 1);

            EdgeLoop emptyFromVerts = null;
            Exception exEmpty = Record.Exception(() => { emptyFromVerts = EdgeLoop.FromVertices(mesh, new int[0]); });

            EdgeLoop empty = new EdgeLoop(mesh, new int[0], new int[0], false);
            bool emptyBoundary = empty.IsBoundaryLoop();
            bool emptyInternal = empty.IsInternalLoop();
            bool emptyValid = empty.CheckValidity(FailMode.ReturnOnly);

            EdgeLoop twoVert = null;
            Exception exTwo = Record.Exception(() => { twoVert = EdgeLoop.FromVertices(mesh, new int[] { 0, 1 }); });

            EdgeLoop twoVertAuto = null;
            Exception exTwoAuto = Record.Exception(() => { twoVertAuto = EdgeLoop.FromVertices(mesh, new int[] { 1, 0 }, true); });

            EdgeLoop twoDirect = new EdgeLoop(mesh, new int[] { 0, 1 }, new int[] { e01, e01 }, false);
            bool twoBoundary = twoDirect.IsBoundaryLoop();
            bool twoValid = twoDirect.CheckValidity(FailMode.ReturnOnly);

            Assert.True(
                exEmpty != null && !emptyBoundary && !emptyInternal && !emptyValid &&
                exTwo != null && exTwoAuto != null && !twoBoundary && !twoValid,
                string.Format(
                    "Short degenerate loops (<3 vertices) returned contradictory/invalid results: " +
                    "FromVertices(0v)={0}, empty(0v) IsBoundaryLoop={1}, IsInternalLoop={2}, CheckValidity={3}; " +
                    "FromVertices(2v)={4}, FromVertices(2v,auto)={5}, twoVert(2v) IsBoundaryLoop={6}, CheckValidity={7}.",
                    exEmpty != null ? ("threw " + exEmpty.GetType().Name) : ("returned " + emptyFromVerts.VertexCount + "v"),
                    emptyBoundary, emptyInternal, emptyValid,
                    exTwo != null ? ("threw " + exTwo.GetType().Name) : ("returned V=[" + string.Join(",", twoVert.Vertices) + "] E=[" + string.Join(",", twoVert.Edges) + "]"),
                    exTwoAuto != null ? ("threw " + exTwoAuto.GetType().Name) : ("returned V=[" + string.Join(",", twoVertAuto.Vertices) + "] E=[" + string.Join(",", twoVertAuto.Edges) + "]"),
                    twoBoundary, twoValid));
        }
    }
}

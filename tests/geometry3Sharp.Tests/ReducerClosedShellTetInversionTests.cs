using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3069: guards against a 6-to-4 closed bipyramid-to-tetrahedron collapse inverting or flattening a closed shell
    /// (which pairwise PreventSelfIntersections cannot detect because every pair of triangles in a tetrahedron shares an edge,
    /// and which normal-flip/fold checks can miss when absorbed reference normals cancel).
    /// </summary>
    public class ReducerClosedShellTetInversionTests
    {
        static DMesh3 ThinTrunk()
        {
            DMesh3 input = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(2, 0.5, 0.5)),
                EdgeVertices = 9,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            foreach (int v in input.VertexIndices().ToArray()) {
                Vector3d p = input.GetVertex(v);
                double s = Math.Abs(p.x) < 1.0 - 1e-9 ? 0.25 : 1;
                input.SetVertex(v, new Vector3d(p.x, s * p.y, s * p.z));
            }
            return input;
        }

        // Consistently oriented closed 6-triangle bipyramid:
        //   0=v3 (deg 3), 1=v4 (deg 4), 2=c, 3=d, 4=e
        //   triangles: (v3,v4,c), (v4,v3,d), (v3,c,d), (c,v4,e), (v4,d,e), (d,c,e)
        static DMesh3 Bipyramid(Vector3d p3, Vector3d p4, Vector3d pC, Vector3d pD, Vector3d pE, bool flip = false)
        {
            var m = new DMesh3();
            m.AppendVertex(p3);
            m.AppendVertex(p4);
            m.AppendVertex(pC);
            m.AppendVertex(pD);
            m.AppendVertex(pE);
            int[][] tris = {
                new[] { 0, 1, 2 },
                new[] { 1, 0, 3 },
                new[] { 0, 2, 3 },
                new[] { 2, 1, 4 },
                new[] { 1, 3, 4 },
                new[] { 3, 2, 4 },
            };
            foreach (int[] t in tris)
                m.AppendTriangle(flip ? new Index3i(t[0], t[2], t[1]) : new Index3i(t[0], t[1], t[2]));
            return m;
        }

        static double SignedVolume(DMesh3 m) =>
            MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static ulong HashMesh(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)m.VertexCount);
            Mix((ulong)m.TriangleCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Mix((ulong)v);
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Mix((ulong)t); Mix((ulong)tv.a); Mix((ulong)tv.b); Mix((ulong)tv.c);
            }
            return h;
        }

        static void AssertValidClosedPositive(DMesh3 m, string ctx)
        {
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly), ctx + ": invalid DMesh3");
            Assert.True(m.IsClosed(), ctx + ": not closed");
            Assert.All(m.Vertices(), v => Assert.True(v.IsFinite, ctx + ": non-finite vertex"));
            Assert.True(m.TriangleCount >= 4, ctx + ": fewer than 4 triangles");
            Assert.True(SignedVolume(m) > 0, ctx + $": non-positive volume {SignedVolume(m)}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // Constrain all vertices except freeVert so collapsing edge (v3, v4) keeps vNewPos at the other endpoint.
        static MeshConstraints FixAllExcept(DMesh3 m, int freeVert)
        {
            var cons = new MeshConstraints();
            foreach (int v in m.VertexIndices())
                if (v != freeVert)
                    cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            return cons;
        }

        // Non-convex positive-volume bipyramid where keeping v3 inverts the resulting 4-triangle tetrahedron
        // while every surviving triangle normal still turns less than 90 degrees.
        static DMesh3 NonConvexInvertingBipyramid(bool flip = false)
        {
            // Opposite face tOpp = (d, c, e) = ((1,0,0), (0,0,0), (0,1,0)) lies in z = 0 with normal (0,0,-1);
            // positive tet volume requires apex z > 0.
            // p4 = (0.3, 0.3, 1.0) is inside (z > 0); p3 = (0.8, -0.5, -0.05) is slightly below z = 0 outside edge cd.
            // Total vol6 > 0, but tet(p3, c, d, e) has vol4 < 0.
            return Bipyramid(
                p3: new Vector3d(0.8, -0.5, -0.05),
                p4: new Vector3d(0.3, 0.3, 1.0),
                pC: new Vector3d(0, 0, 0),
                pD: new Vector3d(1, 0, 0),
                pE: new Vector3d(0, 1, 0),
                flip: flip);
        }

        [Theory]
        [InlineData(1e-6, false)]
        [InlineData(1e-6, true)]
        [InlineData(1e-4, false)]
        [InlineData(1e-4, true)]
        [InlineData(1e-3, false)]
        [InlineData(1e-3, true)]
        [InlineData(1e-2, false)]
        [InlineData(1e-2, true)]
        public void ThinTrunk_WithMinCollapseQuality_StaysPositiveAndClean(double minQ, bool preventSI)
        {
            DMesh3 m = ThinTrunk();
            var r = new Reducer(m) { KeepShape = false,
                MinCollapseTriangleQuality = minQ,
                PreventSelfIntersections = preventSI
            };
            r.ReduceToTriangleCount(1);
            AssertValidClosedPositive(m, $"q={minQ} si={preventSI}");
        }

        [Fact]
        public void ThinTrunk_PreventFoldOverOff_PreventSelfIntersectionsOn_StillStaysPositiveAndClean()
        {
            DMesh3 m = ThinTrunk();
            var r = new Reducer(m) { KeepShape = false,
                MinCollapseTriangleQuality = 1e-4,
                PreventFoldOver = false,
                PreventSelfIntersections = true
            };
            r.ReduceToTriangleCount(1);
            AssertValidClosedPositive(m, "foldOff siOn");
        }

        [Fact]
        public void Bipyramid_InvertingCollapse_RefusedByFoldOverOrSelfIntersection_AllowedWhenBothOff()
        {
            // PreventFoldOver = true, PreventSelfIntersections = false -> refused (stays 6 tris, vol > 0)
            DMesh3 mFold = NonConvexInvertingBipyramid();
            Assert.True(mFold.IsClosed() && SignedVolume(mFold) > 0);
            var rFold = new Reducer(mFold) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rFold.SetExternalConstraints(FixAllExcept(mFold, 1));
            rFold.ReduceToTriangleCount(4);
            Assert.Equal(6, mFold.TriangleCount);
            Assert.True(SignedVolume(mFold) > 0);

            // PreventFoldOver = false, PreventSelfIntersections = true -> refused (stays 6 tris, vol > 0)
            DMesh3 mSi = NonConvexInvertingBipyramid();
            var rSi = new Reducer(mSi) { KeepShape = false, PreventFoldOver = false, PreventSelfIntersections = true, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rSi.SetExternalConstraints(FixAllExcept(mSi, 1));
            rSi.ReduceToTriangleCount(4);
            Assert.Equal(6, mSi.TriangleCount);
            Assert.True(SignedVolume(mSi) > 0);

            // FusedFoldCheck = false path still enforces the guard
            DMesh3 mUnfused = NonConvexInvertingBipyramid();
            var rUnfused = new Reducer(mUnfused) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0, FusedFoldCheck = false };
            rUnfused.SetExternalConstraints(FixAllExcept(mUnfused, 1));
            rUnfused.ReduceToTriangleCount(4);
            Assert.Equal(6, mUnfused.TriangleCount);
            Assert.True(SignedVolume(mUnfused) > 0);

            // Both off -> upstream 1.0.324 behavior (proves the fixture collapses to an inverted closed 4-tri tet without the guard)
            DMesh3 mOff = NonConvexInvertingBipyramid();
            var rOff = new Reducer(mOff) { KeepShape = false, PreventFoldOver = false, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rOff.SetExternalConstraints(FixAllExcept(mOff, 1));
            rOff.ReduceToTriangleCount(4);
            Assert.Equal(4, mOff.TriangleCount);
            Assert.True(mOff.IsClosed());
            Assert.True(SignedVolume(mOff) < 0);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Bipyramid_OrientationPreservingCollapse_IsAllowed(bool flip)
        {
            // Collapsing onto v4 (z = +1.0, inside side of tOpp) preserves the sign (+1 or -1) and must be allowed (kills return-true mutant).
            DMesh3 m = NonConvexInvertingBipyramid(flip: flip);
            double volBefore = SignedVolume(m);
            Assert.True(flip ? volBefore < 0 : volBefore > 0);

            var r = new Reducer(m) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = true, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            r.SetExternalConstraints(FixAllExcept(m, 0));
            r.ReduceToTriangleCount(4);
            Assert.Equal(4, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.True(flip ? SignedVolume(m) < 0 : SignedVolume(m) > 0);
        }

        [Fact]
        public void Bipyramid_ReversedDegreeOrder_4_3_IsAlsoRefused()
        {
            // Swap vertex IDs 0 and 1 so GetEdge returns (v4, v3), directly exercising the (na == 4 && nb == 3) branch.
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.3, 0.3, 1.0));     // id 0 = v4 (deg 4)
            m.AppendVertex(new Vector3d(0.8, -0.5, -0.05));  // id 1 = v3 (deg 3)
            m.AppendVertex(new Vector3d(0, 0, 0));           // id 2 = c
            m.AppendVertex(new Vector3d(1, 0, 0));           // id 3 = d
            m.AppendVertex(new Vector3d(0, 1, 0));           // id 4 = e
            m.AppendTriangle(1, 0, 2);
            m.AppendTriangle(0, 1, 3);
            m.AppendTriangle(1, 2, 3);
            m.AppendTriangle(2, 0, 4);
            m.AppendTriangle(0, 3, 4);
            m.AppendTriangle(3, 2, 4);
            Assert.Equal(4, m.GetVtxEdgeCount(0));
            Assert.Equal(3, m.GetVtxEdgeCount(1));
            Assert.True(SignedVolume(m) > 0);

            var r = new Reducer(m) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            r.SetExternalConstraints(FixAllExcept(m, 0));
            r.ReduceToTriangleCount(4);
            Assert.Equal(6, m.TriangleCount);
            Assert.True(SignedVolume(m) > 0);
        }

        [Fact]
        public void Bipyramid_ExactStage_RefusesInversionWhereDoubleVolumeFlipsSign()
        {
            // Cancellation witness: exact det(d - p3, c - p3, e - p3) = -9.7e-16 < 0 (inverted),
            // whereas naive double dot(cross(d - p3, c - p3), e - p3) = +3.73e-13 > 0 (wrong sign).
            // Kills replacing ExactPredicates.VolumeSign with a floating-point signed-volume check.
            Vector3d p3 = new Vector3d(0.8 + 1e9, -0.5 + 1e9, -1e-15);
            Vector3d p4 = new Vector3d(0.8 + 1e9, -0.5 + 1e9, -1.0);
            Vector3d pC = new Vector3d(0.0, 0.0, 0.0);
            Vector3d pD = new Vector3d(1.0, 0.1, 0.0);
            Vector3d pE = new Vector3d(0.3, 1.0, 0.0);

            double naiveDet = (pD - p3).Cross(pC - p3).Dot(pE - p3);
            Assert.True(naiveDet > 0, $"expected naive double det > 0, got {naiveDet}");

            DMesh3 mGuard = Bipyramid(p3, p4, pC, pD, pE);
            var rGuard = new Reducer(mGuard) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rGuard.SetExternalConstraints(FixAllExcept(mGuard, 1));
            rGuard.ReduceToTriangleCount(4);
            Assert.Equal(6, mGuard.TriangleCount);

            DMesh3 mOff = Bipyramid(p3, p4, pC, pD, pE);
            var rOff = new Reducer(mOff) { KeepShape = false, PreventFoldOver = false, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rOff.SetExternalConstraints(FixAllExcept(mOff, 1));
            rOff.ReduceToTriangleCount(4);
            Assert.Equal(4, mOff.TriangleCount);
            Assert.True(mOff.IsClosed());
        }

        [Fact]
        public void Bipyramid_NegativeVolumeCavity_RefusesFlipToPositive()
        {
            DMesh3 mGuard = NonConvexInvertingBipyramid(flip: true);
            Assert.True(SignedVolume(mGuard) < 0);
            var rGuard = new Reducer(mGuard) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rGuard.SetExternalConstraints(FixAllExcept(mGuard, 1));
            rGuard.ReduceToTriangleCount(4);
            Assert.Equal(6, mGuard.TriangleCount);
            Assert.True(SignedVolume(mGuard) < 0);

            DMesh3 mOff = NonConvexInvertingBipyramid(flip: true);
            var rOff = new Reducer(mOff) { KeepShape = false, PreventFoldOver = false, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rOff.SetExternalConstraints(FixAllExcept(mOff, 1));
            rOff.ReduceToTriangleCount(4);
            Assert.Equal(4, mOff.TriangleCount);
            Assert.True(mOff.IsClosed());
            Assert.True(SignedVolume(mOff) > 0);
        }

        [Fact]
        public void Bipyramid_FlatteningToZeroVolume_IsRefused()
        {
            // p3 lies exactly in the plane z = 0 of the opposite face (c, d, e) => vol4 == 0 while vol6 > 0.
            DMesh3 mGuard = Bipyramid(
                p3: new Vector3d(0.8, -0.5, 0.0),
                p4: new Vector3d(0.3, 0.3, 1.0),
                pC: new Vector3d(0, 0, 0),
                pD: new Vector3d(1, 0, 0),
                pE: new Vector3d(0, 1, 0));
            Assert.True(SignedVolume(mGuard) > 0);
            var rGuard = new Reducer(mGuard) { KeepShape = false, PreventFoldOver = true, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rGuard.SetExternalConstraints(FixAllExcept(mGuard, 1));
            rGuard.ReduceToTriangleCount(4);
            Assert.Equal(6, mGuard.TriangleCount);
            Assert.True(SignedVolume(mGuard) > 0);
        }

        [Theory]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        [InlineData(false, false)]
        public void Bipyramid_ZeroVolumeBefore_CollapsingToNonZeroTet_IsNotBlocked(bool preventFold, bool preventSI)
        {
            // Both apices strictly above z = 0 with exact vol6 == 0:
            //   c=(0,0,0), d=(1,0,0), e=(0,1,0) => 6*vol6 = p4.z*(1 - p3.y) + p4.y*p3.z
            //   p3=(0.25, 2.0, 1.0), p4=(0.25, 0.5, 0.5) => 0.5*(1 - 2.0) + 0.5*1.0 = 0.0 (exact binary floats).
            // Collapsing v3 onto v4 yields a non-zero positive tet (6*vol4 = p4.z = +0.5 > 0), so signBefore == 0
            // must skip the guard; removing the signBefore == 0 check (mutant M4) rejects all 4 configs (stays 6).
            DMesh3 m = Bipyramid(
                p3: new Vector3d(0.25, 2.0, 1.0),
                p4: new Vector3d(0.25, 0.5, 0.5),
                pC: new Vector3d(0, 0, 0),
                pD: new Vector3d(1, 0, 0),
                pE: new Vector3d(0, 1, 0));
            Assert.True(m.IsClosed());
            Assert.Equal(0.0, SignedVolume(m));
            var r = new Reducer(m) { KeepShape = false, PreventFoldOver = preventFold, PreventSelfIntersections = preventSI, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            r.SetExternalConstraints(FixAllExcept(m, 0));
            r.ReduceToTriangleCount(4);
            Assert.Equal(4, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.True(SignedVolume(m) > 0);
        }

        [Fact]
        public void NonClosingShell_With3_4_Edge_IsAllowed()
        {
            // Closed 8-triangle mesh built by splitting the bipyramid's closing face (d, c, e) with an interior vertex f:
            // v3 (deg 3) is still adjacent to v4 (deg 4) with identical t0, t1, t3, t4a, t4b templates and the same
            // coordinates (so Bipyramid6Corners vs Tet4Corners reports signBefore=+1, signAfter=-1), but the face across
            // edge (c, d) is (d, c, f) with f != e, so this is NOT a 6-triangle bipyramid.
            // Removing the closing-face check (mutant M11) falsely refuses the collapse (stays 8 triangles).
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.8, -0.5, -0.05)); // 0 = v3 (deg 3)
            m.AppendVertex(new Vector3d(0.3, 0.3, 1.0));    // 1 = v4 (deg 4)
            m.AppendVertex(new Vector3d(0, 0, 0));          // 2 = c
            m.AppendVertex(new Vector3d(1, 0, 0));          // 3 = d
            m.AppendVertex(new Vector3d(0, 1, 0));          // 4 = e
            m.AppendVertex(new Vector3d(0.3, 0.3, -0.5));   // 5 = f
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(1, 0, 3);
            m.AppendTriangle(0, 2, 3);
            m.AppendTriangle(2, 1, 4);
            m.AppendTriangle(1, 3, 4);
            m.AppendTriangle(3, 2, 5);
            m.AppendTriangle(2, 4, 5);
            m.AppendTriangle(4, 3, 5);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            Assert.Equal(8, m.TriangleCount);
            Assert.Equal(3, m.GetVtxEdgeCount(0));
            Assert.Equal(4, m.GetVtxEdgeCount(1));
            Assert.True(SignedVolume(m) > 0);

            int targetEdge = m.FindEdge(0, 1);
            Assert.NotEqual(DMesh3.InvalidID, targetEdge);
            var r = new DirectCollapseReducer(m) { PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            string res = r.TryCollapse(targetEdge, m.GetVertex(0));
            Assert.Equal("Ok_Collapsed", res);
            Assert.Equal(6, m.TriangleCount);
            Assert.True(m.IsClosed());
        }

        sealed class DirectCollapseReducer : Reducer
        {
            public DirectCollapseReducer(DMesh3 m) : base(m) { }
            public string TryCollapse(int edgeId, Vector3d newPos) => CollapseEdge(edgeId, newPos, out _).ToString();
        }

        [Fact]
        public void Bipyramid_InsideMultiComponentMesh_ProtectsOnlyInvertedComponent()
        {
            DMesh3 m = NonConvexInvertingBipyramid();
            // Pin only the bipyramid's non-v4 vertices (0, 2, 3, 4); leave the distant box completely free to reduce.
            var cons = new MeshConstraints();
            foreach (int v in new[] { 0, 2, 3, 4 })
                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(10, 0, 0), new Vector3d(1, 1, 1)), EdgeVertices = 3 }.Generate().MakeDMesh();
            int boxBefore = box.TriangleCount;
            MeshEditor.Append(m, box);

            var r = new Reducer(m) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0, StepBackError = 0 };
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(8);
            var mcc = new MeshConnectedComponents(m);
            mcc.FindConnectedT();
            Assert.Equal(2, mcc.Count);
            int[] sizes = mcc.Components.Select(c => c.Indices.Length).OrderBy(n => n).ToArray();
            Assert.Equal(4, sizes[0]);             // box reduced cleanly from boxBefore to a 4-triangle tetrahedron
            Assert.Equal(6, sizes[1]);             // bipyramid kept at 6 triangles (inversion refused)
            Assert.True(boxBefore > sizes[0]);
            Assert.True(SignedVolume(m) > 0);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        static readonly Lazy<ulong> ThinTrunkIdentityHash = new Lazy<ulong>(() => {
            DMesh3 m = ThinTrunk();
            new Reducer(m) { KeepShape = false, MinCollapseTriangleQuality = 1e-4 }.ReduceToTriangleCount(1);
            AssertValidClosedPositive(m, "identity");
            return HashMesh(m);
        });

        [Theory]
        [MemberData(nameof(Frames))]
        public void ThinTrunk_SimilarityAll_AndPowerOfTwoBitIdentity(string frameName)
        {
            Similarity sim = Similarity.ByName(frameName);
            DMesh3 m = ThinTrunk();
            foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            new Reducer(m) { KeepShape = false, MinCollapseTriangleQuality = 1e-4 }.ReduceToTriangleCount(1);
            AssertValidClosedPositive(m, sim.Name);
            if (sim.IsExact) {
                foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) / sim.Scale);
                Assert.Equal(ThinTrunkIdentityHash.Value, HashMesh(m));
            }
        }

        [Fact]
        public void Reducer_DeterminismAndReuse_AreBitIdentical()
        {
            // Fresh instance baseline
            DMesh3 mFresh = NonConvexInvertingBipyramid();
            var rFresh = new Reducer(mFresh) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rFresh.SetExternalConstraints(FixAllExcept(mFresh, 1));
            rFresh.ReduceToTriangleCount(4);
            Assert.Equal(6, mFresh.TriangleCount);
            ulong hRefused = HashMesh(mFresh);

            // Reuse same Reducer instance on ThinTrunk (idempotent second call)
            DMesh3 mReuse = ThinTrunk();
            var r = new Reducer(mReuse) { KeepShape = false, MinCollapseTriangleQuality = 1e-4 };
            r.ReduceToTriangleCount(1);
            AssertValidClosedPositive(mReuse, "reuse run1");
            ulong h1 = HashMesh(mReuse);
            r.ReduceToTriangleCount(1);
            Assert.Equal(h1, HashMesh(mReuse));
            Assert.Equal(ThinTrunkIdentityHash.Value, h1);

            // Reuse same Reducer instance while toggling PreventFoldOver: refused -> allowed (inverted)
            DMesh3 mToggle = NonConvexInvertingBipyramid();
            var rt = new Reducer(mToggle) { KeepShape = false, PreventFoldOver = true, PreventSelfIntersections = false, MinCollapseTriangleQuality = 0, MinComponentVolumeRelative = 0 };
            rt.SetExternalConstraints(FixAllExcept(mToggle, 1));
            rt.ReduceToTriangleCount(4);
            Assert.Equal(hRefused, HashMesh(mToggle));
            rt.PreventFoldOver = false;
            rt.ReduceToTriangleCount(4);
            Assert.Equal(4, mToggle.TriangleCount);
            Assert.True(SignedVolume(mToggle) < 0);
        }
    }
}

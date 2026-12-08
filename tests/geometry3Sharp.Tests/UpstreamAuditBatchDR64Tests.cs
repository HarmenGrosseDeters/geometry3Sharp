using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, reuse, and determinism tests for Audit Batch D (R64):
    /// DGraph2Util.PathLength, DCurve3BoxTree, EdgeSpan, MeshConnectedComponents,
    /// ArcLengthSoftTranslation, MeshDecomposition, and PointSetHashtable.
    /// </summary>
    public class UpstreamAuditBatchDR64Tests
    {
        static DMesh3 MakeGrid(int n)
        {
            return new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = n }.Generate().MakeDMesh();
        }

        static DGraph2 MakeTriangleGraph(Similarity s)
        {
            var g = new DGraph2();
            int v0 = g.AppendVertex(s.Apply2d(new Vector2d(0, 0)));
            int v1 = g.AppendVertex(s.Apply2d(new Vector2d(3, 0)));
            int v2 = g.AppendVertex(s.Apply2d(new Vector2d(3, 4)));
            g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            g.AppendEdge(v2, v0);
            return g;
        }

        sealed class RecordingComponentManager : IMeshComponentManager
        {
            public readonly List<MeshDecomposition.Component> Components = new List<MeshDecomposition.Component>();
            public void AddComponent(MeshDecomposition.Component C) { Components.Add(C); }
            public void ClearAllComponents() { Components.Clear(); }
        }

        static void AssertComponentsCoverMeshExactly(DMesh3 mesh, List<MeshDecomposition.Component> components, int maxComponentSize)
        {
            var expected = new List<Index3i>();
            foreach (int tid in mesh.TriangleIndices())
                expected.Add(mesh.GetTriangle(tid));

            var actual = new List<Index3i>();
            foreach (MeshDecomposition.Component comp in components) {
                Assert.True(comp.tri_count >= 1 && comp.tri_count <= maxComponentSize);
                Assert.True(comp.source_vertices.Length <= maxComponentSize);
                Assert.Equal(comp.tri_count * 3, comp.triangles.Length);
                foreach (int vid in comp.source_vertices)
                    Assert.True(mesh.IsVertex(vid));
                for (int k = 0; k < comp.tri_count; ++k) {
                    int a = comp.source_vertices[comp.triangles[3 * k]];
                    int b = comp.source_vertices[comp.triangles[3 * k + 1]];
                    int c = comp.source_vertices[comp.triangles[3 * k + 2]];
                    actual.Add(new Index3i(a, b, c));
                }
            }

            Assert.Equal(expected.Count, actual.Count);
            expected.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : (x.b != y.b ? x.b.CompareTo(y.b) : x.c.CompareTo(y.c)));
            actual.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : (x.b != y.b ? x.b.CompareTo(y.b) : x.c.CompareTo(y.c)));
            Assert.Equal(expected, actual);
        }

        // ---- 1. DGraph2Util.PathLength ----

        [Fact]
        public void DGraph2Util_PathLength_EmptyPath_ReturnsZero()
        {
            DGraph2 g = MakeTriangleGraph(Similarity.Identity);
            Assert.Equal(0.0, DGraph2Util.PathLength(g, new List<int>()));
            Assert.Equal(0.0, DGraph2Util.PathLength(g, Array.Empty<int>()));
        }

        [Fact]
        public void DGraph2Util_PathLength_SingleAndMultiVertex_Preserved()
        {
            DGraph2 g = MakeTriangleGraph(Similarity.Identity);
            Assert.Equal(0.0, DGraph2Util.PathLength(g, new[] { 0 }));
            Assert.Equal(3.0, DGraph2Util.PathLength(g, new[] { 0, 1 }), 12);
            Assert.Equal(7.0, DGraph2Util.PathLength(g, new[] { 0, 1, 2 }), 12);
            // Single-vertex path with null graph keeps upstream NullReferenceException.
            Assert.Throws<NullReferenceException>(() => DGraph2Util.PathLength(null, new[] { 0 }));
        }

        [Fact]
        public void DGraph2Util_PathLength_SimilarityInvariance_All2D()
        {
            double refLen = DGraph2Util.PathLength(MakeTriangleGraph(Similarity.Identity), new[] { 0, 1, 2 });
            foreach (Similarity s in Similarity.All2D()) {
                DGraph2 g = MakeTriangleGraph(s);
                Assert.Equal(0.0, DGraph2Util.PathLength(g, Array.Empty<int>()));
                double len = DGraph2Util.PathLength(g, new[] { 0, 1, 2 });
                double scaledBack = len / s.Scale;
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refLen), BitConverter.DoubleToInt64Bits(scaledBack));
                } else {
                    double tol = Math.Max(1e-12, 32 * s.Resolution(5.0));
                    Assert.True(Math.Abs(scaledBack - refLen) <= tol, $"{s.Name}: got {scaledBack:R}, tol {tol:E2}");
                }
            }
        }

        // ---- 2. DCurve3BoxTree ----

        [Fact]
        public void DCurve3BoxTree_OneVertexOpenCurve_PointQueriesReturnVertexAndDistance()
        {
            var v0 = new Vector3d(1, 2, 3);
            var curve = new DCurve3(new List<Vector3d> { v0 }, false);
            var tree = new DCurve3BoxTree(curve);

            Assert.Equal(v0, tree.NearestPoint(Vector3d.Zero));
            Assert.Equal(14.0, tree.DistanceSquared(Vector3d.Zero), 12);
            Assert.Equal(Math.Sqrt(14.0), tree.Distance(Vector3d.Zero), 12);
            Assert.Equal(0.0, tree.DistanceSquared(v0));
            Assert.Equal(0.0, tree.Distance(v0));

            // NaN query on a 1-vertex open curve returns the sole finite vertex in NearestPoint and NaN distances.
            var nanPt = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(v0, tree.NearestPoint(nanPt));
            Assert.True(double.IsNaN(tree.DistanceSquared(nanPt)));
            Assert.True(double.IsNaN(tree.Distance(nanPt)));

            // Segment-based SquaredDistance still reports no segment (-1, double.MaxValue) because SegmentCount == 0.
            double segDistSqr = tree.SquaredDistance(Vector3d.Zero, out int seg, out double segT);
            Assert.Equal(double.MaxValue, segDistSqr);
            Assert.Equal(-1, seg);
        }

        [Fact]
        public void DCurve3BoxTree_EmptyAndClosedOneVertex_Preserved()
        {
            var emptyTree = new DCurve3BoxTree(new DCurve3());
            Assert.Equal(double.MaxValue, emptyTree.DistanceSquared(Vector3d.Zero));
            Assert.Equal(Math.Sqrt(double.MaxValue), emptyTree.Distance(Vector3d.Zero));
            Assert.Throws<ArgumentOutOfRangeException>(() => emptyTree.NearestPoint(Vector3d.Zero));

            var v0 = new Vector3d(1, 2, 3);
            var closedOne = new DCurve3BoxTree(new DCurve3(new List<Vector3d> { v0 }, true));
            Assert.Equal(v0, closedOne.NearestPoint(Vector3d.Zero));
            Assert.Equal(14.0, closedOne.DistanceSquared(Vector3d.Zero), 12);
            Assert.Equal(Math.Sqrt(14.0), closedOne.Distance(Vector3d.Zero), 12);
            // Closed 1-vertex curve keeps upstream NaN behavior via segment query.
            var nanPt = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(double.MaxValue, closedOne.DistanceSquared(nanPt));
            Assert.Throws<ArgumentOutOfRangeException>(() => closedOne.NearestPoint(nanPt));
        }

        [Fact]
        public void DCurve3BoxTree_MultiVertex_BitIdenticalAndSimilarityInvariant()
        {
            var pts = new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 3, 0) };
            var query = new Vector3d(0.75, 0.5, 2);

            var refTree = new DCurve3BoxTree(new DCurve3(pts, false));
            Vector3d refNear = refTree.NearestPoint(query);
            double refDist = refTree.Distance(query);
            Assert.Equal(new Vector3d(0.75, 0, 0), refNear);
            Assert.Equal(Math.Sqrt(4.25), refDist, 12);

            var oneRefTree = new DCurve3BoxTree(new DCurve3(new List<Vector3d> { new Vector3d(1, 2, 3) }, false));
            double oneRefDist = oneRefTree.Distance(Vector3d.Zero);
            double oneRefDistSqr = oneRefTree.DistanceSquared(Vector3d.Zero);

            foreach (Similarity s in Similarity.All()) {
                // One-vertex open curve
                Vector3d v0 = s.Apply(new Vector3d(1, 2, 3));
                Vector3d q1 = s.Apply(Vector3d.Zero);
                var oneTree = new DCurve3BoxTree(new DCurve3(new List<Vector3d> { v0 }, false));
                Assert.Equal(v0, oneTree.NearestPoint(q1));
                double d1 = oneTree.Distance(q1) / s.Scale;
                double d1Sqr = oneTree.DistanceSquared(q1) / (s.Scale * s.Scale);
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(oneRefDist), BitConverter.DoubleToInt64Bits(d1));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(oneRefDistSqr), BitConverter.DoubleToInt64Bits(d1Sqr));
                } else {
                    double tol = Math.Max(1e-11, 64 * s.Resolution(4.0));
                    Assert.True(Math.Abs(d1 - oneRefDist) <= tol, $"{s.Name}: d1={d1:R}");
                    Assert.True(Math.Abs(d1Sqr - oneRefDistSqr) <= 20 * tol, $"{s.Name}: d1Sqr={d1Sqr:R}");
                }

                // Multi-vertex open curve
                var multiTree = new DCurve3BoxTree(new DCurve3(pts.Select(s.Apply).ToList(), false));
                Vector3d nearBack = s.Inverse(multiTree.NearestPoint(s.Apply(query)));
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refNear.x), BitConverter.DoubleToInt64Bits(nearBack.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refNear.y), BitConverter.DoubleToInt64Bits(nearBack.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refNear.z), BitConverter.DoubleToInt64Bits(nearBack.z));
                } else {
                    double tol = Math.Max(1e-11, 64 * s.Resolution(4.0));
                    Assert.True(nearBack.Distance(refNear) <= tol, $"{s.Name}: nearBack={nearBack}");
                }
            }
        }

        // ---- 3, 4, 5. EdgeSpan ----

        [Fact]
        public void EdgeSpan_FromEdges_And_FromVertices_EmptyAndNull_Behavior()
        {
            DMesh3 mesh = MakeGrid(3);
            ArgumentException exE = Assert.Throws<ArgumentException>(() => EdgeSpan.FromEdges(mesh, new List<int>()));
            Assert.Equal(typeof(EdgeSpan), exE.TargetSite?.DeclaringType);

            ArgumentException exV = Assert.Throws<ArgumentException>(() => EdgeSpan.FromVertices(mesh, new List<int>()));
            Assert.Equal(typeof(EdgeSpan), exV.TargetSite?.DeclaringType);

            // Null lists keep upstream NullReferenceException.
            Assert.Throws<NullReferenceException>(() => EdgeSpan.FromEdges(mesh, null));
            Assert.Throws<NullReferenceException>(() => EdgeSpan.FromVertices(mesh, null));
        }

        [Fact]
        public void EdgeSpan_FromVertices_SingleVertex_StillSucceeds()
        {
            DMesh3 mesh = MakeGrid(3);
            EdgeSpan span = EdgeSpan.FromVertices(mesh, new[] { 0 });
            Assert.Equal(1, span.VertexCount);
            Assert.Equal(0, span.EdgeCount);
            Assert.True(span.CheckValidity(FailMode.ReturnOnly));
        }

        [Fact]
        public void EdgeSpan_IsInternalSpan_And_IsBoundarySpan_MissingEdge_ReturnsFalse()
        {
            DMesh3 mesh = MakeGrid(4);
            int far = mesh.VertexIndices().First(v => mesh.FindEdge(0, v) < 0 && v != 0);
            var broken = new EdgeSpan(mesh, new[] { 0, far }, new[] { 0 }, false);
            Assert.False(broken.IsInternalSpan());
            Assert.False(broken.IsBoundarySpan());

            // Valid internal span and valid boundary span remain true/false as before.
            int internalEid = mesh.EdgeIndices().First(e => mesh.IsBoundaryEdge(e) == false);
            int boundaryEid = mesh.EdgeIndices().First(e => mesh.IsBoundaryEdge(e));
            EdgeSpan internalSpan = EdgeSpan.FromEdges(mesh, new[] { internalEid });
            EdgeSpan boundarySpan = EdgeSpan.FromEdges(mesh, new[] { boundaryEid });

            Assert.True(internalSpan.IsInternalSpan());
            Assert.False(internalSpan.IsBoundarySpan());
            Assert.False(boundarySpan.IsInternalSpan());
            Assert.True(boundarySpan.IsBoundarySpan());

            // Passing a distinct testMesh that does not contain the span's edge returns false instead of crashing.
            DMesh3 disconnected = new DMesh3();
            foreach (int v in mesh.VertexIndices())
                disconnected.AppendVertex(mesh.GetVertex(v));
            Assert.False(boundarySpan.IsBoundarySpan(disconnected));
        }

        [Fact]
        public void EdgeSpan_SimilarityInvariance_All()
        {
            DMesh3 baseMesh = MakeGrid(4);
            int internalEid = baseMesh.EdgeIndices().First(e => baseMesh.IsBoundaryEdge(e) == false);
            int boundaryEid = baseMesh.EdgeIndices().First(e => baseMesh.IsBoundaryEdge(e));
            int far = baseMesh.VertexIndices().First(v => baseMesh.FindEdge(0, v) < 0 && v != 0);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(baseMesh, s);
                EdgeSpan intSpan = EdgeSpan.FromEdges(m, new[] { internalEid });
                EdgeSpan bndSpan = EdgeSpan.FromEdges(m, new[] { boundaryEid });
                EdgeSpan fromV = EdgeSpan.FromVertices(m, intSpan.Vertices);

                Assert.True(intSpan.CheckValidity(FailMode.ReturnOnly));
                Assert.True(fromV.CheckValidity(FailMode.ReturnOnly));
                Assert.True(intSpan.IsInternalSpan());
                Assert.False(intSpan.IsBoundarySpan());
                Assert.True(bndSpan.IsBoundarySpan());
                Assert.False(bndSpan.IsInternalSpan());
                Assert.False(new EdgeSpan(m, new[] { 0, far }, new[] { 0 }, false).IsInternalSpan());
                Assert.False(new EdgeSpan(m, new[] { 0, far }, new[] { 0 }, false).IsBoundarySpan());
            }
        }

        // ---- 6, 7. MeshConnectedComponents ----

        [Fact]
        public void MeshConnectedComponents_FilterSetWithInvalidIds_SkipsInvalidAndKeepsValid()
        {
            DMesh3 mesh = MakeGrid(3);
            int maxTid = mesh.MaxTriangleID;
            int lastValid = maxTid - 1;

            // Negative, exact MaxTriangleID, and far-past-end IDs are skipped; 0 and lastValid are kept.
            var c1 = new MeshConnectedComponents(mesh) { FilterSet = new[] { 0, 1000 } };
            c1.FindConnectedT();
            Assert.Equal(1, c1.Count);
            Assert.Equal(new[] { 0 }, c1[0].Indices);

            var cNeg = new MeshConnectedComponents(mesh) { FilterSet = new[] { -1, 0 } };
            cNeg.FindConnectedT();
            Assert.Equal(1, cNeg.Count);
            Assert.Equal(new[] { 0 }, cNeg[0].Indices);

            var cBound = new MeshConnectedComponents(mesh) { FilterSet = new[] { lastValid, maxTid } };
            cBound.FindConnectedT();
            Assert.Equal(1, cBound.Count);
            Assert.Equal(new[] { lastValid }, cBound[0].Indices);

            var cOnlyInvalid = new MeshConnectedComponents(mesh) { FilterSet = new[] { -5, maxTid, 1000 } };
            cOnlyInvalid.FindConnectedT();
            Assert.Equal(0, cOnlyInvalid.Count);
            Assert.Equal(-1, cOnlyInvalid.LargestByCount);

            // Multi-triangle connected component with duplicate valid IDs, a deleted triangle ID, and out-of-range IDs.
            DMesh3 withHole = MakeGrid(3);
            int nbrOf0 = withHole.GetTriNeighbourTris(0).array.First(t => t >= 0);
            int deletedTid = withHole.TriangleIndices().First(t => t != 0 && t != nbrOf0);
            withHole.RemoveTriangle(deletedTid, true, false);
            var cMulti = new MeshConnectedComponents(withHole) {
                FilterSet = new[] { -1, 0, 0, nbrOf0, deletedTid, withHole.MaxTriangleID, 1000 }
            };
            cMulti.FindConnectedT();
            Assert.Equal(1, cMulti.Count);
            Assert.Equal(new[] { 0, nbrOf0 }.OrderBy(x => x).ToArray(), cMulti[0].Indices.OrderBy(x => x).ToArray());
        }

        [Fact]
        public void MeshConnectedComponents_LargestByCount_EmptyReturnsMinusOne_NonEmptyUnchanged()
        {
            var empty = new MeshConnectedComponents(new DMesh3());
            empty.FindConnectedT();
            Assert.Equal(0, empty.Count);
            Assert.Equal(-1, empty.LargestByCount);

            // Before FindConnectedT on a non-empty mesh, Components is also empty.
            var uncomputed = new MeshConnectedComponents(MakeGrid(3));
            Assert.Equal(-1, uncomputed.LargestByCount);

            // Single component returns 0.
            uncomputed.FindConnectedT();
            Assert.Equal(1, uncomputed.Count);
            Assert.Equal(0, uncomputed.LargestByCount);

            // Two components: larger one wins.
            DMesh3 two = MakeGrid(2); // 2 triangles
            DMesh3 big = MakeGrid(3); // 8 triangles
            MeshTransforms.Translate(big, new Vector3d(10, 0, 0));
            MeshEditor.Append(two, big);
            var cc = new MeshConnectedComponents(two);
            cc.FindConnectedT();
            Assert.Equal(2, cc.Count);
            int largest = cc.LargestByCount;
            Assert.Equal(8, cc[largest].Indices.Length);
        }

        [Fact]
        public void MeshConnectedComponents_ReuseAndSimilarityInvariance_All()
        {
            DMesh3 baseMesh = MakeGrid(3);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(baseMesh, s);
                var cc = new MeshConnectedComponents(m) { FilterSet = new[] { -1, 0, 1000 } };
                cc.FindConnectedT();
                Assert.Equal(1, cc.Count);
                Assert.Equal(0, cc.LargestByCount);

                // Reuse with invalid-only FilterSet then null FilterSet.
                cc.FilterSet = new[] { -2, m.MaxTriangleID };
                cc.FindConnectedT();
                Assert.Equal(0, cc.Count);
                Assert.Equal(-1, cc.LargestByCount);

                cc.FilterSet = null;
                cc.FindConnectedT();
                Assert.Equal(1, cc.Count);
                Assert.Equal(m.TriangleCount, cc[cc.LargestByCount].Indices.Length);
            }
        }

        // ---- 8. ArcLengthSoftTranslation ----

        [Fact]
        public void ArcLengthSoftTranslation_EmptyCurve_IsCleanNoOp()
        {
            var curve = new DCurve3();
            var def = new ArcLengthSoftTranslation { Curve = curve, Handle = Vector3d.Zero };
            def.BeginDeformation();
            def.UpdateDeformation(Vector3d.AxisX);
            def.EndDeformation();

            Assert.Equal(0, curve.VertexCount);
            Assert.Empty(def.roi_index);
            Assert.Empty(def.roi_weights);
        }

        [Fact]
        public void ArcLengthSoftTranslation_SingleVertexAndReuse_WorksCleanly()
        {
            var curve = new DCurve3(new List<Vector3d> { new Vector3d(1, 2, 3) }, false);
            var def = new ArcLengthSoftTranslation { Curve = curve, Handle = new Vector3d(1, 2, 3), ArcRadius = 1.0 };
            def.BeginDeformation();
            def.UpdateDeformation(new Vector3d(4, 2, 3));
            Assert.Equal(new Vector3d(4, 2, 3), curve[0]);

            // Reuse: clear curve -> empty deformation must reset ROI and not crash.
            curve.ClearVertices();
            def.BeginDeformation();
            def.UpdateDeformation(new Vector3d(9, 9, 9));
            Assert.Empty(def.roi_index);
            Assert.Equal(0, curve.VertexCount);

            // Reuse again: repopulate curve -> deformation works again.
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(0.5, 0, 0));
            def.Handle = Vector3d.Zero;
            def.BeginDeformation();
            def.UpdateDeformation(new Vector3d(0, 2, 0));
            Assert.Equal(new Vector3d(0, 2, 0), curve[0]);
            Assert.True(curve[1].y > 0 && curve[1].y < 2);
        }

        [Fact]
        public void ArcLengthSoftTranslation_SimilarityInvariance_All()
        {
            Vector3d[] basePts = {
                new Vector3d(0, 0, 0),
                new Vector3d(0.5, 0, 0),
                new Vector3d(1.0, 0, 0),
                new Vector3d(2.0, 0, 0)
            };
            Vector3d handle0 = basePts[1];
            Vector3d newHandle0 = handle0 + new Vector3d(0, 0.5, 0.25);

            var refCurve = new DCurve3(basePts, false);
            var refDef = new ArcLengthSoftTranslation { Curve = refCurve, Handle = handle0, ArcRadius = 0.75 };
            refDef.BeginDeformation();
            refDef.UpdateDeformation(newHandle0);

            foreach (Similarity s in Similarity.All()) {
                // Empty curve stays a no-op under every similarity.
                var empty = new DCurve3();
                var emptyDef = new ArcLengthSoftTranslation { Curve = empty, Handle = s.Apply(handle0), ArcRadius = s.ApplyLength(0.75) };
                emptyDef.BeginDeformation();
                emptyDef.UpdateDeformation(s.Apply(newHandle0));
                Assert.Equal(0, empty.VertexCount);

                // Non-empty curve transforms equivariantly (bit-exact on 2^k scales).
                var c = new DCurve3(basePts.Select(s.Apply).ToList(), false);
                var def = new ArcLengthSoftTranslation { Curve = c, Handle = s.Apply(handle0), ArcRadius = s.ApplyLength(0.75) };
                def.BeginDeformation();
                def.UpdateDeformation(s.Apply(newHandle0));

                double tol = Math.Max(1e-11, 64 * s.Resolution(2.0));
                for (int i = 0; i < basePts.Length; ++i) {
                    Vector3d back = s.Inverse(c[i]);
                    if (s.IsExact) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(refCurve[i].x), BitConverter.DoubleToInt64Bits(back.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(refCurve[i].y), BitConverter.DoubleToInt64Bits(back.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(refCurve[i].z), BitConverter.DoubleToInt64Bits(back.z));
                    } else {
                        Assert.True(back.Distance(refCurve[i]) <= tol, $"{s.Name} v{i}: got {back}, expected {refCurve[i]}");
                    }
                }
            }
        }

        // ---- 9. MeshDecomposition.BuildLinear ----

        [Theory]
        [InlineData(2)]
        [InlineData(1)]
        [InlineData(0)]
        [InlineData(-5)]
        public void MeshDecomposition_BuildLinear_MaxComponentSizeBelow3_ThrowsArgumentException(int maxSize)
        {
            var mgr = new RecordingComponentManager();
            var decomp = new MeshDecomposition(MakeGrid(3), mgr) { MaxComponentSize = maxSize };
            ArgumentException ex = Assert.Throws<ArgumentException>(() => decomp.BuildLinear());
            Assert.Equal(typeof(MeshDecomposition), ex.TargetSite?.DeclaringType);
            Assert.Empty(mgr.Components);
        }

        [Theory]
        [InlineData(2)]
        [InlineData(1)]
        [InlineData(0)]
        public void MeshDecomposition_BuildLinear_EmptyMeshWithNonNegativeSmallSize_ReturnsCleanly(int maxSize)
        {
            var mgr = new RecordingComponentManager();
            new MeshDecomposition(new DMesh3(), mgr) { MaxComponentSize = maxSize }.BuildLinear();
            Assert.Empty(mgr.Components);
        }

        [Fact]
        public void MeshDecomposition_BuildLinear_EmptyMeshWithNegativeSize_ThrowsArgumentException()
        {
            var mgr = new RecordingComponentManager();
            var decomp = new MeshDecomposition(new DMesh3(), mgr) { MaxComponentSize = -1 };
            ArgumentException ex = Assert.Throws<ArgumentException>(() => decomp.BuildLinear());
            Assert.Equal(typeof(MeshDecomposition), ex.TargetSite?.DeclaringType);
        }

        [Fact]
        public void MeshDecomposition_BuildLinear_MaxComponentSize3_ReuseAndDeterminism_Succeeds()
        {
            DMesh3 mesh = MakeGrid(4);
            var mgr = new RecordingComponentManager();
            var decomp = new MeshDecomposition(mesh, mgr) { MaxComponentSize = 3 };
            decomp.BuildLinear();
            AssertComponentsCoverMeshExactly(mesh, mgr.Components, 3);

            // Repeated-run determinism check (BuildLinear uses gParallel.ForEachSmall for centroids).
            var baseline = mgr.Components.ToList();
            for (int run = 0; run < 5; ++run) {
                var mgrRun = new RecordingComponentManager();
                new MeshDecomposition(mesh, mgrRun) { MaxComponentSize = 3 }.BuildLinear();
                Assert.Equal(baseline.Count, mgrRun.Components.Count);
                for (int i = 0; i < baseline.Count; ++i) {
                    Assert.Equal(baseline[i].id, mgrRun.Components[i].id);
                    Assert.Equal(baseline[i].tri_count, mgrRun.Components[i].tri_count);
                    Assert.Equal(baseline[i].source_vertices, mgrRun.Components[i].source_vertices);
                    Assert.Equal(baseline[i].triangles, mgrRun.Components[i].triangles);
                }
            }

            // Reuse with a larger MaxComponentSize.
            mgr.ClearAllComponents();
            decomp.MaxComponentSize = 6;
            decomp.BuildLinear();
            AssertComponentsCoverMeshExactly(mesh, mgr.Components, 6);
        }

        [Fact]
        public void MeshDecomposition_BuildLinear_SimilarityInvariance_All()
        {
            DMesh3 baseMesh = MakeGrid(3);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(baseMesh, s);
                var mgr = new RecordingComponentManager();
                new MeshDecomposition(m, mgr) { MaxComponentSize = 3 }.BuildLinear();
                AssertComponentsCoverMeshExactly(m, mgr.Components, 3);
            }
        }

        // ---- 10. PointSetHashtable ----

        [Fact]
        public void PointSetHashtable_CoincidentPoints_FindsAllAndHandlesBufferAndRadiusEdges()
        {
            var pts = new DMesh3();
            var p = new Vector3d(1, 2, 3);
            for (int i = 0; i < 3; ++i)
                pts.AppendVertex(p);

            var h = new PointSetHashtable(pts);
            h.Build();

            int[] buf = new int[8];
            Assert.True(h.FindInBall(p, 0.1, buf, out int n));
            Assert.Equal(3, n);
            Assert.Equal(new[] { 0, 1, 2 }, buf.Take(n).OrderBy(x => x).ToArray());

            // Off-center query within radius still finds all 3 coincident points.
            Assert.True(h.FindInBall(p + new Vector3d(0.05, 0, 0), 0.1, buf, out n));
            Assert.Equal(3, n);
            Assert.Equal(new[] { 0, 1, 2 }, buf.Take(n).OrderBy(x => x).ToArray());

            // Far query returns 0.
            Assert.True(h.FindInBall(p + new Vector3d(5, 0, 0), 0.1, buf, out n));
            Assert.Equal(0, n);

            // Zero, negative, and NaN radius return 0.
            Assert.True(h.FindInBall(p, 0.0, buf, out n));
            Assert.Equal(0, n);
            Assert.True(h.FindInBall(p, -1.0, buf, out n));
            Assert.Equal(0, n);
            Assert.True(h.FindInBall(p, double.NaN, buf, out n));
            Assert.Equal(0, n);

            // Buffer overflow (including zero-length buffer) returns false with buffer.Length items filled.
            int[] smallBuf = new int[2];
            Assert.False(h.FindInBall(p, 0.1, smallBuf, out n));
            Assert.Equal(2, n);
            Assert.False(h.FindInBall(p, 0.1, Array.Empty<int>(), out n));
            Assert.Equal(0, n);
        }

        [Fact]
        public void PointSetHashtable_SingleCell_ExtremeRadiusUnderflowAndOverflow()
        {
            int[] buf = new int[8];

            // Subnormal r * r band (r = 1e-161, r*r ~ 1e-322 != 0 but subnormal): 0.99*r must hit, 1.01*r must miss.
            var subPts = new DMesh3();
            subPts.AppendVertex(Vector3d.Zero);
            subPts.AppendVertex(Vector3d.Zero);
            var hSub = new PointSetHashtable(subPts);
            hSub.Build();

            double rSub = 1e-161;
            Assert.True(hSub.FindInBall(new Vector3d(0.99 * rSub, 0, 0), rSub, buf, out int n));
            Assert.Equal(2, n);
            Assert.Equal(new[] { 0, 1 }, buf.Take(n).OrderBy(x => x).ToArray());
            Assert.True(hSub.FindInBall(new Vector3d(1.01 * rSub, 0, 0), rSub, buf, out n));
            Assert.Equal(0, n);

            // Underflow of r * r to 0: r = 1e-200 must still find coincident point and reject outside point.
            var tinyPts = new DMesh3();
            var pTiny = new Vector3d(1e-200, 0, 0);
            tinyPts.AppendVertex(pTiny);
            tinyPts.AppendVertex(pTiny);
            var hTiny = new PointSetHashtable(tinyPts);
            hTiny.Build();

            Assert.True(hTiny.FindInBall(pTiny, 1e-200, buf, out n));
            Assert.Equal(2, n);
            Assert.Equal(new[] { 0, 1 }, buf.Take(n).OrderBy(x => x).ToArray());
            Assert.True(hTiny.FindInBall(new Vector3d(1.5e-200, 0, 0), 1e-200, buf, out n));
            Assert.Equal(2, n);
            Assert.True(hTiny.FindInBall(new Vector3d(3e-200, 0, 0), 1e-200, buf, out n));
            Assert.Equal(0, n);

            // Overflow of r * r to +Infinity: r = 1e200 must still find point at distance 1e199 and reject 2e200.
            var hugePts = new DMesh3();
            hugePts.AppendVertex(Vector3d.Zero);
            var hHuge = new PointSetHashtable(hugePts);
            hHuge.Build();

            Assert.True(hHuge.FindInBall(new Vector3d(1e199, 0, 0), 1e200, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);
            Assert.True(hHuge.FindInBall(new Vector3d(2e200, 0, 0), 1e200, buf, out n));
            Assert.Equal(0, n);

            // PositiveInfinity radius finds finite points and rejects non-finite query.
            Assert.True(hHuge.FindInBall(new Vector3d(1e200, 0, 0), double.PositiveInfinity, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);
            Assert.True(hHuge.FindInBall(new Vector3d(double.PositiveInfinity, 0, 0), double.PositiveInfinity, buf, out n));
            Assert.Equal(0, n);
        }

        [Fact]
        public void PointSetHashtable_EmptySingleDirectZeroBuild_AndBothReuseDirections()
        {
            // Empty point set
            var pts = new DMesh3();
            var h = new PointSetHashtable(pts);
            h.Build();
            int[] buf = new int[8];
            Assert.True(h.FindInBall(Vector3d.Zero, 1.0, buf, out int n));
            Assert.Equal(0, n);

            // Reuse: empty (single_cell=true) -> 1 point (single_cell=true) -> 2 distant points (single_cell=false)
            pts.AppendVertex(new Vector3d(1, 2, 3));
            h.Build();
            Assert.True(h.FindInBall(new Vector3d(1, 2, 3), 0.5, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);

            pts.AppendVertex(new Vector3d(11, 2, 3));
            h.Build();
            Assert.True(h.FindInBall(new Vector3d(1, 2, 3), 0.1, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);
            Assert.Throws<ArgumentException>(() => h.FindInBall(new Vector3d(1, 2, 3), 5.0, buf, out n));

            // Direct Build(0.0, origin) on non-coincident points also uses single_cell cleanly.
            h.Build(0.0, Vector3d.Zero);
            Assert.True(h.FindInBall(new Vector3d(1, 2, 3), 5.0, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);
            Assert.True(h.FindInBall(new Vector3d(1, 2, 3), 15.0, buf, out n));
            Assert.Equal(2, n);
            Assert.Equal(new[] { 0, 1 }, buf.Take(n).OrderBy(x => x).ToArray());

            // Reuse in reverse direction: normal (single_cell=false) -> remove second point -> Build() (single_cell=true).
            h.Build();
            Assert.Throws<ArgumentException>(() => h.FindInBall(new Vector3d(1, 2, 3), 5.0, buf, out n));
            pts.RemoveVertex(1);
            h.Build();
            Assert.True(h.FindInBall(new Vector3d(1, 2, 3), 5.0, buf, out n));
            Assert.Equal(1, n);
            Assert.Equal(0, buf[0]);
        }

        [Fact]
        public void PointSetHashtable_CoincidentPoints_SimilarityInvariance_All()
        {
            int[] buf = new int[8];
            int[] expectedIds = { 0, 1, 2 };
            foreach (Similarity s in Similarity.All()) {
                var pts = new DMesh3();
                Vector3d p = s.Apply(new Vector3d(1, 2, 3));
                for (int i = 0; i < 3; ++i)
                    pts.AppendVertex(p);

                var h = new PointSetHashtable(pts);
                h.Build();

                double r = s.ApplyLength(0.1);
                Assert.True(h.FindInBall(p, r, buf, out int n), s.Name);
                Assert.Equal(3, n);
                Assert.Equal(expectedIds, buf.Take(n).OrderBy(x => x).ToArray());

                Vector3d near = s.Apply(new Vector3d(1.05, 2, 3));
                Assert.True(h.FindInBall(near, r, buf, out n), s.Name);
                Assert.Equal(3, n);
                Assert.Equal(expectedIds, buf.Take(n).OrderBy(x => x).ToArray());

                Vector3d far = s.Apply(new Vector3d(5, 2, 3));
                Assert.True(h.FindInBall(far, r, buf, out n), s.Name);
                Assert.Equal(0, n);
            }
        }
    }
}

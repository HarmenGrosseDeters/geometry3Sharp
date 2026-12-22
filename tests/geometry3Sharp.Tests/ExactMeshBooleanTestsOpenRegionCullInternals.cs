// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 R1 internal toggle, bit-identity vs CullOpenRegions = false, and mutant-killing tests (M1-M14).
    /// </summary>
    public class ExactMeshBooleanTestsOpenRegionCullInternals
    {
        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
            => ExactMeshBooleanTestsOpenRegionCull.OpenBox(min, max, edgeVertices, openTop);

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool cullOpen = true, bool safeRounding = true)
        {
            var r = ExactMeshBooleanTestsOpenRegionCull.NewOp(a, b, op, safeRounding);
            r.CullOpenRegions = cullOpen;
            return r;
        }

        static void AssertMatchesOff(DMesh3 a, DMesh3 b, Ops op, string label, bool requireCulled = false, bool allowEmpty = false)
        {
            ExactMeshBoolean off = NewOp(a, b, op, cullOpen: false);
            Assert.True(off.Compute(), $"{label} off: {off.Error}");
            ExactMeshBooleanTestsOpenRegionCull.AssertValidOpenResult(off, label + " off", allowEmpty);
            Assert.Equal(0, off.OpenRegionCulled);

            ExactMeshBoolean on = NewOp(a, b, op, cullOpen: true);
            Assert.True(on.Compute(), $"{label} on: {on.Error}");
            ExactMeshBooleanTestsOpenRegionCull.AssertValidOpenResult(on, label + " on", allowEmpty);

            if (requireCulled) {
                Assert.True(on.OpenRegionCulled > 0, $"{label}: expected OpenRegionCulled > 0");
                Assert.True(on.OpenRegionCullEvaluations > 0, $"{label}: expected OpenRegionCullEvaluations > 0");
            }
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.OpenInputsWithoutEffect.ToArray(), on.OpenInputsWithoutEffect.ToArray());
        }

        [Fact]
        public void AllOperations_BitIdenticalToOff_AndStrictlyFewerPieces()
        {
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(knotInsideB: true, out DMesh3 aIn, out DMesh3 b);
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(knotInsideB: false, out DMesh3 aOut, out _);

            (string label, DMesh3 a, DMesh3 bMesh, Ops op)[] cases = {
                ("Union knotIn", aIn, b, Ops.Union),
                ("Diff(A,B) knotIn", aIn, b, Ops.Difference),
                ("Diff(B,A) knotOut", b, aOut, Ops.Difference),
                ("Inter knotOut", aOut, b, Ops.Intersection),
            };
            foreach (var c in cases) {
                ExactMeshBoolean off = NewOp(c.a, c.bMesh, c.op, cullOpen: false);
                ExactMeshBoolean on = NewOp(c.a, c.bMesh, c.op, cullOpen: true);
                Assert.True(off.Compute(), off.Error);
                Assert.True(on.Compute(), on.Error);
                ExactMeshBooleanTestsOpenRegionCull.AssertValidOpenResult(on, c.label);
                Assert.True(on.OpenRegionCulled >= 200, $"{c.label}: culled={on.OpenRegionCulled}");
                Assert.True(on.Counts["predicted_pieces"] < off.Counts["predicted_pieces"], $"{c.label}: predicted_pieces");
                Assert.True(on.Counts["pieces"] < off.Counts["pieces"], $"{c.label}: pieces");
                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            }
        }

        static DMesh3 ClosedBox(Vector3d center, Vector3d extents)
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(center, extents) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(box).Apply());
            return box;
        }

        // covers leave out cut lines and record no touches there, but the early cull and the carried winding numbers of open meshes need every contact: with an
        // input that is not classified by the exact ray every line is cut (the covers lie on the lines where the meshes cross; "far": away from both meshes)
        [Theory]
        [InlineData("both open, far")]
        [InlineData("both open")]
        [InlineData("first open")]
        [InlineData("second open")]
        [InlineData("sheet")]
        [InlineData("forced")]
        public void WithCovers_AnOpenInput_EveryLineIsCut(string kind)
        {
            DMesh3 a = ClosedBox(new Vector3d(3.25, 3.25, 3.25), new Vector3d(1.75, 1.75, 1.75)), b = ClosedBox(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2));
            if (kind.StartsWith("both") || kind == "first open") {
                a = OpenBox(new Vector3d(1.5, 1.5, 1.5), new Vector3d(5.0, 5.0, 5.0), 3, openTop: false);
                MeshEditor.Append(a, ExactMeshBooleanTestsOpenRegionCull.DenseOpenCrossedPatch(new Vector3d(-0.31, 0.4, 0.5), 0.9, 0.9, 10, 10, 0.15));
            }
            if (kind.StartsWith("both") || kind == "second open")
                b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 4, openTop: true);
            if (kind == "sheet") {
                b = new DMesh3();
                foreach (Vector3d v in new[] { new Vector3d(0, 0, 2), new Vector3d(7, 0, 2), new Vector3d(7, 7, 2.5), new Vector3d(0, 7, 2.5) })
                    b.AppendVertex(v);
                b.AppendTriangle(0, 1, 2);
                b.AppendTriangle(0, 2, 3);
            }
            var covers = new DMesh3();
            foreach (Vector3d c in kind.EndsWith("far") ? new[] { new Vector3d(20, 20, 20) } : kind == "sheet" ? new[] { new Vector3d(5, 3.2, 2.2), new Vector3d(1.5, 3, 2.2) }
                : new[] { new Vector3d(4, 2.7, 1.6), new Vector3d(4, 1.5, 2.8), new Vector3d(1.5, 4, 2.8) })
                MeshEditor.Append(covers, ClosedBox(c, new Vector3d(0.6, 0.7, 0.8)));
            foreach (Ops op in kind == "sheet" ? new[] { Ops.Difference } : new[] { Ops.Union, Ops.Difference, Ops.Intersection }) {
                ExactMeshBoolean all = NewOp(a, b, op), covered = NewOp(a, b, op);
                covered.CoverMesh = covers;
                foreach (ExactMeshBoolean o in new[] { all, covered }) {
                    o.ForceGeneralizedWinding = kind == "forced";
                    if (kind == "sheet")
                        o.Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
                    Assert.True(o.Compute(), o.Error);
                }
                Assert.True(all.Result.TriangleCount > 0);
                Assert.Equal("", Invariance.Difference(all.Result, covered.Result));
                Assert.Equal(all.OpenRegionCulled, covered.OpenRegionCulled);
                Assert.False(covered.UsedCovers);
                Assert.Same(covers, covered.CoverMesh);
            }
        }

        [Fact]
        public void SimilarityAll_MatchesOffBitIdentical()
        {
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim);
                DMesh3 tb = Invariance.Transformed(b, sim);
                AssertMatchesOff(ta, tb, Ops.Union, $"Union {sim.Name}", requireCulled: true);
            }
        }

        static DMesh3 OpenBoxWithTentPeak(Vector3d peak)
        {
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 3, openTop: true);
            int moved = 0;
            for (int vid = 0; vid < b.MaxVertexID; ++vid) {
                if (b.IsVertex(vid)) {
                    Vector3d p = b.GetVertex(vid);
                    if (Math.Abs(p.x - 2.0) < 1e-6 && Math.Abs(p.y - 2.0) < 1e-6 && Math.Abs(p.z) < 1e-6) {
                        b.SetVertex(vid, peak);
                        moved++;
                    }
                }
            }
            Assert.Equal(1, moved);
            return b;
        }

        // Adds a small orthogonal crossing triangle strictly inside [center - d, center + d] in plane x = center.x
        // (or spanning through a triangle at z = center.z) so target triangles have Segments.Count > 0.
        static void AddSelfCrossX(DMesh3 m, double x, double y, double z0, double z1, double dy = 0.08)
        {
            int v0 = m.AppendVertex(new Vector3d(x, y - dy, z0));
            int v1 = m.AppendVertex(new Vector3d(x, y + dy, z0));
            int v2 = m.AppendVertex(new Vector3d(x, y, z1));
            m.AppendTriangle(v0, v1, v2);
        }

        [Fact]
        public void PointTouch_C0_M4_MatchesOff()
        {
            // B is an open box whose interior bottom-center manifold vertex is raised into a tent peak at (2, 2, 2.5),
            // keeping triCost finite near (2, 2, 2.5) while touching the interior of A's t0 at a single point (c == 0).
            DMesh3 b = OpenBoxWithTentPeak(new Vector3d(2.0, 2.0, 2.5));
            DMesh3 a = new DMesh3();
            int a0 = a.AppendVertex(new Vector3d(1.6, 1.6, 2.5));
            int a1 = a.AppendVertex(new Vector3d(2.4, 1.6, 2.5));
            int a2 = a.AppendVertex(new Vector3d(2.0, 2.5, 2.5));
            int a3 = a.AppendVertex(new Vector3d(1.8, 1.2, 2.5));
            int a4 = a.AppendVertex(new Vector3d(2.2, 1.2, 2.5));
            a.AppendTriangle(a0, a1, a2); // t0 touches B's peak strictly inside (c == 0) -> must NOT cull
            a.AppendTriangle(a0, a3, a1); // t1, t2 are self-cut inside B -> culled
            a.AppendTriangle(a1, a3, a4);
            AddSelfCrossX(a, 1.95, 1.35, 2.3, 2.7, 0.20); // slices t1, t2 without touching t0

            ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.False(on.Arrangement.PostCulled[on.Arrangement.MeshTriangles[0][0]]);
            Assert.True(on.OpenRegionCulled >= 2, $"expected >= 2 culled, got {on.OpenRegionCulled}");
        }

        [Fact]
        public void SharedCorner_PtMask_M15_MatchesOff()
        {
            // Manifold interior apex at (2.0, 2.0, 2.5) of B coincides with a corner vertex of A's t0
            // while adjacent 2-tri sub-patch t1, t2 has no corner or touch on B (triCost finite on all).
            DMesh3 b = OpenBoxWithTentPeak(new Vector3d(2.0, 2.0, 2.5));
            DMesh3 a = new DMesh3();
            int v0 = a.AppendVertex(new Vector3d(1.5, 1.8, 2.5));
            int v1 = a.AppendVertex(new Vector3d(2.0, 2.0, 2.5));
            int v2 = a.AppendVertex(new Vector3d(1.5, 2.2, 2.5));
            int v3 = a.AppendVertex(new Vector3d(1.2, 1.8, 2.5));
            int v4 = a.AppendVertex(new Vector3d(1.2, 2.2, 2.5));
            a.AppendTriangle(v0, v1, v2); // shares corner (2, 2, 2.5) with B
            a.AppendTriangle(v0, v2, v3); // adjacent self-cut sub-patch -> culled
            a.AppendTriangle(v3, v2, v4);
            AddSelfCrossX(a, 1.35, 2.0, 2.3, 2.7, 0.15);

            ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.False(on.Arrangement.PostCulled[on.Arrangement.MeshTriangles[0][0]]);
            Assert.True(on.OpenRegionCulled >= 2, $"expected >= 2 culled, got {on.OpenRegionCulled}");
        }

        [Fact]
        public void CoplanarWithOtherMesh_M5_MatchesOff()
        {
            // M5a: Outer open cup [-1,5]^3 (open top) + inner inverted bottomed cup [1,3]x[1,3]x[0,3] (open top).
            // A lies on z = 0 with centroid in w_B = 1 (finite G), partially overlapping B's coplanar z = 0 floor.
            DMesh3 b = OpenBox(new Vector3d(-1, -1, -1), new Vector3d(5, 5, 5), 2, openTop: true);
            DMesh3 bInner = OpenBox(new Vector3d(1, 1, 0), new Vector3d(3, 3, 3), 4, openTop: true);
            foreach (int tid in bInner.TriangleIndices().ToArray())
                bInner.ReverseTriOrientation(tid);
            MeshEditor.Append(b, bInner);

            DMesh3 a = new DMesh3();
            int p0 = a.AppendVertex(new Vector3d(0.4, 1.5, 0.0));
            int p1 = a.AppendVertex(new Vector3d(0.4, 2.5, 0.0));
            int p2 = a.AppendVertex(new Vector3d(2.0, 2.0, 0.0));
            int p3 = a.AppendVertex(new Vector3d(1.5, 1.2, 0.0));
            a.AppendTriangle(p0, p1, p2);
            a.AppendTriangle(p0, p2, p3);

            ExactMeshBoolean offNonLin = NewOp(a, b, Ops.Difference, cullOpen: false);
            offNonLin.ArrangementLinearCoplanarPairs = false;
            ExactMeshBoolean onNonLin = NewOp(a, b, Ops.Difference, cullOpen: true);
            onNonLin.ArrangementLinearCoplanarPairs = false;
            Assert.True(offNonLin.Compute(), offNonLin.Error);
            Assert.True(onNonLin.Compute(), onNonLin.Error);
            Assert.Equal("", Invariance.Difference(offNonLin.Result, onNonLin.Result));
            foreach (int ti in onNonLin.Arrangement.MeshTriangles[0])
                Assert.False(onNonLin.Arrangement.PostCulled[ti], $"M5a: coplanar mesh-0 tri {ti} must not be culled");

            // M5b: Active Stage 5 cross-mesh coplanar plane with A also having a dense coplanar grid overlapping [1,3]^2
            // plus a disjoint coplanar quad on z = 0 inside B.
            for (int ix = 0; ix < 3; ++ix) {
                for (int iy = 0; iy < 3; ++iy) {
                    double x0 = 1.2 + 0.4 * ix, x1 = x0 + 0.4;
                    double y0 = 1.2 + 0.4 * iy, y1 = y0 + 0.4;
                    int c0 = a.AppendVertex(new Vector3d(x0, y0, 0.0));
                    int c1 = a.AppendVertex(new Vector3d(x1, y0, 0.0));
                    int c2 = a.AppendVertex(new Vector3d(x1, y1, 0.0));
                    int c3 = a.AppendVertex(new Vector3d(x0, y1, 0.0));
                    a.AppendTriangle(c0, c1, c2);
                    a.AppendTriangle(c0, c2, c3);
                }
            }
            int q0 = a.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int q1 = a.AppendVertex(new Vector3d(0.8, 0.0, 0.0));
            int q2 = a.AppendVertex(new Vector3d(0.8, 0.8, 0.0));
            int q3 = a.AppendVertex(new Vector3d(0.0, 0.8, 0.0));
            a.AppendTriangle(q0, q1, q2);
            a.AppendTriangle(q0, q2, q3);
            AddSelfCrossX(a, 0.4, 0.4, -0.2, 0.2, 0.2); // slice q0..q3 so M5 stage-5 active coplanar test runs on cutTris

            ExactMeshBoolean offLin = NewOp(a, b, Ops.Difference, cullOpen: false);
            offLin.ArrangementLinearCoplanarPairs = true;
            offLin.ArrangementLinearProxyCostRatio = 0;
            ExactMeshBoolean onLin = NewOp(a, b, Ops.Difference, cullOpen: true);
            onLin.ArrangementLinearCoplanarPairs = true;
            onLin.ArrangementLinearProxyCostRatio = 0;
            Assert.True(offLin.Compute(), offLin.Error);
            Assert.True(onLin.Compute(), onLin.Error);
            Assert.True(onLin.Arrangement.HasActiveCoplanarPlanes, "expected Stage 5 active coplanar plane on z = 0");
            Assert.Equal("", Invariance.Difference(offLin.Result, onLin.Result));
            for (int k = 0; k < 22; ++k) {
                int ti = onLin.Arrangement.MeshTriangles[0][k];
                Assert.False(onLin.Arrangement.PostCulled[ti], $"M5b: coplanar mesh-0 tri {ti} must not be culled");
            }
        }

        [Fact]
        public void TreeBound_M2a_And_DijkstraCq_M3a_MatchOff()
        {
            // M2: AntipodalTree open cup (>=128 rim segments, edgeVertices=40) with a small 2-tri patch inside B
            // at z = 3.20, sz = 0.081466355 just inside the rounding-margin cutoff (< 2e-6 above margin - bound).
            DMesh3 bTree = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 40, openTop: true);
            var aTree = new DMesh3();
            double z = 3.20, sz = 0.081466355;
            int t0 = aTree.AppendVertex(new Vector3d(2.0 - sz, 2.0 - sz, z));
            int t1 = aTree.AppendVertex(new Vector3d(2.0 + sz, 2.0 - sz, z));
            int t2 = aTree.AppendVertex(new Vector3d(2.0 + sz, 2.0 + sz, z));
            int t3 = aTree.AppendVertex(new Vector3d(2.0 - sz, 2.0 + sz, z));
            aTree.AppendTriangle(t0, t1, t2);
            aTree.AppendTriangle(t0, t2, t3);
            AddSelfCrossX(aTree, 2.0, 2.0, 2.70, 3.70, 0.35); // tall enough (c0 > margin) so fin itself isn't culled; leaves t0..t3 in cutTris with corners intact
            ExactMeshBoolean treeOff = NewOp(aTree, bTree, Ops.Union, cullOpen: false);
            ExactMeshBoolean treeOn = NewOp(aTree, bTree, Ops.Union, cullOpen: true);
            Assert.True(treeOff.Compute(), treeOff.Error);
            Assert.True(treeOn.Compute(), treeOn.Error);
            Assert.Equal("", Invariance.Difference(treeOff.Result, treeOn.Result));
            Assert.Equal(0, treeOn.OpenRegionCulled);

            // M3a: 2 small interior tris deep inside B (culled) connected to a tall triangle escaping straight
            // through the open center of B's top face (finite triCost cq > margin, a + cp < margin) sliced by a fin.
            // Dropping '+ cq' in Dijkstra next step would cull the tall triangle and lose its kept tip above z = 5.5.
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2, openTop: true);
            var a = new DMesh3();
            int s00 = a.AppendVertex(new Vector3d(2.0, 1.8, 0.5));
            int s10 = a.AppendVertex(new Vector3d(2.0, 2.2, 0.5));
            int s01 = a.AppendVertex(new Vector3d(2.0, 1.8, 0.8));
            int s11 = a.AppendVertex(new Vector3d(2.0, 2.2, 0.8));
            int s2 = a.AppendVertex(new Vector3d(2.0, 2.0, 7.0));
            a.AppendTriangle(s00, s10, s11);
            a.AppendTriangle(s00, s11, s01);
            a.AppendTriangle(s01, s11, s2);
            int m0 = a.AppendVertex(new Vector3d(1.85, 1.85, 0.65));
            int m1 = a.AppendVertex(new Vector3d(2.15, 1.85, 0.65));
            int m2 = a.AppendVertex(new Vector3d(2.0, 2.15, 0.65));
            a.AppendTriangle(m0, m1, m2); // slices both interior strip tris at z = 0.65
            int f0 = a.AppendVertex(new Vector3d(1.5, 1.5, 5.5));
            int f1 = a.AppendVertex(new Vector3d(2.5, 1.5, 5.5));
            int f2 = a.AppendVertex(new Vector3d(2.0, 2.5, 5.5));
            a.AppendTriangle(f0, f1, f2);
            ExactMeshBoolean off3 = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on3 = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off3.Compute(), off3.Error);
            Assert.True(on3.Compute(), on3.Error);
            Assert.Equal(3, on3.OpenRegionCulled);
            Assert.False(on3.Arrangement.PostCulled[on3.Arrangement.MeshTriangles[0][2]], "M3: tall t2 must not be culled");
            Assert.Equal("", Invariance.Difference(off3.Result, on3.Result));
        }

        [Fact]
        public void LargeTriangleSpanningRim_SeedCheck_M6_MatchesOff()
        {
            // M6: a single large self-intersecting triangle of A stays horizontally near B's center (disjoint from
            // B's rim segments, so finite triCost c0 > margin) with centroid deep inside B (w_B > 0.5) while its top
            // vertex extends to z = 5.2 outside B where a fin splits it into a kept piece. Must fail c0 < margin.
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2, openTop: true);
            var a = new DMesh3();
            int v0 = a.AppendVertex(new Vector3d(1.9, 1.9, 0.1));
            int v1 = a.AppendVertex(new Vector3d(2.1, 1.9, 0.1));
            int v2 = a.AppendVertex(new Vector3d(2.0, 2.1, 5.2));
            a.AppendTriangle(v0, v1, v2);
            int f0 = a.AppendVertex(new Vector3d(1.6, 1.6, 4.6));
            int f1 = a.AppendVertex(new Vector3d(2.4, 1.6, 4.6));
            int f2 = a.AppendVertex(new Vector3d(2.0, 2.4, 4.6));
            a.AppendTriangle(f0, f1, f2);
            ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(0, on.OpenRegionCulled);
        }

        [Fact]
        public void StripSnakingThroughHole_DijkstraAccMargin_M7_MatchesOffAndCullsDeepEnd()
        {
            // M7: A strip of triangles snaking smoothly out of open cup B through its open top hole (all finite G_B).
            // Deep interior triangles stay culled while triangles reaching near/outside the hole exceed acc < margin and are kept.
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2, openTop: true);
            var a = new DMesh3();
            int steps = 16;
            int[,] grid = new int[steps + 1, 2];
            for (int k = 0; k <= steps; ++k) {
                double z = 0.4 + 5.6 * k / steps;
                grid[k, 0] = a.AppendVertex(new Vector3d(1.6, 2.0, z));
                grid[k, 1] = a.AppendVertex(new Vector3d(2.4, 2.0, z));
            }
            for (int k = 0; k < steps; ++k) {
                a.AppendTriangle(grid[k, 0], grid[k, 1], grid[k + 1, 1]);
                a.AppendTriangle(grid[k, 0], grid[k + 1, 1], grid[k + 1, 0]);
            }
            // Vertical self-crossing rib slicing every strip triangle along its length so all are in cutTris.
            int r0 = a.AppendVertex(new Vector3d(1.85, 1.85, 0.3));
            int r1 = a.AppendVertex(new Vector3d(2.15, 2.15, 0.3));
            int r2 = a.AppendVertex(new Vector3d(2.15, 2.15, 6.2));
            int r3 = a.AppendVertex(new Vector3d(1.85, 1.85, 6.2));
            a.AppendTriangle(r0, r1, r2);
            a.AppendTriangle(r0, r2, r3);
            // Self-intersecting cross plate near top outside B
            int c0 = a.AppendVertex(new Vector3d(1.0, 1.0, 5.2));
            int c1 = a.AppendVertex(new Vector3d(3.0, 1.0, 5.2));
            int c2 = a.AppendVertex(new Vector3d(2.0, 3.0, 5.2));
            a.AppendTriangle(c0, c1, c2);

            AssertMatchesOff(a, b, Ops.Union, "M7 strip acc < margin", requireCulled: true);
        }

        [Fact]
        public void SameMeshCoplanarStack_RuleA_M8_MatchesOff()
        {
            // M8: Two self-cut coplanar triangles deep inside B in plane x = 2 overlap large triangle tL of A spanning
            // out of B's open top (unculled). Rule A must un-cull them.
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2, openTop: true);
            var a = new DMesh3();
            int s0 = a.AppendVertex(new Vector3d(2.0, 1.7, 0.5));
            int s1 = a.AppendVertex(new Vector3d(2.0, 2.3, 0.5));
            int s2 = a.AppendVertex(new Vector3d(2.0, 2.3, 1.2));
            int s3 = a.AppendVertex(new Vector3d(2.0, 1.7, 1.2));
            a.AppendTriangle(s0, s1, s2);
            a.AppendTriangle(s0, s2, s3);
            int l0 = a.AppendVertex(new Vector3d(2.0, 1.0, 0.2));
            int l1 = a.AppendVertex(new Vector3d(2.0, 3.0, 0.2));
            int l2 = a.AppendVertex(new Vector3d(2.0, 2.0, 6.0));
            a.AppendTriangle(l0, l1, l2);
            // Small horizontal self-crossing fin cutting s0..s3 and l0..l2 inside B (l stays unculled via z = 6).
            int f0 = a.AppendVertex(new Vector3d(1.85, 1.8, 0.85));
            int f1 = a.AppendVertex(new Vector3d(2.15, 1.8, 0.85));
            int f2 = a.AppendVertex(new Vector3d(2.0, 2.2, 0.85));
            a.AppendTriangle(f0, f1, f2);

            ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.False(on.Arrangement.PostCulled[on.Arrangement.MeshTriangles[0][0]]);
            Assert.False(on.Arrangement.PostCulled[on.Arrangement.MeshTriangles[0][1]]);
        }

        [Fact]
        public void NonManifoldValence3SeamEdge_RuleB_M9_MatchesOff()
        {
            // M9: Non-manifold edge e shared by 3 triangles of open mesh A: Sheet 0 and Sheet 1 extend outside B's open top
            // (unculled), while a self-cut 3-triangle fin strip hangs deep inside B (finite triCost, w_B > 0.5).
            // Rule B un-culls the fin triangle on e so join_pieces keeps seeing valence 3.
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2, openTop: true);
            var a = new DMesh3();
            int e0 = a.AppendVertex(new Vector3d(1.6, 2.0, 2.0));
            int e1 = a.AppendVertex(new Vector3d(2.4, 2.0, 2.0));
            int u0 = a.AppendVertex(new Vector3d(2.0, 1.8, 12.0));
            int u1 = a.AppendVertex(new Vector3d(2.0, 2.2, 12.0));
            Assert.True(a.AppendTriangle(e0, e1, u0) >= 0);
            Assert.True(a.AppendTriangle(e0, u1, e1) >= 0);
            // Distinct DMesh3 vertices at the exact coordinates of (e0, e1) merge canonically in ExactMeshArrangement,
            // creating a true valence-3 non-manifold seam edge.
            int e0Fin = a.AppendVertex(new Vector3d(1.6, 2.0, 2.0));
            int e1Fin = a.AppendVertex(new Vector3d(2.4, 2.0, 2.0));
            int d0 = a.AppendVertex(new Vector3d(1.7, 2.0, 1.2));
            int d1 = a.AppendVertex(new Vector3d(2.3, 2.0, 1.2));
            int d2 = a.AppendVertex(new Vector3d(2.0, 2.0, 0.5));
            Assert.True(a.AppendTriangle(e0Fin, d0, e1Fin) >= 0);
            Assert.True(a.AppendTriangle(e1Fin, d0, d1) >= 0);
            Assert.True(a.AppendTriangle(d0, d2, d1) >= 0);
            // Horizontal self-crossing strip cutting all 3 fin triangles (at z = 1.6, 1.4, 0.9) without touching Sheet 0/1.
            int r0 = a.AppendVertex(new Vector3d(1.85, 1.9, 1.7));
            int r1 = a.AppendVertex(new Vector3d(2.15, 2.1, 1.7));
            int r2 = a.AppendVertex(new Vector3d(2.15, 2.1, 0.7));
            int r3 = a.AppendVertex(new Vector3d(1.85, 1.9, 0.7));
            a.AppendTriangle(r0, r1, r2);
            a.AppendTriangle(r0, r2, r3);

            ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.False(on.Arrangement.PostCulled[on.Arrangement.MeshTriangles[0][2]], "M9: Rule B must un-cull seam-incident fin tri");
            Assert.True(on.OpenRegionCulled >= 2, $"expected >= 2 culled on deeper fin tris, got {on.OpenRegionCulled}");
        }

        [Fact]
        public void ClosedInsideOut_And_ModeGuards_M10_M11_M13_M14()
        {
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);

            // M10: 3-input Union(closedInsideOut, openB, openC) so openCount == 2 enters PostIntersectionCullOpen;
            // closedInsideOut contains two self-intersecting closed inverted boxes so it has cutTris while
            // ExactWinding[0] remains true (must skip closedInsideOut).
            DMesh3 closedBox = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5))),
                EdgeVertices = 2
            }.Generate().MakeDMesh();
            foreach (int tid in closedBox.TriangleIndices().ToArray())
                closedBox.ReverseTriOrientation(tid);
            DMesh3 closedBox2 = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1.0, 0.8, 0.8), new Vector3d(2.0, 1.8, 1.8))),
                EdgeVertices = 2
            }.Generate().MakeDMesh();
            foreach (int tid in closedBox2.TriangleIndices().ToArray())
                closedBox2.ReverseTriOrientation(tid);
            MeshEditor.Append(closedBox, closedBox2);
            DMesh3 openB = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 3, openTop: true);
            DMesh3 openC = OpenBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2), 2, openTop: true);
            ExactMeshBoolean m10Off = new ExactMeshBoolean(new[] { new DMesh3(closedBox), new DMesh3(openB), new DMesh3(openC) }, Ops.Union) {
                AllowOpenMeshes = true, CullOpenRegions = false
            };
            ExactMeshBoolean m10On = new ExactMeshBoolean(new[] { new DMesh3(closedBox), new DMesh3(openB), new DMesh3(openC) }, Ops.Union) {
                AllowOpenMeshes = true, CullOpenRegions = true
            };
            Assert.True(m10Off.Compute(), m10Off.Error);
            Assert.True(m10On.Compute(), m10On.Error);
            Assert.Equal("", Invariance.Difference(m10Off.Result, m10On.Result));
            Assert.Equal(0, m10On.OpenRegionCulled);
            Assert.True(m10On.WindingOutsideZeroOneOfInput != null && m10On.WindingOutsideZeroOneOfInput[0]);

            // M11: UnresolvedByFastWinding = false disables R1
            ExactMeshBoolean m11 = NewOp(a, b, Ops.Union);
            m11.UnresolvedByFastWinding = false;
            m11.Compute();
            Assert.Equal(0, m11.OpenRegionCulled);

            // M13: Certificate / RetainClassification / predicate / sheet modes disable R1,
            // while pure verification/diagnostic flags keep R1 active cleanly.
            foreach (Action<ExactMeshBoolean> tweak in new Action<ExactMeshBoolean>[] {
                op => op.RecordCertificate = true,
                op => { op.RetainClassification = true; op.SkipMeshOutput = true; },
                op => op.WindingPredicate = w => w[0] > 0 || w[1] > 0,
            }) {
                ExactMeshBoolean g = NewOp(a, b, Ops.Union);
                tweak(g);
                Assert.True(g.Compute(), g.Error);
                Assert.Equal(0, g.OpenRegionCulled);
            }
            ExactMeshBoolean verify = NewOp(a, b, Ops.Union);
            verify.VerifyTracedOpenWinding = true;
            verify.RecordOpenWinding = true;
            verify.RecordStacks = true;
            Assert.True(verify.Compute(), verify.Error);
            Assert.True(verify.OpenRegionCulled >= 200);
            Assert.Equal(0L, verify.TracedMismatches);

            // Sheet role in Difference disables R1
            ExactMeshBoolean sheetOp = new ExactMeshBoolean(
                new[] {
                    new GridBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 4, 4, 4)), EdgeVertices = 2 }.Generate().MakeDMesh(),
                    OpenBox(new Vector3d(-1, -1, 2), new Vector3d(5, 5, 6), 2, openTop: true)
                }, Ops.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                AllowOpenMeshes = true
            };
            Assert.True(sheetOp.Compute(), sheetOp.Error);
            Assert.Equal(0, sheetOp.OpenRegionCulled);

            // M14: Instance reuse toggling CullOpenRegions true -> immediate pre-cancel (kills cancelled() reset) -> false -> recover
            ExactMeshBoolean reuse = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(reuse.Compute(), reuse.Error);
            Assert.True(reuse.OpenRegionCulled >= 200);
            Assert.True(reuse.OpenRegionCullEvaluations > 0);
            DMesh3 refResult = new DMesh3(reuse.Result);

            var cts = new CancellationTokenSource();
            cts.Cancel();
            reuse.Cancellation = cts.Token;
            Assert.False(reuse.Compute());
            Assert.Equal(0, reuse.OpenRegionCulled);
            Assert.Equal(0, reuse.OpenRegionCullEvaluations);

            reuse.Cancellation = CancellationToken.None;
            reuse.CullOpenRegions = false;
            Assert.True(reuse.Compute(), reuse.Error);
            Assert.Equal(0, reuse.OpenRegionCulled);
            Assert.Equal(0, reuse.OpenRegionCullEvaluations);
            Assert.Equal("", Invariance.Difference(refResult, reuse.Result));

            reuse.CullOpenRegions = true;
            Assert.True(reuse.Compute(), reuse.Error);
            Assert.True(reuse.OpenRegionCulled >= 200);
            Assert.Equal("", Invariance.Difference(refResult, reuse.Result));
        }

        [Fact]
        public void Cancellation_MidFlight_ResetsR1Counters_AndReuseRecovers()
        {
            // Mid-flight cancellation after PostIntersectionCullOpen populates OpenRegionCulled / OpenRegionCullEvaluations
            // (Class 7: kills dropping the R1 resets in ExactMeshBoolean.cancelled() or the post-cull cancelled() check).
            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 10, openTop: true);
            DMesh3 a = OpenBox(new Vector3d(1.5, 1.5, 1.5), new Vector3d(5.0, 5.0, 5.0), 10, openTop: false);
            MeshEditor.Append(a, ExactMeshBooleanTestsOpenRegionCull.DenseOpenCrossedPatch(new Vector3d(0.4, 0.4, 0.5), 0.9, 0.9, 14, 14, 0.15));

            ExactMeshBoolean refOp = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(refOp.Compute(), refOp.Error);
            Assert.True(refOp.OpenRegionCulled >= 392);
            int refCulled = refOp.OpenRegionCulled;

            bool sawCancelled = false;
            foreach (int delayMs in new[] { 0, 0, 2, 5 }) {
                using (var flightCts = new CancellationTokenSource()) {
                    ExactMeshBoolean inFlight = NewOp(a, b, Ops.Union, cullOpen: true);
                    inFlight.Cancellation = flightCts.Token;
                    int stop = 0;
                    TimeSpan delay = TimeSpan.FromMilliseconds(delayMs);
                    var watcher = new Thread(() => {
                        while (Volatile.Read(ref stop) == 0) {
                            if (Volatile.Read(ref inFlight.OpenRegionCulled) > 0) {
                                var sw = Stopwatch.StartNew();
                                while (sw.Elapsed < delay && Volatile.Read(ref stop) == 0)
                                    Thread.SpinWait(20);
                                flightCts.Cancel();
                                return;
                            }
                            Thread.SpinWait(20);
                        }
                    }) { IsBackground = true };
                    watcher.Start();
                    bool ok = inFlight.Compute();
                    Volatile.Write(ref stop, 1);
                    watcher.Join();

                    if (ok == false) {
                        sawCancelled = true;
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, inFlight.Status);
                        Assert.Null(inFlight.Result);
                        Assert.Equal(0, inFlight.OpenRegionCulled);
                        Assert.Equal(0, inFlight.OpenRegionCullEvaluations);
                        Assert.False(inFlight.R1FallbackTriggered);
                        inFlight.Cancellation = CancellationToken.None;
                        Assert.True(inFlight.Compute(), inFlight.Error);
                        ExactMeshBooleanTestsOpenRegionCull.AssertValidOpenResult(inFlight, $"post-mid-cancel reuse ({delayMs} ms)");
                    }
                    Assert.Equal("", Invariance.Difference(refOp.Result, inFlight.Result));
                    Assert.Equal(refCulled, inFlight.OpenRegionCulled);
                }
            }
            Assert.True(sawCancelled, "expected at least one mid-flight cancellation during R1 run");
        }

        [Fact]
        public void OpenInputsWithoutEffect_Fallback_M12_MatchesOff()
        {
            // Construct two open meshes A and B where A has a component C1 wholly inside an open cup of B
            // (so R1 culls C1 via w_B > 0.5) AND a component C2 crossed by a floating open plate of B
            // whose winding is 0 on both sides of the plate (so the plate alone has effect == false for B!).
            // Without the R1 OpenInputsWithoutEffect fallback, B would be misreported in OpenInputsWithoutEffect.
            // Small crossed patch C1 wholly inside open cup B where every triangle has Segments.Count > 0 so R1 culls all of C1.
            DMesh3 a = ExactMeshBooleanTestsOpenRegionCull.DenseOpenCrossedPatch(new Vector3d(0.6, 0.6, 1.0), 1.2, 1.2, 2, 2, 0.25);
            DMesh3 c2 = OpenBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2), 2, openTop: true);
            MeshEditor.Append(a, c2);

            DMesh3 b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(3.0, 3.0, 3.5), 3, openTop: true);
            // Flat open plate cutting c2 at x = 11 where B's winding is 0 in front and 0 behind c2's wall.
            int p0 = b.AppendVertex(new Vector3d(11, -1, -1));
            int p1 = b.AppendVertex(new Vector3d(11, 3, -1));
            int p2 = b.AppendVertex(new Vector3d(11, 3, 3));
            int p3 = b.AppendVertex(new Vector3d(11, -1, 3));
            b.AppendTriangle(p0, p1, p2);
            b.AppendTriangle(p0, p2, p3);

            ExactMeshBoolean off = NewOp(a, b, Ops.Difference, cullOpen: false);
            ExactMeshBoolean on = NewOp(a, b, Ops.Difference, cullOpen: true);
            Assert.True(off.Compute(), off.Error);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal(0, on.OpenRegionCulled);
            Assert.True(on.R1FallbackTriggered, "expected R1 to trigger the OpenInputsWithoutEffect exactness fallback");
            Assert.Equal(off.OpenInputsWithoutEffect.ToArray(), on.OpenInputsWithoutEffect.ToArray());
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void InfiniteCostRimNeighbour_IsNotWalkedAtZeroCost_MatchesOff()
        {
            // Kills HM18: replacing `if (double.IsInfinity(cq)) continue;` with `cq = 0` in
            // cull_finite_g_component lets Dijkstra walk onto a cut rim triangle whose box lies within
            // near of Y's open rim and falsely cull it in Union and Difference.
            DMesh3 y = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 8), 3, openTop: true);
            var x = new DMesh3();
            int v0 = x.AppendVertex(new Vector3d(2, 2, 5));
            int v1 = x.AppendVertex(new Vector3d(2, 2.4, 5));
            int v2 = x.AppendVertex(new Vector3d(1.6, 2.2, 3.5));
            int v3 = x.AppendVertex(new Vector3d(4.5, 2.1, 10));
            x.AppendTriangle(v0, v1, v2);   // deep inside cup
            x.AppendTriangle(v1, v0, v3);   // shares edge (v0, v1), leans over Y's open rim to outside

            void AddFin(Vector3d p0, Vector3d p1, Vector3d p2)
            {
                int a = x.AppendVertex(p0), b = x.AppendVertex(p1), c = x.AppendVertex(p2);
                x.AppendTriangle(a, b, c);
            }
            AddFin(new Vector3d(1.85, 2.15, 4.2), new Vector3d(1.85, 2.25, 4.2), new Vector3d(1.85, 2.2, 5.5));
            AddFin(new Vector3d(1.7, 2.2, 3.9), new Vector3d(2.2, 2.2, 3.9), new Vector3d(1.9, 2.21, 4.6));
            AddFin(new Vector3d(4.2, 2.05, 9), new Vector3d(4.2, 2.15, 9), new Vector3d(4.2, 2.1, 9.9));
            AddFin(new Vector3d(3, 2.1, 7), new Vector3d(3.2, 2.1, 7), new Vector3d(3.1, 2.15, 7.9));

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertMatchesOff(x, y, op, $"HM18 {op}", allowEmpty: true);
                if (op == Ops.Union || op == Ops.Difference) {
                    ExactMeshBoolean probe = NewOp(x, y, op, cullOpen: true);
                    Assert.True(probe.Compute(), probe.Error);
                    Assert.Equal(3, probe.OpenRegionCulled);
                }
            }
        }

        [Fact]
        public void MaxPieces_ExcludesOpenRegionCulledPieces_SucceedsWhereUnculledExceedsBudget()
        {
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);
            ExactMeshBoolean uncapped = NewOp(a, b, Ops.Union, cullOpen: true);
            Assert.True(uncapped.Compute(), uncapped.Error);

            const long budget = 707;
            foreach (bool earlyCheck in new[] { false, true }) {
                ExactMeshBoolean off = NewOp(a, b, Ops.Union, cullOpen: false);
                off.MaxPieces = budget;
                off.EnableEarlyPieceBudgetCheck = earlyCheck;
                Assert.False(off.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.BudgetExceeded, off.Status);

                ExactMeshBoolean on = NewOp(a, b, Ops.Union, cullOpen: true);
                on.MaxPieces = budget;
                on.EnableEarlyPieceBudgetCheck = earlyCheck;
                Assert.True(on.Compute(), $"early={earlyCheck}: {on.Status} {on.Error}");
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, on.Status);
                Assert.True(on.OpenRegionCulled > 0);
                Assert.True(on.Counts["predicted_pieces"] <= budget);
                ExactMeshBooleanTestsOpenRegionCull.AssertValidOpenResult(on, $"MaxPieces early={earlyCheck}");
                Assert.Equal("", Invariance.Difference(uncapped.Result, on.Result));
            }
        }
    }
}

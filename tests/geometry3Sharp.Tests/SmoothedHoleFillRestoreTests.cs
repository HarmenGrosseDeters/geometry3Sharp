using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>#1830: a failed unconstrained SmoothedHoleFill.Apply() leaves the whole mesh as it was (ids, positions, attributes, groups).</summary>
    public class SmoothedHoleFillRestoreTests
    {
        static DMesh3 WithAttributes(DMesh3 m)
        {
            m.EnableVertexNormals(Vector3f.AxisZ); m.EnableVertexColors(Vector3f.One); m.EnableVertexUVs(Vector2f.Zero); m.EnableTriangleGroups(0);
            foreach (int v in m.VertexIndices().ToList()) {
                m.SetVertexNormal(v, new Vector3f(1, 0.1f * (v % 7), 0.05f * (v % 5)).Normalized);
                m.SetVertexColor(v, new Vector3f((v % 11) / 11f, (v % 3) / 3f, 0.5f));
                m.SetVertexUV(v, new Vector2f((v % 13) / 13f, (v % 17) / 17f));
            }
            foreach (int t in m.TriangleIndices().ToList()) m.SetTriangleGroup(t, 1 + t % 5);
            return m;
        }

        // a hole by removing the triangles near a point of the surface; ids keep their gaps
        static DMesh3 Hole(DMesh3 m, Vector3d near, double radius)
        {
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(near) < radius) m.RemoveTriangle(t, true, false);
            return m;
        }

        public static DMesh3 Build(string name)
        {
            switch (name) {
                case "sphere": {
                    var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 14 }; g.Generate();
                    return WithAttributes(Hole(g.MakeDMesh(), new Vector3d(0, 0, 1), 0.3));
                }
                case "box": {
                    var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 7 }; g.Generate();
                    return WithAttributes(Hole(g.MakeDMesh(), new Vector3d(0.2, 0.1, 1), 0.45));
                }
                default: {      // noisy plane
                    var m = new DMesh3();
                    var rnd = new Random(7);
                    const int n = 20;
                    int[,] id = new int[n, n];
                    for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i)
                        id[i, j] = m.AppendVertex(new Vector3d(i, j, 0.15 * rnd.NextDouble()));
                    for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) {
                        m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                        m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                    }
                    return WithAttributes(Hole(m, new Vector3d(9.5, 9.5, 0), 3.2));
                }
            }
        }

        // a triangle standing through the middle of the hole: every fill intersects it, so Apply() gives up
        static void Stray(DMesh3 m, EdgeLoop loop, double h)
        {
            Vector3d c = Vector3d.Zero;
            foreach (int v in loop.Vertices) c += m.GetVertex(v);
            c /= loop.Vertices.Length;
            Vector3d nrm = Vector3d.Zero;
            foreach (int e in loop.Edges) nrm += m.GetTriNormal(m.GetEdgeT(e).a);
            nrm = nrm.Normalized;
            Vector3d t1 = nrm.Cross(Math.Abs(nrm.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY).Normalized;
            Vector3d t2 = nrm.Cross(t1);
            foreach (Vector3d t in new[] { t1, t2 })
                m.AppendTriangle(m.AppendVertex(c - t * 2 * h - nrm * h), m.AppendVertex(c + t * 2 * h - nrm * h), m.AppendVertex(c + nrm * 3 * h));
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (string name in new[] { "sphere", "box", "plane" })
                foreach (double f in new[] { 0.5, 1.0, 2.0, 3.0 })
                    yield return new object[] { name, f };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void FailedUnconstrainedFill_LeavesTheWholeMeshAsItWas(string name, double f)
        {
            DMesh3 m = Build(name);
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.OrderByDescending(l => l.VertexCount).First();
            double mean = 0; foreach (int e in loop.Edges) { Index2i ev = m.GetEdgeV(e); mean += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
            mean /= loop.EdgeCount;
            Stray(m, loop, mean);
            loop = new MeshBoundaryLoops(m).Loops.OrderByDescending(l => l.VertexCount).First();
            var before = new DMesh3(m);
            var fill = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = f * mean };
            Assert.False(fill.Apply());
            Assert.False(fill.RestoreIncomplete);
            Assert.Empty(fill.FillTriangles);

            Assert.Equal(before.VertexCount, m.VertexCount);
            Assert.Equal(before.TriangleCount, m.TriangleCount);
            foreach (int v in before.VertexIndices()) {
                Assert.True(m.IsVertex(v), "vertex " + v);
                Assert.True(m.GetVertex(v) == before.GetVertex(v), "position " + v);
                Assert.True(m.GetVertexNormal(v) == before.GetVertexNormal(v), "normal " + v);
                Assert.True(m.GetVertexColor(v) == before.GetVertexColor(v), "colour " + v);
                Assert.True(m.GetVertexUV(v) == before.GetVertexUV(v), "uv " + v);
            }
            foreach (int t in before.TriangleIndices()) {
                Assert.True(m.IsTriangle(t) && m.GetTriangle(t) == before.GetTriangle(t), "triangle " + t);
                Assert.Equal(before.GetTriangleGroup(t), m.GetTriangleGroup(t));
            }
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            var a = new MeshBoundaryLoops(m).Loops.Select(l => string.Join(",", l.Vertices.OrderBy(v => v))).OrderBy(x => x).ToList();
            var b = new MeshBoundaryLoops(before).Loops.Select(l => string.Join(",", l.Vertices.OrderBy(v => v))).OrderBy(x => x).ToList();
            Assert.Equal(b, a);
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
        }

        static void AssertAllVerticesFinite(DMesh3 m)
        {
            foreach (int v in m.VertexIndices())
                Assert.True(m.GetVertex(v).IsFinite, $"vertex {v} is not finite");
        }

        [Fact]
        public void Unconstrained_OpenCylinder_LoopWithARemovedVertex_ReturnsFalseWithoutThrowing()
        {
            // #2197: open cylinder (both ends open). Filling loop 0 unconstrained remeshes across the 1-ring wall. Loop 1 keeps its vertices (since #4178;
            // before, it lost them there). Apply() on a loop with a vertex that is gone previously threw NullReferenceException in RegionSnapshot.Restore.
            var gen = new OpenCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 2, Slices = 24, NoSharedVertices = false };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            var loops = new MeshBoundaryLoops(m, true);
            Assert.Equal(2, loops.Count);

            var f0 = new SmoothedHoleFill(m, loops[0]) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.5, VolumeGuard = 0 };
            Assert.True(f0.Apply());
            Assert.All(loops[1].Vertices, v => Assert.True(m.IsBoundaryVertex(v)));
            Assert.Equal(MeshResult.Ok, m.RemoveVertex(loops[1].Vertices[3]));
            var snapshotBeforeSecond = new DMesh3(m);

            var f1 = new SmoothedHoleFill(m, loops[1]) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.5 };
            Assert.False(f1.Apply());
            Assert.False(f1.RestoreIncomplete);
            Assert.Empty(f1.FillTriangles);
            Assert.Empty(f1.FillVertices);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(m);
            Assert.Equal("", Invariance.Difference(snapshotBeforeSecond, m));
        }

        [Fact]
        public void Unconstrained_CappedCylinderWithHolesAtUtm_AllLoopsFromSnapshot_DoesNotThrow()
        {
            // #2197: capped cylinder (24 slices, seed 1) with holes translated to UTM coordinates (5712043.5).
            var gen = new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 2, Slices = 24, NoSharedVertices = false };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            var rnd = new Random(1);
            for (int h = 0; h < 3; ++h) {
                var tids = m.TriangleIndices().ToList();
                int s0 = tids[rnd.Next(tids.Count)];
                var sel = new MeshFaceSelection(m);
                sel.Select(s0);
                sel.ExpandToOneRingNeighbours(1);
                foreach (int t in sel.ToArray().Take(4))
                    if (m.IsTriangle(t)) m.RemoveTriangle(t, true, false);
            }
            MeshTransforms.Translate(m, new Vector3d(632117.25, 5712043.5, 113.75));
            var loops = new MeshBoundaryLoops(m, true);
            Assert.True(loops.Count >= 2);

            int failedCount = 0;
            foreach (EdgeLoop loop in loops) {
                // (the fills before leave this loop its vertices since #4178: take one away, so that the last loop is one that cannot be filled)
                if (loop == loops[loops.Count - 1])
                    Assert.Equal(MeshResult.Ok, m.RemoveVertex(loop.Vertices[0]));
                var before = new DMesh3(m);
                var fill = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.25, VolumeGuard = 0 };   // the failing path of the unconstrained fill (the guard changes which fills fail)
                bool ok = fill.Apply();
                Assert.Equal(loop != loops[loops.Count - 1], ok);
                Assert.NotNull(fill.FillTriangles);
                Assert.NotNull(fill.FillVertices);
                if (!ok) {
                    ++failedCount;
                    Assert.False(fill.RestoreIncomplete);
                    Assert.Empty(fill.FillTriangles);
                    Assert.Empty(fill.FillVertices);
                    Assert.Equal("", Invariance.Difference(before, m));
                }
            }
            Assert.True(failedCount >= 1);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            AssertAllVerticesFinite(m);
        }

        [Fact]
        public void Unconstrained_OffsetDistanceFailedSoundness_RestoresMeshWithoutLeavingJoinTriangles()
        {
            // Kills omitting activeSnapshot.AddOurs(extrude.JoinTriangles) when OffsetDistance > 0:
            // without it, Ensure() snapshots JoinTriangles as original input and Restore() re-inserts them.
            DMesh3 m = Build("sphere");
            EdgeLoop loop = new MeshBoundaryLoops(m, true).Loops.OrderByDescending(l => l.VertexCount).First();
            Stray(m, loop, 0.25);
            loop = new MeshBoundaryLoops(m, true).Loops.OrderByDescending(l => l.VertexCount).First();
            var before = new DMesh3(m);

            var fill = new SmoothedHoleFill(m, loop) { KeepSurroundings = false,
                ConstrainToHoleInterior = false,
                TargetEdgeLength = 0.2,
                OffsetDistance = 0.2,
                OffsetDirection = -Vector3d.AxisZ
            };
            Assert.False(fill.Apply());
            Assert.False(fill.RestoreIncomplete);
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(before.VertexCount, m.VertexCount);
            Assert.Equal(before.TriangleCount, m.TriangleCount);
            foreach (int v in before.VertexIndices()) {
                Assert.True(m.IsVertex(v), "vertex " + v);
                Assert.True(m.GetVertex(v) == before.GetVertex(v), "position " + v);
                Assert.True(m.GetVertexNormal(v) == before.GetVertexNormal(v), "normal " + v);
                Assert.True(m.GetVertexColor(v) == before.GetVertexColor(v), "colour " + v);
                Assert.True(m.GetVertexUV(v) == before.GetVertexUV(v), "uv " + v);
            }
            foreach (int t in before.TriangleIndices()) {
                Assert.True(m.IsTriangle(t) && m.GetTriangle(t) == before.GetTriangle(t), "triangle " + t);
                Assert.Equal(before.GetTriangleGroup(t), m.GetTriangleGroup(t));
            }
        }

        [Fact]
        public void Unconstrained_AlreadyFilledOrShortLoop_ReturnsFalseAndLeavesMeshUnchanged()
        {
            // Direct single-call triggers of fill_result == 0 in unconstrained mode (FillTriangles was null -> NRE).
            DMesh3 m = Build("sphere");
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops[0];
            // Fill the hole first so passing the same loop again causes SimpleHoleFiller.Fill() to return false.
            Assert.True(new SimpleHoleFiller(m, loop).Fill());
            var before = new DMesh3(m);

            var fill = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.2 };
            Assert.False(fill.Apply());
            Assert.False(fill.RestoreIncomplete);
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);
            Assert.Equal("", Invariance.Difference(before, m));

            // Loop with fewer than 3 vertices (< 3 causes SimpleHoleFiller.Fill() to return false).
            var shortLoop = new EdgeLoop(m, new[] { loop.Vertices[0], loop.Vertices[1] }, new[] { loop.Edges[0] }, false);
            var fillShort = new SmoothedHoleFill(m, shortLoop) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.2 };
            Assert.False(fillShort.Apply());
            Assert.Empty(fillShort.FillTriangles);
            Assert.Empty(fillShort.FillVertices);
            Assert.Equal("", Invariance.Difference(before, m));
        }

        [Fact]
        public void Unconstrained_ReuseAfterSuccessfulFill_FailedSecondCallDoesNotDeleteFirstFill()
        {
            // Kills dropping the FillTriangles reset before fill_once: if FillTriangles retains Call 1's IDs,
            // Call 2's snapshot.Restore(useLoop, FillTriangles) adds Call 1's triangles to `fill` and deletes them.
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 14 }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            Hole(m, new Vector3d(0, 0, 1), 0.25);
            Hole(m, new Vector3d(0, 0, -1), 0.25);
            var loops = new MeshBoundaryLoops(m, true);
            Assert.Equal(2, loops.Count);

            var fill = new SmoothedHoleFill(m, loops[0]) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.2 };
            Assert.True(fill.Apply());
            int[] firstFillTris = fill.FillTriangles.ToArray();
            Assert.NotEmpty(firstFillTris);
            var afterFirst = new DMesh3(m);

            // Second call on the same instance using the already-filled loop 0 fails in SimpleHoleFiller (fill_result == 0).
            fill.FillLoop = loops[0];
            Assert.False(fill.Apply());
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);
            Assert.Equal("", Invariance.Difference(afterFirst, m));
            Assert.All(firstFillTris, tid => Assert.True(m.IsTriangle(tid)));
        }

        [Fact]
        public void Constrained_StaleLoopWithDeletedVertices_ReturnsFalseWithoutThrowing()
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 25 }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            Vector3d pole = m.GetVertex(m.MaxVertexID - 1);
            Hole(m, pole, 0.25);
            m.EnableVertexNormals(Vector3f.AxisZ);
            EdgeLoop loop = new MeshBoundaryLoops(m, true)[0];
            // Delete triangles around the first loop vertex so both that vertex and its incident loop edges are removed.
            int victimV = loop.Vertices[0];
            foreach (int t in m.VtxTrianglesItr(victimV).ToArray())
                m.RemoveTriangle(t, true, false);
            Assert.False(m.IsVertex(victimV));
            var before = new DMesh3(m);
            int tsBefore = m.ShapeTimestamp;

            var fill = new SmoothedHoleFill(m, loop) { ConstrainToHoleInterior = true, TargetEdgeLength = 0.2 };
            Assert.False(fill.Apply());
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);
            Assert.Equal(tsBefore, m.ShapeTimestamp);
            Assert.Equal("", Invariance.Difference(before, m));

            // Keep only a small opposite cap and copy-compact so stale loop vertex/edge IDs exceed DVector's 2048-element block 0:
            // kills dropping IsVertex in save_normals_near (M5), IsEdge in mean_boundary_edge (M6), and IsVertex in Restore's loop-edge rebuild (M4).
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(pole) < 1.85)
                    m.RemoveTriangle(t, true, false);
            DMesh3 compacted = new DMesh3(m, true);
            int startIdx = Array.FindIndex(loop.Vertices, (v) => v >= 2048);
            int[] rotatedVerts = loop.Vertices.Skip(startIdx).Concat(loop.Vertices.Take(startIdx)).ToArray();
            EdgeLoop staleOnCompacted = new EdgeLoop(compacted, rotatedVerts, loop.Edges, false);
            Assert.True(staleOnCompacted.Vertices[0] >= 2048 && staleOnCompacted.Vertices[1] >= 2048);
            Assert.Contains(staleOnCompacted.Edges, e => e >= 2048 && !compacted.IsEdge(e));
            var beforeCompact = new DMesh3(compacted);
            int tsCompact = compacted.ShapeTimestamp;

            var fillConstrainedCompact = new SmoothedHoleFill(compacted, staleOnCompacted) { ConstrainToHoleInterior = true, TargetEdgeLength = 0.2 };
            Assert.False(fillConstrainedCompact.Apply());
            Assert.Empty(fillConstrainedCompact.FillTriangles);
            Assert.Empty(fillConstrainedCompact.FillVertices);
            Assert.Equal(tsCompact, compacted.ShapeTimestamp);
            Assert.Equal("", Invariance.Difference(beforeCompact, compacted));

            var fillUnconstrainedCompact = new SmoothedHoleFill(compacted, staleOnCompacted) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.2 };
            Assert.False(fillUnconstrainedCompact.Apply());
            Assert.False(fillUnconstrainedCompact.RestoreIncomplete);
            Assert.Empty(fillUnconstrainedCompact.FillTriangles);
            Assert.Empty(fillUnconstrainedCompact.FillVertices);
            Assert.Equal(tsCompact, compacted.ShapeTimestamp);
            Assert.Equal("", Invariance.Difference(beforeCompact, compacted));
        }

        [Fact]
        public void Constrained_ZeroSmoothIterations_PopulatesFillTrianglesAndChecksSoundness()
        {
            DMesh3 m = Build("sphere");
            EdgeLoop loop = new MeshBoundaryLoops(m, true)[0];
            var fill = new SmoothedHoleFill(m, loop) {
                ConstrainToHoleInterior = true,
                SmoothSolveIterations = 0,
                TargetEdgeLength = 0.2
            };
            Assert.True(fill.Apply());
            Assert.NotEmpty(fill.FillTriangles);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(m);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Constrained_ZeroSmoothIterations_SimilarityAll_BitExactOnPowerOfTwo_AndFailedReapplySafe(string name)
        {
            Similarity s = Similarity.ByName(name);
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 12 }; g.Generate();
            DMesh3 baseMesh = Hole(g.MakeDMesh(), new Vector3d(0, 0, 1), 0.3);
            double baseLen = 0.2;

            DMesh3 refMesh = new DMesh3(baseMesh);
            var refFill = new SmoothedHoleFill(refMesh, new MeshBoundaryLoops(refMesh, true)[0]) {
                ConstrainToHoleInterior = true,
                SmoothSolveIterations = 0,
                TargetEdgeLength = baseLen
            };
            Assert.True(refFill.Apply());
            Assert.NotEmpty(refFill.FillTriangles);
            Assert.True(refMesh.IsClosed());

            DMesh3 m = Invariance.Transformed(baseMesh, s);
            EdgeLoop loop = new MeshBoundaryLoops(m, true)[0];
            var fill = new SmoothedHoleFill(m, loop) {
                ConstrainToHoleInterior = true,
                SmoothSolveIterations = 0,
                TargetEdgeLength = s.ApplyLength(baseLen)
            };
            Assert.True(fill.Apply());
            Assert.NotEmpty(fill.FillTriangles);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            AssertAllVerticesFinite(m);

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(m, s);
                Assert.Equal("", Invariance.Difference(refMesh, back));
            }

            // Re-applying on the now-closed loop returns false cleanly and leaves the mesh untouched.
            var afterSuccess = new DMesh3(m);
            Assert.False(fill.Apply());
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);
            Assert.Equal("", Invariance.Difference(afterSuccess, m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Unconstrained_SimilarityAll_BitExactOnPowerOfTwoScales_AndFailedCallSafeInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 12 }; g.Generate();
            DMesh3 baseMesh = Hole(g.MakeDMesh(), new Vector3d(0, 0, 1), 0.3);
            double baseLen = 0.2;

            DMesh3 refMesh = new DMesh3(baseMesh);
            var refFill = new SmoothedHoleFill(refMesh, new MeshBoundaryLoops(refMesh, true)[0]) { KeepSurroundings = false,
                ConstrainToHoleInterior = false,
                TargetEdgeLength = baseLen
            };
            Assert.True(refFill.Apply());
            Assert.True(refMesh.IsClosed());

            DMesh3 m = Invariance.Transformed(baseMesh, s);
            EdgeLoop loop = new MeshBoundaryLoops(m, true)[0];
            var fill = new SmoothedHoleFill(m, loop) { KeepSurroundings = false,
                ConstrainToHoleInterior = false,
                TargetEdgeLength = s.ApplyLength(baseLen)
            };
            Assert.True(fill.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            AssertAllVerticesFinite(m);

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(m, s);
                Assert.Equal("", Invariance.Difference(refMesh, back));
            }

            // Re-applying with the now-filled loop returns false without throwing and leaves the closed mesh untouched.
            var afterSuccess = new DMesh3(m);
            Assert.False(fill.Apply());
            Assert.Empty(fill.FillTriangles);
            Assert.Equal("", Invariance.Difference(afterSuccess, m));
        }
    }
}

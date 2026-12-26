using System;
using System.Linq;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> A region smoothing whose solve failed left the mesh as it was without a word (#3898, package 8) </summary>
    public class RegionSmoothResultTests
    {
        // a bumpy plate of n x n cells
        static DMesh3 Plate(int n, double height = 0.3)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, j, height * Math.Sin(1.7 * i + 0.9 * j)));
            int w = n + 1;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * w + i;
                    m.AppendTriangle(a, a + 1, a + w + 1); m.AppendTriangle(a, a + w + 1, a + w);
                }
            return m;
        }

        static int[] Middle(DMesh3 m, double from, double to)
        {
            return m.TriangleIndices().Where(t => { Vector3d c = m.GetTriCentroid(t); return c.x > from && c.x < to && c.y > from && c.y < to; }).ToArray();
        }

        static Vector3d[] Positions(DMesh3 m) { return m.Vertices().ToArray(); }

        [Fact]
        public void Solved_ReturnsTrue_AndTheSameMeshAsRegionSmooth()
        {
            foreach (bool preserve in new[] { false, true }) {
                DMesh3 a = Plate(16), b = Plate(16);
                Vector3d[] before = Positions(a);
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(a, Middle(a, 5, 11), 2, 2, preserve));
                LaplacianMeshSmoother.RegionSmooth(b, Middle(b, 5, 11), 2, 2, preserve);
                Vector3d[] after = Positions(a);
                Assert.Equal(after, Positions(b));
                Assert.Contains(a.VertexIndices(), v => after[v].Distance(before[v]) > 0.1);
                Assert.All(after, p => Assert.True(p.IsFinite));
                // only the region moves
                Assert.All(a.VertexIndices().Where(v => before[v].x < 2.5 || before[v].x > 13.5), v => Assert.Equal(before[v], after[v]));
            }
        }

        [Fact]
        public void Failed_ReturnsFalse_AndLeavesTheMesh()
        {
            foreach (int bad in new[] { 0, 1 }) {
                DMesh3 m = Plate(16);
                int[] tris = Middle(m, 5, 11);
                if (bad == 0) m.SetVertex(8 * 17 + 8, new Vector3d(8, 8, double.NaN));
                Vector3d[] before = Positions(m);
                double border = (bad == 1) ? double.PositiveInfinity : 10;
                Assert.False(LaplacianMeshSmoother.TryRegionSmooth(m, tris, 2, 2, false, border));
                LaplacianMeshSmoother.RegionSmooth(m, tris, 2, 2, false, border);      // (no exception)
                Vector3d[] after = Positions(m);
                for (int v = 0; v < before.Length; ++v)
                    Assert.True(before[v].x == after[v].x && before[v].y == after[v].y && before[v].z.Equals(after[v].z), $"{bad}: vertex {v}");
            }
        }

        [Fact]
        public void HoleFill_TellsThatItsSmoothingFailed()
        {
            foreach (int mode in new[] { 0, 1, 2, 3 }) {
                DMesh3 m = Plate(16);
                foreach (int t in Middle(m, 6, 10)) m.RemoveTriangle(t, true, false);
                EdgeLoop loop = new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).First();
                var fill = new SmoothedHoleFill(m, loop) { TargetEdgeLength = 1, ConstrainToHoleInterior = mode == 0, KeepSurroundings = mode == 1, RefineAndFair = mode == 3 };
                Assert.True(fill.Apply() && fill.SmoothingFailed == false, $"{mode}");
                DMesh3 n = Plate(16);
                foreach (int t in Middle(n, 6, 10)) n.RemoveTriangle(t, true, false);
                n.SetVertex(8 * 17 + 4, new Vector3d(4, 8, double.NaN));       // two rings outside of the hole
                fill = new SmoothedHoleFill(n, new MeshBoundaryLoops(n).Loops.OrderBy(l => l.VertexCount).First()) { TargetEdgeLength = 1, ConstrainToHoleInterior = mode == 0, KeepSurroundings = mode == 1, RefineAndFair = mode == 3 };
                // the fill is made all the same: by the fill that was asked for (0), the one inside of the hole that is tried first (1), or the
                // one that replaces a remeshed fill (2). The refined and faired one (3) is another surface, not smoothed that way
                Assert.True(fill.Apply() && fill.FillTriangles.Length > 0, $"{mode}");
                Assert.True(fill.SmoothingFailed == (mode != 3) && fill.ConstrainedFallbackUsed == (mode >= 2) && fill.RefinedAndFaired == (mode == 3), $"{mode}: {fill.SmoothingFailed}");
                // the same object again: without smoothing, and where there is nothing to fill
                foreach (bool hole in new[] { false, true }) {
                    fill.Mesh = Plate(16); fill.FillLoop = null; fill.EnableLaplacianSmooth = false;
                    if (hole) foreach (int t in Middle(fill.Mesh, 6, 10)) fill.Mesh.RemoveTriangle(t, true, false);
                    else fill.Mesh = new Sphere3Generator_NormalizedCube() { EdgeVertices = 4 }.Generate().MakeDMesh();
                    if (hole) fill.FillLoop = new MeshBoundaryLoops(fill.Mesh).Loops.OrderBy(l => l.VertexCount).First();
                    Assert.True(fill.Apply() == hole && fill.SmoothingFailed == false, $"{mode} {hole}");
                }
            }
        }

        // a fill of the hole in the middle of a sound plate, on which one vertex next to the hole is not finite only while the smoothing of attempt number spoiled runs
        static SmoothedHoleFill Spoiled(int spoiled, double height = 0.3, Action<Remesher> after = null)
        {
            DMesh3 m = Plate(16, height);
            foreach (int t in Middle(m, 6, 10)) m.RemoveTriangle(t, true, false);
            int near = 8 * 17 + 4, attempt = -1;
            Vector3d good = m.GetVertex(near);
            return new SmoothedHoleFill(m, new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).First()) {
                TargetEdgeLength = 1, KeepSurroundings = false,
                ConfigureRemesherF = (r, first) => {
                    if (first) {
                        if (++attempt != spoiled) return;
                        m.SetVertex(near, new Vector3d(good.x, good.y, double.NaN));
                    } else {
                        m.SetVertex(near, good);
                        foreach (int v in r.Mesh.VertexIndices())
                            if (r.Mesh.GetVertex(v).IsFinite == false) r.Mesh.SetVertex(v, good);
                        if (attempt == spoiled) after?.Invoke(r);
                    }
                }
            };
        }

        [Fact]
        public void HoleFillOfSeveralAttempts_TellsAboutTheOneThatStays()
        {
            // one attempt, which remeshes the surroundings
            SmoothedHoleFill fill = Spoiled(0);
            Assert.True(fill.Apply() && fill.SmoothingFailed && fill.SurroundingsRemeshed && fill.AttemptCount == 1);
            Assert.All(fill.Mesh.Vertices(), p => Assert.True(p.IsFinite));

            // the same where the vertex stays not finite: no fill passes the checks
            fill = Spoiled(0);
            fill.ConfigureRemesherF = null; fill.FallBackToConstrained = false;
            fill.Mesh.SetVertex(8 * 17 + 4, new Vector3d(4, 8, double.NaN));
            Assert.True(fill.Apply() == false && fill.SmoothingFailed == false && fill.FillTriangles.Length == 0);

            // the volume guard replaces it by a fill inside of the hole
            foreach (int spoiled in new[] { 0, 1 }) {
                fill = Spoiled(spoiled, -0.3);
                fill.VolumeGuard = 1e-12;
                Assert.True(fill.Apply() && fill.VolumeGuardRetried && fill.AttemptCount == 2, $"{spoiled}: {fill.AttemptCount}");
                Assert.Equal(spoiled == 1, fill.SmoothingFailed);
            }

            // the first of the fills inside of the hole is spoiled and declined for a fold, the second one is good
            fill = Spoiled(0, 0.3, r => {
                r.EnableSmoothing = r.EnableFlips = r.EnableSplits = r.EnableCollapses = false;
                r.SetProjectionTarget(null);
                r.Mesh.SetVertex(r.Mesh.VertexIndices().First(v => r.Mesh.IsBoundaryVertex(v) == false), new Vector3d(-3, 8, -0.1));
            });
            fill.ConstrainToHoleInterior = true;
            Assert.True(fill.Apply() && fill.AttemptCount == 2 && fill.SmoothingFailed == false, $"{fill.AttemptCount}, {fill.SmoothingFailed}");
        }

        [Fact]
        public void AutoHoleFill_PassesItOn()
        {
            DMesh3 m = Plate(16);
            foreach (int t in Middle(m, 6, 10)) m.RemoveTriangle(t, true, false);
            Vector3d good = m.GetVertex(8 * 17 + 4);
            m.SetVertex(8 * 17 + 4, new Vector3d(4, 8, double.NaN));       // two rings outside of the hole
            EdgeLoop hole(DMesh3 mesh) { return new MeshBoundaryLoops(mesh).Loops.OrderBy(l => l.VertexCount).First(); }
            DMesh3 bad = new DMesh3(m), sound = new DMesh3(m), minimal = new DMesh3(m);
            var fill = new AutoHoleFill(bad, hole(bad)) { TargetEdgeLength = 1, SkipMinimal = true, LiepaMaxLoopVertices = 3 };
            Assert.True(fill.Apply() && fill.UsedFill == "smoothed" && fill.SmoothingFailed, $"{fill.UsedFill} {fill.SmoothingFailed}");
            // the same object: another filler, and a smoothed fill that works
            fill.Mesh = minimal; fill.FillLoop = hole(minimal); fill.SkipMinimal = false;
            Assert.True(fill.Apply() && fill.UsedFill == "minimal" && fill.SmoothingFailed == false, $"{fill.UsedFill} {fill.SmoothingFailed}");
            sound.SetVertex(8 * 17 + 4, good);
            fill.Mesh = sound; fill.FillLoop = hole(sound); fill.SkipMinimal = true;
            Assert.True(fill.Apply() && fill.UsedFill == "smoothed" && fill.SmoothingFailed == false, $"{fill.UsedFill} {fill.SmoothingFailed}");
        }

        [Fact]
        public void AutoRepair_CountsTheFillsWithoutSmoothing()
        {
            // a sphere with two holes
            DMesh3 punched()
            {
                DMesh3 s = new Sphere3Generator_NormalizedCube() { EdgeVertices = 12, Radius = 10 }.Generate().MakeDMesh();
                foreach (int t in s.TriangleIndices().Where(t => Math.Abs(s.GetTriCentroid(t).z) > 9.2).ToArray()) s.RemoveTriangle(t, true, false);
                return s;
            }
            var repair = new MeshAutoRepair(punched()) { HoleFillMode = MeshAutoRepair.HoleFillModes.Smoothed };
            // spoil one vertex near the hole while it is filled; put back after the step
            Vector3d good = Vector3d.Zero; int near = -1, times = 0; bool filling = false;
            repair.StageHook = () => {
                EdgeLoop loop = new MeshBoundaryLoops(repair.Mesh).Loops.FirstOrDefault(l => l.VertexCount > 4);
                if (loop == null || near >= 0 || filling == false) return;
                near = repair.Mesh.VtxVerticesItr(loop.Vertices[0]).First(v => repair.Mesh.IsBoundaryVertex(v) == false);
                good = repair.Mesh.GetVertex(near); ++times;
                repair.Mesh.SetVertex(near, new Vector3d(good.x, good.y, double.NaN));
            };
            repair.OnStage = (name, mesh) => {
                filling = name == "fill_trivial_holes";       // (the smoothed fills come next)
                if (near >= 0 && times == 1 && mesh.IsVertex(near)) { mesh.SetVertex(near, good); ++times; }
            };
            Assert.True(repair.Apply() && times == 2 && repair.Errors.Count == 0);
            Assert.True(repair.Mesh.IsClosed() && repair.Mesh.Vertices().All(p => p.IsFinite));
            Assert.Equal(1, repair.UnsmoothedFillCount);
            // the same object again
            repair.StageHook = null; repair.OnStage = null; repair.Mesh = punched();
            Assert.True(repair.Apply() && repair.Mesh.IsClosed());
            Assert.Equal(0, repair.UnsmoothedFillCount);
        }

        [Fact]
        public void PowerOfTwoScales_GiveTheSameResultBitForBit_AllSimilaritiesTheSameShape()
        {
            DMesh3 plain = Plate(12);
            int[] tris = Middle(plain, 4, 8);
            Assert.True(LaplacianMeshSmoother.TryRegionSmooth(plain, tris, 2, 1, true));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Plate(12);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(m, tris, 2, 1, true), s.Name);
                foreach (int v in m.VertexIndices()) {
                    if (s.IsExact) Assert.Equal(s.Apply(plain.GetVertex(v)), m.GetVertex(v));
                    else Assert.True(s.Apply(plain.GetVertex(v)).Distance(m.GetVertex(v)) <= s.Scale * (1e-7 + 64 * s.Resolution(12)), $"{s.Name}: vertex {v}");
                }
            }
        }

        // above 10,000 vertices the conjugate gradients run out of steps on a region held at its border: the direct solve comes first, with the same result
        [Fact]
        public void TheDirectSolveFirst_GivesTheSameResultAsAfterTheGradients()
        {
            var results = new List<Vector3d[]>();
            foreach (bool direct in new[] { false, true }) {
                DMesh3 m = Plate(110);
                var s = new LaplacianMeshSmoother(m) { DirectFirst = direct };
                foreach (int v in m.VertexIndices())
                    if (m.IsBoundaryVertex(v)) s.SetConstraint(v, m.GetVertex(v) + 0.1 * Math.Sin(v) * Vector3d.AxisZ, 10, false);
                var result = new Vector3d[m.MaxVertexID];
                Assert.True(s.Solve(result));
                results.Add(result);
            }
            Assert.True(results[0].Length > 10000);
            Assert.Equal(results[0], results[1]);
        }
    }
}

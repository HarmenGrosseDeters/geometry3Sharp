using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshTetrahedralization.FinalDihedralDegrees: the finished tets are improved once more towards a larger angle
    public class TetFinalAngleTests
    {
        static DMesh3 Box(double x, double y, double z)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(x, y, z)) }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply(); return m;
        }
        static DMesh3 Input(string name)
        {
            switch (name) {
                case "ball": return new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
                case "cross": { DMesh3 m = Box(1, 0.3, 0.3); MeshEditor.Append(m, Box(0.3, 1, 0.31)); return m; }
                case "bar": return Box(1, 0.2, 0.2);
                default: return Box(1, 1, 1);
            }
        }
        static MeshTetrahedralization Run(DMesh3 m, double final, Action<MeshTetrahedralization> set = null)
        {
            var tm = new MeshTetrahedralization(m) { RelativeAlpha = 15, RelativeOffset = 300, FinalDihedralDegrees = final }; set?.Invoke(tm);
            Assert.Equal(tm.Compute(), tm.Status == MeshTetrahedralization.TetStatus.Success); return tm;
        }
        static void AssertSameTets(TetMesh3 a, TetMesh3 b, double scale = 1)
        {
            Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); Assert.Equal(a.Vertices.ConvertAll(v => v * scale), b.Vertices);
        }

        [Theory, InlineData("ball", 15), InlineData("cross", 15), InlineData("bar", 15), InlineData("cube", 15), InlineData("cube", 25)]
        public void EveryTetReachesTheAngle(string name, double degrees)
        {
            DMesh3 m = Input(name); MeshTetrahedralization off = Run(m, 0), on = Run(m, degrees);
            Assert.InRange(off.Targets.WorstMinDihedral, 10, 11); Assert.True(on.Targets.WorstMinDihedral >= degrees); Assert.Equal(on.Targets.WorstMinDihedral, TetMeshQuality.Measure(on.Result).MinDihedral.Worst);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, on.Status); Assert.Null(TetMeshQuality.NotValidReason(on.Result)); Assert.Equal(1, on.Counts["final_angle"]);
            // the numbers are those of the new tets
            TetMeshFidelity f = TetMeshFidelity.Measure(on.Result, m); f.Judge(on.Result, m);
            Assert.True(on.Fidelity.VolumeError <= on.MaxVolumeError); Assert.Equal(f.VolumeError, on.Fidelity.VolumeError); Assert.Equal(f.VolumeDrift, on.Fidelity.VolumeDrift); if (name != "cross") Assert.Equal(TetMeshFidelity.TopologyResult.Same, on.Fidelity.Topology);       // (an input that crosses itself is not counted)
            // the wrap and the finer tries are those without the option
            Assert.Equal(off.Wrap.Result.Vertices(), on.Wrap.Result.Vertices()); Assert.Equal(off.UsedOffset, on.UsedOffset);
        }

        [Fact]
        public void OffByDefault_AndUpToTheFirstAngle()
        {
            Assert.Equal(0, new MeshTetrahedralization(Box(1, 1, 1)).FinalDihedralDegrees);
            MeshTetrahedralization off = Run(Input("cube"), 0);
            void same(double degrees, Action<MeshTetrahedralization> set = null) { MeshTetrahedralization t = Run(Input("cube"), degrees, set); AssertSameTets(off.Result, t.Result); Assert.False(t.Counts.ContainsKey("final_angle")); }
            same(10); same(double.NaN); same(-5); same(off.Targets.WorstMinDihedral);
            void unimproved(MeshTetrahedralization t) { t.Improve = false; t.SliverDihedralDegrees = 5; }
            off = Run(Input("cube"), 0, unimproved); Assert.True(off.Targets.MinDihedralMet); same(off.Targets.WorstMinDihedral + 5, unimproved);
            off = Run(Input("cube"), 0, t => t.SliverDihedralDegrees = 0); same(15, t => t.SliverDihedralDegrees = 0);
        }

        // tets that did not reach the first angle: the second would work long and change little
        [Fact]
        public void NotWhereTheFirstAngleWasMissed()
        {
            void set(MeshTetrahedralization t) { t.MaxImproveVisitsPerVertex = 1e-9; }          // (one visit)
            MeshTetrahedralization off = Run(Input("cross"), 0, set), on = Run(Input("cross"), 15, set);
            Assert.False(off.Targets.MinDihedralMet); AssertSameTets(off.Result, on.Result); Assert.False(on.Counts.ContainsKey("final_angle")); Assert.Equal(MeshTetrahedralization.TetStatus.Success, on.Status);
        }

        // the smoothing moves the boundary by a part of the offset: a volume that leaves the limit by that keeps the tets before, and the success
        [Fact]
        public void AMissedLimitKeepsTheTetsBefore()
        {
            DMesh3 m = Input("bar"); MeshTetrahedralization off = Run(m, 0), on = Run(m, 15);
            double limit = (off.Fidelity.VolumeError + on.Fidelity.VolumeError) / 2; Assert.True(off.Fidelity.VolumeError < limit);
            MeshTetrahedralization kept = Run(m, 15, t => t.MaxVolumeError = limit);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, kept.Status); Assert.Equal(0, kept.Counts["final_angle"]); AssertSameTets(off.Result, kept.Result);
            Assert.Equal(off.Fidelity.VolumeError, kept.Fidelity.VolumeError); Assert.Equal(off.Targets.WorstMinDihedral, kept.Targets.WorstMinDihedral); Assert.Null(kept.Error);
        }

        [Fact]
        public void WithoutLimitsOnTheInput()
        {
            MeshTetrahedralization on = Run(Input("cube"), 15, t => { t.MaxVolumeError = 0; t.RequireSameTopology = false; });
            Assert.True(on.Targets.WorstMinDihedral >= 15); Assert.Equal(1, on.Counts["final_angle"]); Assert.True(double.IsNaN(on.Fidelity.VolumeError)); Assert.False(double.IsNaN(on.Fidelity.VolumeDrift));
        }

        // an angle that cannot be reached: better, never worse
        [Fact]
        public void AnAngleOutOfReach_IsStillNoLoss()
        {
            MeshTetrahedralization off = Run(Input("cube"), 0), on = Run(Input("cube"), 40, t => t.MaxImproveVisitsPerVertex = 20);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, on.Status); Assert.InRange(on.Targets.WorstMinDihedral, off.Targets.WorstMinDihedral, 39.9); Assert.Null(TetMeshQuality.NotValidReason(on.Result));
        }

        [Theory, InlineData("Run", 1), InlineData("Run", 3), InlineData("ImproveFinalAngle", 1)]
        public void Cancelled_KeepsTheTetsBefore(string where, int at)
        {
            MeshTetrahedralization off = Run(Input("cube"), 0); int asked = 0; bool stopped = false;
            MeshTetrahedralization tm = Run(Input("cube"), 15, t => t.CancelF = () => {
                if (stopped) return true;
                string s = new System.Diagnostics.StackTrace().ToString(); if (!s.Contains("ImproveFinalAngle") || s.Contains("TetMeshImprover") != (where == "Run")) return false;
                return stopped = ++asked >= at;
            });
            Assert.True(stopped); Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); AssertSameTets(off.Result, tm.Result); Assert.Equal(off.Targets.WorstMinDihedral, tm.Targets.WorstMinDihedral);
        }

        // the samples say more than the limit, so the volume is measured exactly: a cancel stops that too
        [Fact]
        public void CancelledDuringTheExactVolume_KeepsTheTetsBefore()
        {
            // (without the limit on the distance: it asks for a finer try, which is far below the limit on the volume)
            Action<MeshTetrahedralization> any = t => t.MaxWholeDistance = 0; MeshTetrahedralization off = Run(Input("cross"), 0, any), on = Run(Input("cross"), 15, any); Assert.True(on.Fidelity.VolumeBySamples && on.Fidelity.VolumeError > off.Fidelity.VolumeError);
            double limit = (off.Fidelity.VolumeError + on.Fidelity.VolumeError) / 2; bool asked = false;
            MeshTetrahedralization tm = Run(Input("cross"), 15, t => { any(t); t.MaxVolumeError = limit; t.CancelF = () => {
                string s = new System.Diagnostics.StackTrace().ToString(); if (!s.Contains("ImproveFinalAngle") || !s.Contains("MeasureVolumesExactly")) return false;
                asked = true; return true;
            }; });
            Assert.True(asked); Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); AssertSameTets(off.Result, tm.Result); Assert.Equal(off.Targets.WorstMinDihedral, tm.Targets.WorstMinDihedral);
        }

        [Fact]
        public void KeepInputSurfaceAndSurfaceTolerance_AreLeftAsTheyAre()
        {
            foreach (Action<MeshTetrahedralization> set in new Action<MeshTetrahedralization>[] { t => { t.KeepInputSurface = true; t.SliverDihedralDegrees = 5; }, t => { t.SurfaceTolerance = 0.01; t.SliverDihedralDegrees = 5; } }) {
                MeshTetrahedralization off = Run(Input("cube"), 0, set), on = Run(Input("cube"), 60, set);
                Assert.True(off.Targets.MinDihedralMet && off.Targets.WorstMinDihedral < 60); Assert.Equal(MeshTetrahedralization.TetStatus.Success, off.Status); Assert.Null(off.SurfaceToleranceRefusal); AssertSameTets(off.Result, on.Result); Assert.False(on.Counts.ContainsKey("final_angle"));
            }
        }

        [Fact]
        public void SameUnderScaling_AndOnASecondCall()
        {
            MeshTetrahedralization first = null;
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization tm = Run(Invariance.Transformed(Input("cube"), s), 15); first = first ?? tm;
                Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.True(tm.Targets.WorstMinDihedral >= 15);
                if (s.IsExact) AssertSameTets(first.Result, tm.Result, s.Scale);
            }
            TetMesh3 before = first.Result; Assert.True(first.Compute()); AssertSameTets(before, first.Result); Assert.Equal(1, first.Counts["final_angle"]);
        }
    }
}

using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // tries of the tet mesher whose wrap proves that they miss MaxVolumeError are not meshed (#2964): the answers stay as they are without that
    public class TetMeshFarTriesTests
    {
        static DMesh3 Box(Vector3d half, Vector3d at = default) => new TrivialBox3Generator { Box = new Box3d(at, half) }.Generate().MakeDMesh();
        static DMesh3 Joined(params DMesh3[] parts) { var m = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(m, p); return m; }
        // every triangle with vertices of its own, as a file gives them
        static DMesh3 Loose(DMesh3 m)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); s.AppendTriangle(s.AppendVertex(m.GetVertex(i.a)), s.AppendVertex(m.GetVertex(i.b)), s.AppendVertex(m.GetVertex(i.c))); }
            return s;
        }
        static MeshTetrahedralization Run(DMesh3 m, bool skip, Action<MeshTetrahedralization> set = null)
        {
            var tm = new MeshTetrahedralization(m) { RelativeAlpha = 4, RelativeOffset = 240, Improve = false, SkipFarTries = skip }; set?.Invoke(tm); tm.Compute(); return tm;
        }
        static void AssertSame(MeshTetrahedralization a, MeshTetrahedralization b)
        {
            Assert.Equal(a.Status, b.Status); Assert.Equal(a.Error, b.Error); Assert.Equal(a.Counts, b.Counts); Assert.Equal(a.UsedAlpha, b.UsedAlpha); Assert.Equal(a.UsedOffset, b.UsedOffset);
            Assert.Equal(a.Result.Vertices, b.Result.Vertices); Assert.Equal(a.Result.Tets, b.Result.Tets); Assert.Equal(a.Result.BoundaryTriangles, b.Result.BoundaryTriangles);
            Assert.Equal(a.Fidelity.VolumeError, b.Fidelity.VolumeError); Assert.Equal(a.Fidelity.Topology, b.Fidelity.Topology); Assert.Equal(a.Fidelity.SurfaceDistance, b.Fidelity.SurfaceDistance);
            Assert.Equal(a.RelativeAlpha, b.RelativeAlpha); Assert.Equal(a.RelativeOffset, b.RelativeOffset); Assert.Equal(a.Targets.WorstMinDihedral, b.Targets.WorstMinDihedral);
            Assert.Null(TetMeshQuality.NotValidReason(b.Result));
        }
        // both ways, with the number of tries skipped and of those made up for
        static MeshTetrahedralization Both(DMesh3 m, int skipped, int madeUp, Action<MeshTetrahedralization> set = null)
        {
            MeshTetrahedralization all = Run(m, false, set), tm = Run(m, true, set); AssertSame(all, tm);
            Assert.Equal(0, all.FarTriesSkipped); Assert.True((skipped, madeUp) == (tm.FarTriesSkipped, tm.FarTriesMadeUp), tm.FarTriesSkipped + " skipped, " + tm.FarTriesMadeUp + " made up for, first errors " + all.Fidelity.VolumeError); return tm;
        }
        static DMesh3 Plate() => Box(new Vector3d(0.5, 0.5, 0.006));

        [Fact]
        public void TheAnswerIsTheSame()
        {
            Assert.True(new MeshTetrahedralization(Plate()).SkipFarTries);
            // solved by the third finer try, which needs the numbers of the second
            MeshTetrahedralization tm = Both(Plate(), 2, 0); Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Equal(3, tm.Counts["fidelity_retries"]);
            // again on the same instance
            TetMesh3 first = tm.Result; Assert.True(tm.Compute()); Assert.Equal(first.Vertices, tm.Result.Vertices); Assert.Equal(2, tm.FarTriesSkipped);
            // refused, the last try is the best
            tm = Both(Plate(), 2, 0, t => t.FidelityRetries = 2); Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status);
            // the last try allowed is never skipped
            tm = Both(Plate(), 1, 0, t => t.FidelityRetries = 1); Assert.Equal(1, tm.Counts["fidelity_retries"]);
            Both(Plate(), 0, 0, t => t.FidelityRetries = 0);
        }

        [Fact]
        public void DoubledVerticesAndSeveralParts_AreSkippedToo()
        {
            Both(Loose(Plate()), 2, 0);
            DMesh3 slab = Box(new Vector3d(0.5, 0.5, 0.05)), turned = Box(new Vector3d(0.5, 0.5, 0.05), new Vector3d(0, 0, 2)); turned.ReverseOrientation();
            Both(Joined(slab, turned), 2, 0, t => { t.FidelityRetries = 2; t.MaxVolumeError = 0.01; });
        }

        [Fact]
        public void WhereNothingIsProven_NoTryIsSkipped()
        {
            DMesh3 open = Plate(); open.RemoveTriangle(0); Both(open, 0, 0, t => t.FidelityRetries = 1);
            // (a run that can be cancelled keeps the best try before)
            Both(Plate(), 0, 0, t => { t.FidelityRetries = 1; t.CancelF = () => false; });
            Both(Plate(), 0, 0, t => { t.FidelityRetries = 1; t.MaxVolumeError = 0; });
            // (the options that change the wrap or the sizes after it)
            Both(Plate(), 0, 0, t => { t.FidelityRetries = 1; t.CreaseAngleDegrees = 30; });
            Both(Plate(), 0, 0, t => { t.FidelityRetries = 1; t.TargetEdgeLength = 0.5; });
            // a first try far off, and within a wide limit
            MeshTetrahedralization wide = Both(Box(new Vector3d(0.5, 0.5, 0.05)), 0, 0, t => t.MaxVolumeError = 0.9); Assert.InRange(wide.Fidelity.VolumeError, 0.07, 0.89); Assert.DoesNotContain("fidelity_retries", wide.Counts.Keys);
            // a sheet, 100 times as large with the offset, gets no finer try
            Both(Box(new Vector3d(0.5, 0.5, 0.00002)), 0, 0);
        }

        [Fact]
        public void APartTwistedThroughItself_IsNotSkipped()
        {
            // closed, oriented, one part, and its signed volume counts the twisted end as negative: the bound says more than 50 %, the first try is within 5 %
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 12 }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); double u = (p.x - 0.4) / 0.6; if (u > 0) m.SetVertex(v, new Vector3d(p.x + 2 * u, p.y * (1 - 2 * u), p.z)); }
            MeshTetrahedralization tm = Both(m, 0, 0, t => { t.RelativeAlpha = 40; t.RelativeOffset = 600; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.DoesNotContain("fidelity_retries", tm.Counts.Keys);
            Assert.True(Math.Abs(TetMeshFidelity.SignedVolume(tm.Wrap.Result)) > 1.5 * TetMeshFidelity.LargestVolume(m), "no case for this test, error " + tm.Fidelity.VolumeError + ", bound " + (Math.Abs(TetMeshFidelity.SignedVolume(tm.Wrap.Result)) / TetMeshFidelity.LargestVolume(m) - 1));
        }

        [Fact]
        public void ASmallTwistedEnd_IsSeenAtTheFinerTry()
        {
            // a bar with a twisted end, its signed volume 4 % too small: far above the limit that does not matter, at the second try it decides
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(3, 1, 1)), EdgeVertices = 13 }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); double u = 2 * p.x - 5; if (u > 0) m.SetVertex(v, new Vector3d(p.x, p.y * (1 - 2 * u), p.z)); }
            MeshTetrahedralization tm = Both(m, 1, 0, t => { t.RelativeAlpha = 4; t.RelativeOffset = 50; t.FidelityRetries = 2; t.MaxVolumeError = 0.14; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Equal(1, tm.Counts["fidelity_retries"]);
            Assert.True(Math.Abs(TetMeshFidelity.SignedVolume(tm.Wrap.Result)) / TetMeshFidelity.LargestVolume(m) - 1 > tm.MaxVolumeError + 0.01, "no case for this test, error " + tm.Fidelity.VolumeError + ", bound " + (Math.Abs(TetMeshFidelity.SignedVolume(tm.Wrap.Result)) / TetMeshFidelity.LargestVolume(m) - 1));
        }

        [Fact]
        public void ARefusalWithTwoMisses_ChoosesAmongAllTries()
        {
            // two plates closer than any offset: joined, and the volume is too large as well, so the last try is not known to be the best
            DMesh3 two = Joined(Plate(), Box(new Vector3d(0.5, 0.5, 0.006), new Vector3d(0, 0, 0.0121)));
            MeshTetrahedralization tm = Both(two, 1, 1, t => { t.FidelityRetries = 1; t.RequireSameTopology = true; }); Assert.Contains("volume", tm.Error); Assert.Contains("joined", tm.Error);
        }

        [Fact]
        public void AFinerTryThatDoesNotFinish_LeavesTheTryBefore()
        {
            // the finer wrap is too large, or the refinement ends at the limit of points: the first try is returned, meshed from its wrap
            MeshTetrahedralization tm = Both(Plate(), 1, 1, t => { t.FidelityRetries = 1; t.MaxFinerWrapTriangles = 10; }); Assert.Contains("a finer wrap was not tried", tm.Error);
            Assert.InRange(tm.Mesh.CachedBounds.DiagonalLength / tm.UsedAlpha, 3.9, 4.1);
            Both(Plate(), 2, 2, t => { t.FidelityRetries = 2; t.MaxFinerPoints = 300; });
        }

        [Fact]
        public void Similarities_GiveTheSameAnswer()
        {
            MeshTetrahedralization first = null;
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization tm = Run(Invariance.Transformed(Plate(), s), true, t => t.FidelityRetries = 2); first = first ?? tm; Assert.Equal(2, tm.FarTriesSkipped);
                if (s.IsExact) { Assert.Equal(first.Result.Tets, tm.Result.Tets); Assert.Equal(first.Fidelity.VolumeError, tm.Fidelity.VolumeError); }
            }
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LargestVolume_IsTheSumOfTheParts(string frame)
        {
            Similarity s = Similarity.ByName(frame); double cube = 8 * s.Scale * s.Scale * s.Scale;
            void check(DMesh3 m, double cubes) { double v = TetMeshFidelity.LargestVolume(Invariance.Transformed(m, s)) / cube; double tol = s.IsExact ? 1e-14 : 1e-6; Assert.InRange(v, cubes * (1 - tol), cubes * (1 + tol)); }
            DMesh3 unit = Box(Vector3d.One), inner = Box(0.5 * Vector3d.One), beside = Box(Vector3d.One, new Vector3d(5, 0, 0)); beside.ReverseOrientation(); inner.ReverseOrientation();
            check(unit, 1); check(Loose(unit), 1); check(Joined(unit, unit), 2); check(Joined(unit, beside), 2); check(Loose(Joined(unit, beside)), 2); check(Joined(unit, inner), 1.125);
            // open, or with one triangle turned over: no volume to compare with
            DMesh3 open = Box(Vector3d.One); open.RemoveTriangle(0); Assert.True(double.IsNaN(TetMeshFidelity.LargestVolume(open)));
            DMesh3 one = Loose(unit); one.ReverseTriOrientation(0); Assert.True(double.IsNaN(TetMeshFidelity.LargestVolume(one))); Assert.True(double.IsNaN(TetMeshFidelity.LargestVolume(new DMesh3())));
        }
    }
}

using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshTetrahedralization builds the search structures of its input once per Compute(); the results are those of new ones each time
    public class TetInputStructuresTests
    {
        static DMesh3 Box(double x, double y, double z, double shift = 0)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(shift, 0, 0), new Vector3d(x, y, z)) }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply(); return m;
        }

        static DMesh3 Input(string name)
        {
            DMesh3 m = Box(1, 1, 0.05);
            switch (name) {
                case "crossing": MeshEditor.Append(m, Box(0.05, 1, 1)); break;
                case "apart": MeshEditor.Append(m, Box(1, 1, 0.05, 3)); break;
                case "open": m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 8 }.Generate().MakeDMesh(); new MergeCoincidentEdges(m).Apply(); m.RemoveTriangle(5); break;
                case "hollow": { m = Box(1, 1, 1); DMesh3 c = Box(0.5, 0.5, 0.5); c.ReverseOrientation(); MeshEditor.Append(m, c); break; }
            }
            return m;
        }

        static MeshTetrahedralization Run(DMesh3 m, bool keep, Action<MeshTetrahedralization> set)
        {
            var tm = new MeshTetrahedralization(m) { RelativeAlpha = 10, RelativeOffset = 150, KeepInputStructures = keep }; set?.Invoke(tm); tm.Compute(); return tm;
        }

        static void AssertSame(MeshTetrahedralization a, MeshTetrahedralization b)
        {
            Assert.Equal(a.Status, b.Status); Assert.Equal(a.Error, b.Error); Assert.Equal(a.Counts, b.Counts);
            Assert.Equal(a.Result.Vertices, b.Result.Vertices); Assert.Equal(a.Result.Tets, b.Result.Tets); Assert.Equal(a.Result.BoundaryTriangles, b.Result.BoundaryTriangles);
            foreach (Func<TetMeshFidelity, double> value in new Func<TetMeshFidelity, double>[] { f => f.VolumeError, f => f.ExcessVolume, f => f.MissingVolume, f => f.VolumeDrift, f => f.SurfaceDistance,
                f => f.MaxBoundaryVertexToInput, f => f.MaxInputVertexToBoundary, f => (double)f.Topology }) Assert.Equal(value(a.Fidelity), value(b.Fidelity));
        }

        [Theory, InlineData("plate"), InlineData("crossing"), InlineData("apart"), InlineData("open"), InlineData("hollow"), InlineData("plate", true)]
        public void TheResultIsThatOfNewStructures(string name, bool crease = false)
        {
            void set(MeshTetrahedralization t) { t.FillEnclosedCavities = name == "hollow"; if (crease) t.CreaseAngleDegrees = 40; }
            DMesh3 m = Input(name); MeshTetrahedralization kept = Run(m, true, set), anew = Run(m, false, set);
            AssertSame(anew, kept); Assert.True(kept.InputStructuresBuilt < anew.InputStructuresBuilt, kept.InputStructuresBuilt + " " + anew.InputStructuresBuilt);
        }

        [Fact]
        public void OneTreeAndOneOracle_ForAllTries()
        {
            MeshTetrahedralization tm = Run(Input("plate"), true, null);
            // a tree, an oracle and the distances to the result of each try that was meshed
            Assert.Equal(2, tm.Counts["fidelity_retries"]); Assert.Equal(2, tm.FarTriesSkipped); Assert.Equal(2 + 1, tm.InputStructuresBuilt);
            Assert.Equal(2 + 3, Run(Input("plate"), true, t => t.SkipFarTries = false).InputStructuresBuilt);
            // the public wrap does not keep them alive
            Assert.NotNull(tm.Wrap); Assert.Null(tm.Wrap.Shared);
        }

        [Fact]
        public void AChangedInputGetsNewStructures()
        {
            DMesh3 m = Box(1, 1, 1); var tm = new MeshTetrahedralization(m) { RelativeAlpha = 10, RelativeOffset = 150 }; Assert.True(tm.Compute());
            MeshTransforms.Scale(m, 1, 1, 0.5); Assert.True(tm.Compute()); AssertSame(Run(m, false, null), tm);

            // (two meshes made alike have the same timestamp)
            var s = new TetInputStructures(); m = Box(1, 1, 1); DMesh3 other = Box(1, 1, 1); Assert.Equal(m.Timestamp, other.Timestamp); DMeshAABBTree3 first = s.Tree(m);
            Assert.Same(first, s.Tree(m)); Assert.NotSame(first, s.Tree(other)); first = s.Tree(m);
            m.SetVertex(0, m.GetVertex(0) * 1.5); Assert.NotSame(first, s.Tree(m)); Assert.Equal(4, s.Built);
            AlphaWrapOracle make() { return new AlphaWrapOracle(new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY }, new Vector3d[0]); }
            AlphaWrapOracle oracle = s.Oracle(m, make); Assert.Same(oracle, s.Oracle(m, make)); Assert.NotSame(oracle, s.Oracle(other, make));
            // the distances to one result, for one input
            DMesh3 boundary = tm.Result.ToSurfaceMesh(); var distances = s.Distances(m, tm.Result, boundary);
            Assert.Same(distances, s.Distances(m, tm.Result, boundary)); Assert.NotSame(distances, s.Distances(other, tm.Result, boundary));
        }
    }
}

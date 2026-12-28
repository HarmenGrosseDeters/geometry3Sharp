using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using static gs.MeshMiteredOffset;
namespace geometry3Sharp.Tests
{
    // (#3134) the cut and the check behind it, each alone: see MeshMiteredOffsetSpikeTests
    public class MeshMiteredOffsetSpikeInternalsTests
    {
        static MeshMiteredOffset Run(DMesh3 m, OffsetModes mode, bool cuts)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = 1, SpikeCutsEnabled = cuts };
            op.Compute();
            return op;
        }

        // without the cuts the check refuses the spike. It says so
        [Fact]
        public void TheCheck_RefusesASpikeThatWasNotCut()
        {
            foreach (var (m, mode, label) in new[] {
                (SpikeShapes.ChamferedBar(0.25, -1e-4), OffsetModes.Outward, "bar"),
                (SpikeShapes.ChamferedBar(0.25, -1e-4), OffsetModes.DoubleSided, "bar, both sides"),
                (SpikeShapes.FootedPlate(16, 0.015, 1.5), OffsetModes.Outward, "plate"),
                (SpikeShapes.OpenSheet(49, thin: true), OffsetModes.DoubleSided, "sheet") })
            {
                MeshMiteredOffset with = Run(new DMesh3(m), mode, true), without = Run(new DMesh3(m), mode, false);
                Assert.True(with.Status == OffsetStatus.Success, label + ": " + with.Error);
                Assert.True(with.SpikeCutCornerCount > 0, label);
                Assert.True(without.Status == OffsetStatus.Failed && without.Result == null, label + ": " + without.Status);
                Assert.Contains("has a spike", without.Error);
                Assert.Equal(0, without.SpikeCutCornerCount);
            }
        }

        // a shape without spikes: no corner is cut, and the result is the same bit for bit
        [Fact]
        public void NoSpike_NoCut()
        {
            DMesh3 m = SpikeShapes.ChamferedBar(0, 0);
            MeshMiteredOffset with = Run(new DMesh3(m), OffsetModes.Outward, true), without = Run(new DMesh3(m), OffsetModes.Outward, false);
            Assert.Equal(OffsetStatus.Success, with.Status);
            Assert.Equal(0, with.SpikeCutCornerCount);
            Assert.Equal("", Invariance.Difference(with.Result, without.Result));
        }

        // the cut uses the offset plane that the prisms of a patch share (its vertices disagree on it by rounding), not a plane through the nearest point: else the corner ends beside the prisms
        [Fact]
        public void TheCut_UsesTheSharedPlaneOfAPatch()
        {
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 1e-6) };
            var tris = new List<Index3i> { new Index3i(0, 1, 2) };
            var normals = new[] { Vector3d.AxisZ };
            var patch = new[] { 0 };
            var mesh = new DMesh3();
            foreach (Vector3d v in verts) mesh.AppendVertex(v);
            mesh.AppendTriangle(tris[0]);
            var at = new List<int> { 0 };
            var planes = new PatchPlanes(1, verts, tris, new[] { true }, normals, patch, new[] { at, at, at }, 0.5, true);
            var shared = new OffsetPlanesAt(mesh, verts, tris, normals, patch, planes, 0.5);
            Assert.Equal(0.5 + 1e-6, shared.PlaneOffset(0, verts[0], 1), 1e-15);
            Assert.Equal(0.5, shared.PlaneOffset(0, verts[2], -1), 1e-15);
            var own = new OffsetPlanesAt(mesh, verts, tris, normals, patch, null, 0.5);
            Assert.Equal(0.5, own.PlaneOffset(0, verts[0], 1), 1e-15);
        }
    }
}

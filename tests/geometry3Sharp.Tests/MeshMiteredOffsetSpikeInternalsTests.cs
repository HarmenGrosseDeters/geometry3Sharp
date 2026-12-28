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
    }
}

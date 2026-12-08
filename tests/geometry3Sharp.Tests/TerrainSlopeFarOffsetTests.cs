// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2335, through the public API only (this file compiles against the library before the fix: CI compares the new tests with the base): a
    /// design whose coordinates are 3e7 times its size, in a frame where the catch point merge reaches a quarter of the terrain cell, used to end in
    /// CompositeFailed ("non-manifold composite": one terrain piece emitted by two parts); the composite now builds again with the moved points at
    /// their own positions, and the run succeeds. The internal checks (no attempt ended in an exception) are in TerrainSlopeBookedCatchPointTests,
    /// which reads the runs of this class.
    /// </summary>
    public class TerrainSlopeFarOffsetTests
    {
        // the wavy 32-gon of r 100 m on waves of 30 m (TerrainSlopeBandRepairTests.WavyOnWaves) at a plain offset of a few 1e9 m, rotated 31 degrees about z
        // (scale 1), starting at the margin 8e-6 that its second attempt had: the first attempt at the default margin has needles of 4 ulps and
        // raises it to that, so starting there skips an attempt of 3 s
        static TerrainSlopeDesign Far(double offset)
        {
            var s = new Similarity("offset " + offset, 1, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), new Vector3d(offset, 0.9 * offset, 100));
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(0, 0, -340), n: 32, r: 100, amp: 30);
            d.SlopeMargin = 8e-6;
            return d;
        }

        static readonly ConcurrentDictionary<double, Lazy<(TerrainSlopeDesign Design, bool Ok)>> runs = new ConcurrentDictionary<double, Lazy<(TerrainSlopeDesign, bool)>>();

        /// <summary> the one run per offset of this class (the two classes' tests read it) </summary>
        internal static (TerrainSlopeDesign Design, bool Ok) Run(double offset) =>
            runs.GetOrAdd(offset, o => new Lazy<(TerrainSlopeDesign, bool)>(() => { var d = Far(o); bool ok = d.Compute(); return (d, ok); })).Value;

        // Slow: 8 to 9 s alone (ten builds of the composite and a third attempt); before the fix the same inputs ended in CompositeFailed after 3 s (#1928)
        [Trait("Category", "Slow")]
        [Theory]
        [InlineData(5e9)]
        [InlineData(7e9)]
        public void FarFromTheOrigin_MinFeatureAQuarterOfTheCell_Succeeds(double offset)
        {
            var (d, ok) = Run(offset);
            Assert.True(ok, d.Status + " " + d.Message);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, d.Status);
            Assert.NotNull(d.Composite);
            Assert.True(d.Composite.CheckValidity(true, FailMode.ReturnOnly), "invalid composite");
            Assert.True(Invariance.AllFinite(d.Composite));
        }
    }
}

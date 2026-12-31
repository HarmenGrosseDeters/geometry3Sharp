using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A feature too small for the rounding on a large face (#4682): when it is contracted, the point on the face stays, not the corner of the feature. Before, the whole face
    /// was pulled to that corner: a tiny box on a unit box changed its volume by 1e11 times its own
    /// </summary>
    public class RoundingTinyFeatureTests
    {
        static DMesh3 Cube(Vector3d centre, double size) { return DegenerateFamilies.Box(centre - 0.5 * size * Vector3d.One, centre + 0.5 * size * Vector3d.One); }
        static DMesh3 Unit() { return Cube(0.5 * Vector3d.One, 1); }

        static ExactMeshBoolean Computed(DMesh3 a, DMesh3 b, Ops op, bool before = false)
        {
            MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = before;
            try {
                var x = new ExactMeshBoolean(a, b, op);
                Assert.True(x.Compute(), x.Error);
                return x;
            } finally { MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = false; }
        }

        static void Clean(ExactMeshBoolean x)
        {
            Assert.True(x.RoundingClean, x.Rounding.NotCleanReason);
            Assert.True(x.Result.IsClosed());
            Assert.Equal("", BooleanOracle.CleanReason(x.Result));
            Assert.True(x.Rounding.MaxDrift <= x.Rounding.MaxLength);
        }

        [Theory]
        [InlineData(2e-6, Ops.Union)]
        [InlineData(2e-6, Ops.Difference)]
        [InlineData(1e-6, Ops.Union)]
        [InlineData(1e-6, Ops.Difference)]
        [InlineData(1e-7, Ops.Union)]
        public void ATinyBoxOnAFace_LeavesTheFaceFlat(double size, Ops op)
        {
            DMesh3 box = Unit(), tiny = Cube(new Vector3d(0.5, 0.5, 1), size);
            ExactMeshBoolean x = Computed(box, tiny, op), before = Computed(box, tiny, op, true);
            Clean(x);
            Assert.True(Math.Abs(Invariance.Volume(x.Result) - 1) < 1e-14);
            Assert.Equal(1.0, x.Result.CachedBounds.Max.z);
            // (the check sees the fault)
            Assert.True(Math.Abs(Invariance.Volume(before.Result) - 1) > 1e-8);
        }

        /// <summary> ten times larger, but turned: its cut leaves thin triangles </summary>
        [Fact]
        public void ATurnedTool_LeavesTheFaceFlat()
        {
            DMesh3 tool = Cube(Vector3d.Zero, 2e-5);
            Matrix3d turn = Matrix3d.AxisAngleD(Vector3d.AxisZ, 11) * Matrix3d.AxisAngleD(Vector3d.AxisY, 161) * Matrix3d.AxisAngleD(Vector3d.AxisX, 24);
            foreach (int v in tool.VertexIndices())
                tool.SetVertex(v, turn * tool.GetVertex(v) + new Vector3d(0.24001, 0.41001, 0));
            ExactMeshBoolean x = Computed(Unit(), tool, Ops.Difference);
            Clean(x);
            Assert.True(Math.Abs(Invariance.Volume(x.Result) - 1) < 1e-13);
            Assert.True(Math.Abs(Invariance.Volume(Computed(Unit(), tool, Ops.Difference, true).Result) - 1) > 1e-8);
        }

        /// <summary> a tolerance of the caller raises the bound, not the size from which a face counts as large </summary>
        [Theory]
        [InlineData(1e-4)]
        [InlineData(1e-3)]
        public void WithAnAbsoluteTolerance_TheFaceStaysFlatToo(double tolerance)
        {
            var x = new ExactMeshBoolean(Unit(), Cube(new Vector3d(0.5, 0.5, 1), 1e-6), Ops.Union) { RoundingAbsoluteTolerance = tolerance };
            Assert.True(x.Compute(), x.Error);
            Clean(x);
            Assert.True(Math.Abs(Invariance.Volume(x.Result) - 1) < 1e-14);
        }

        /// <summary> in a chain the change of volume grew from step to step </summary>
        [Fact]
        public void AChain_DoesNotDrift()
        {
            double Drift(bool before)
            {
                DMesh3 m = Unit();
                double[] sizes = { 1e-6, 1.5e-6, 2e-6, 5e-7 };
                var random = new Random(5);
                for (int i = 0; i < 20; ++i) {
                    ExactMeshBoolean x = Computed(m, Cube(new Vector3d(0.2 + 0.6 * random.NextDouble(), 0.2 + 0.6 * random.NextDouble(), 1), sizes[i % 4]), Ops.Union, before);
                    Clean(x);
                    m = x.Result;
                }
                return Math.Abs(Invariance.Volume(m) - 1);
            }
            double now = Drift(false), then = Drift(true);
            Assert.True(then > 2e-7, $"{then}");
            Assert.True(now < then / 20, $"{now} {then}");
        }

        /// <summary> in every frame, bit for bit where only the scale by a power of two changes, and twice on one instance </summary>
        [Fact]
        public void InEveryFrame_AndTwiceOnOneInstance()
        {
            DMesh3 box = Unit(), tiny = Cube(new Vector3d(0.5, 0.5, 1), 2e-6), reference = Computed(box, tiny, Ops.Union).Result;
            foreach (Similarity frame in Similarity.All()) {
                ExactMeshBoolean x = Computed(Invariance.Transformed(box, frame), Invariance.Transformed(tiny, frame), Ops.Union);
                Clean(x);
                double volume = frame.Scale * frame.Scale * frame.Scale;
                // (at UTM coordinates the corners of the box itself are rounded)
                double exact = Invariance.Volume(Invariance.Transformed(box, frame));
                Assert.True(Math.Abs(Invariance.Volume(x.Result) - exact) < 1e-8 * volume, frame.Name);
                if (frame == Similarity.Pow2Small || frame == Similarity.Pow2Large)
                    Assert.Equal("", BooleanFuzzCheck.SameBits(reference, x.Result, frame.Scale));
            }
            var twice = new ExactMeshBoolean(box, tiny, Ops.Union);
            Assert.True(twice.Compute() && twice.Compute());
            Assert.Equal("", BooleanFuzzCheck.SameBits(reference, twice.Result, 1));
        }

        /// <summary> where the drag is small, and where no input corner is contracted, the result stays bit for bit </summary>
        [Theory]
        [InlineData(1e-10)]
        [InlineData(1e-2)]
        public void OtherResults_StayTheSame(double size)
        {
            DMesh3 box = Unit(), other = Cube(new Vector3d(0.5, 0.5, 1), size);
            Assert.Equal("", BooleanFuzzCheck.SameBits(Computed(box, other, Ops.Union, true).Result, Computed(box, other, Ops.Union).Result, 1));
        }

        // a made solid with four tiny turned boxes on its triangles (turned by whole-number quaternions: the same bits with every math library)
        static List<DMesh3> Strewn(string family, int seed)
        {
            DMesh3 solid = BooleanManySolidsCases.Make(family, seed, out _)[0];
            var solids = new List<DMesh3> { solid };
            var random = new Random(seed);
            double half = solid.CachedBounds.MaxDim / (1 << 20);
            for (int i = 0; i < 4; ++i) {
                Vector3d at = solid.GetTriCentroid(random.Next(solid.TriangleCount));
                double x = random.Next(-5, 6), y = random.Next(-5, 6), z = random.Next(-5, 6), w = random.Next(1, 6), n = x * x + y * y + z * z + w * w;
                DMesh3 box = Cube(Vector3d.Zero, 2 * half);
                foreach (int v in box.VertexIndices()) {
                    Vector3d p = box.GetVertex(v);
                    box.SetVertex(v, at + new Vector3d(
                        ((w * w + x * x - y * y - z * z) * p.x + 2 * (x * y - w * z) * p.y + 2 * (x * z + w * y) * p.z) / n,
                        (2 * (x * y + w * z) * p.x + (w * w - x * x + y * y - z * z) * p.y + 2 * (y * z - w * x) * p.z) / n,
                        (2 * (x * z - w * y) * p.x + 2 * (y * z + w * x) * p.y + (w * w - x * x - y * y + z * z) * p.z) / n));
                }
                solids.Add(box);
            }
            return solids;
        }

        static ExactMeshBoolean Computed(List<DMesh3> solids, Func<int[], bool> inside, bool before)
        {
            MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = before;
            try {
                var x = new ExactMeshBoolean(solids, inside);
                Assert.True(x.Compute(), x.Error);
                return x;
            } finally { MeshRoundingRepair.InputCornerAlwaysStaysOnThisThread = false; }
        }

        /// <summary> tiny boxes on the faces and edges of many shapes: every union and difference stays clean, and the volume is much nearer </summary>
        [Theory]
        [InlineData("near")]
        [InlineData("size")]
        [InlineData("touch")]
        [InlineData("pencil")]
        [InlineData("hollow")]
        public void ManyShapes_StayCleanAndGetNearer(string family)
        {
            double now = 0, then = 0;
            for (int seed = 0; seed < 12; ++seed) {
                List<DMesh3> solids = Strewn(family, seed);
                foreach (Func<int[], bool> inside in new Func<int[], bool>[] { w => w.Any(v => v > 0), w => w[0] > 0 && w.Skip(1).All(v => v <= 0) }) {
                    ExactMeshBoolean x = Computed(solids, inside, false), before = Computed(solids, inside, true);
                    if (before.RoundingClean)
                        Clean(x);
                    now += Math.Abs(x.Rounding.VolumeChange);
                    then += Math.Abs(before.Rounding.VolumeChange);
                }
            }
            Assert.True(now < 0.5 * then, $"{now} {then}");
        }

        /// <summary> the other direction is only tried first where it sweeps far less: always first, it leaves this one not clean </summary>
        [Fact]
        public void WhereBothDirectionsSweepMuch_TheInputCornerStays()
        {
            Clean(Computed(Strewn("hollow", 141), w => w.Count(v => v > 0) % 2 == 1, false));
        }
    }
}

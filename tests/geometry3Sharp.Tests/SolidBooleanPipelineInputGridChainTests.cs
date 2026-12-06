using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolidBooleanPipeline.InputGrid in a chain of Booleans in a rotated frame (#1805): each step snaps its first input, the
    /// result of the step before, again. Its new vertices (rounded exact intersection points) are off the grid, and the snap of
    /// each coordinate on its own folds thin triangles of faces that are not parallel to a coordinate plane. The run then
    /// uses its inputs as given. Without it the chain got contacts after 2 to 5 steps and BooleanFailed (RoundingNotClean) a
    /// few steps later, at every grid from 2^-10 to 2^-30.
    /// </summary>
    public class SolidBooleanPipelineInputGridChainTests
    {
        const ExactMeshBoolean.Operations U = ExactMeshBoolean.Operations.Union, D = ExactMeshBoolean.Operations.Difference;

        // x * 2^k for a normal power of two (Math.ScaleB is not in net48)
        internal static double ScaleB(double x, int k)
        {
            return x * BitConverter.Int64BitsToDouble((long)(k + 1023) << 52);
        }

        internal static Matrix3d Frame(double degrees) => Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);

        internal static DMesh3 Moved(DMesh3 m, Matrix3d r, Similarity s = null)
        {
            var c = new DMesh3(m);
            foreach (int v in c.VertexIndices()) {
                Vector3d p = r * c.GetVertex(v);
                c.SetVertex(v, s == null ? p : s.Apply(p));
            }
            return c;
        }

        // a plate with two ribs on its top face and through holes: the kind of the S2 chain of #1786 (shortened)
        internal static DMesh3 Plate() => ScenarioParts.Box(Vector3d.Zero, new Vector3d(100, 60, 8));

        internal static List<(string Name, ExactMeshBoolean.Operations Op, DMesh3 Tool)> Chain()
        {
            return new List<(string, ExactMeshBoolean.Operations, DMesh3)> {
                ("rib2", U, ScenarioParts.Box(new Vector3d(55, 2, 8), new Vector3d(59, 58, 16))),
                ("ribX", U, ScenarioParts.Box(new Vector3d(2, 28, 8), new Vector3d(98, 32, 14))),
                ("hole0", D, ScenarioParts.Cylinder(15, 9, -1, 9, 2.5, 20)),
                ("hole1", D, ScenarioParts.Cylinder(15, 23, -1, 9, 2.5, 20)),
                ("hole2", D, ScenarioParts.Cylinder(15, 37, -1, 9, 2.5, 20)),
                ("hole3", D, ScenarioParts.Cylinder(15, 51, -1, 9, 2.5, 20)),
            };
        }

        // the chain with InputGrid; each step's pipeline is passed to check
        internal static DMesh3 RunChain(Matrix3d r, double grid, Similarity s = null, Action<string, SolidBooleanPipeline> check = null, int steps = int.MaxValue)
        {
            DMesh3 a = Moved(Plate(), r, s);
            foreach (var (name, op, tool) in Chain().Take(steps)) {
                var p = new SolidBooleanPipeline(a, Moved(tool, r, s), op) { InputGrid = grid };
                Assert.True(p.Compute(), name + ": " + p.Status + " " + p.Error);
                ScenarioParts.AssertStep(name, p.Result);
                Assert.True(p.Report.Clean, name + ": " + p.Report.NotCleanReason);
                check?.Invoke(name, p);
                a = p.Result;
            }
            return a;
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (double angle in new[] { 10.0, 37, 123, 200 })
                foreach (int e in new[] { 13, 16 })
                    yield return new object[] { angle, e };
        }

        // failed on the old code: contacts from step 2 to 5 (SolidWithContacts), at 37 degrees and 2^-13 BooleanFailed at step 6
        [Theory]
        [MemberData(nameof(Cases))]
        public void RotatedChain_IsCleanAtEveryStep(double angle, int gridExponent)
        {
            RunChain(Frame(angle), ScaleB(1, -gridExponent));
        }

        // the snap is still used where it is harmless: in the frame of the axes every step equals the run without InputGrid on
        // inputs snapped by hand, bit for bit (the result of the step before is snapped too)
        [Fact]
        public void AxisAlignedChain_SnapsEveryInput_AsBefore()
        {
            double g = ScaleB(1, -13);
            DMesh3 a = Plate(), b = Plate();
            int movedResults = 0;
            // (with a slanted box and a slanted hole: their edges cut the axis-aligned faces off the grid, so the results are off it)
            var chain = Chain();
            var c = new Vector3d(40, 15, 8);
            chain.Add(("rbox", U, ScenarioParts.Rotated(ScenarioParts.Box(c - new Vector3d(3, 1.5, 2), c + new Vector3d(3, 1.5, 3)), c, new Vector3d(0.2, -0.3, 1), 33)));
            chain.Add(("rcyl", D, ScenarioParts.Rotated(ScenarioParts.Cylinder(70, 45, 4, 12, 1.8, 16), new Vector3d(70, 45, 8), new Vector3d(-0.3, 0.1, 1), 71)));
            chain.Add(("hole4", D, ScenarioParts.Cylinder(29, 9, -1, 9, 2.5, 20)));
            foreach (var (name, op, tool) in chain) {
                var p = new SolidBooleanPipeline(a, tool, op) { InputGrid = g };
                Assert.True(p.Compute(), name + ": " + p.Error);
                var q = new SolidBooleanPipeline(SolidBooleanPipeline.Snapped(b, g, out int moved), SolidBooleanPipeline.Snapped(tool, g, out _), op);
                Assert.True(q.Compute(), name + ": " + q.Error);
                movedResults += moved;
                Assert.Equal("", Invariance.Difference(q.Result, p.Result));
                Assert.True(p.Report.Clean, name + ": " + p.Report.NotCleanReason);
                a = p.Result; b = q.Result;
            }
            Assert.True(movedResults > 0, "the snap of the results moved no vertex: the test does not reach the fallback's condition");
        }

        // invariance: the rotated chain in every frame of Similarity.All() on top of the rotation, the grid scaled with a power-of-two
        // scale; clean in every frame, and the same result bit for bit (mapped back) for the 2^k scales
        [Theory]
        [MemberData(nameof(FrameNames))]
        public void RotatedChain_IsInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            Matrix3d r = Frame(37);
            double g = ScaleB(1, -13);
            int k = (int)Math.Round(Math.Log(s.Scale, 2));
            double grid = s.IsExact ? ScaleB(g, k) : g * s.Scale;
            grid = ScaleB(1, (int)Math.Round(Math.Log(grid, 2)));     // a power of two near the scaled grid
            // (which inputs are used unsnapped, per step: the same in the 2^k frames, as the result. In the other frames the snap rounds other
            // coordinates, so a step that folds in one can be snapped in the other (rotated, 1e3, 1e-3, utm: step ribX), #2216 review)
            var used = new List<string>();
            DMesh3 result = RunChain(r, grid, s, (name, p) => used.Add(name + ":" + string.Join(",", p.Report.InputsUsedUnsnapped)), 4);
            var usedReference = new List<string>();
            DMesh3 reference = RunChain(r, g, check: (name, p) => usedReference.Add(name + ":" + string.Join(",", p.Report.InputsUsedUnsnapped)), steps: 4);
            if (s.IsExact) {
                Assert.Equal(usedReference, used);
                Assert.Equal("", Invariance.Difference(reference, Invariance.MappedBack(result, s)));
            }
        }

        // determinism: parallel equals serial, and a repeated run gives the same result
        [Fact]
        public void RotatedChain_IsDeterministic()
        {
            Matrix3d r = Frame(37);
            double g = ScaleB(1, -13);
            DMesh3 first = RunChain(r, g, steps: 4);
            DMesh3 again = RunChain(r, g, steps: 4);
            DMesh3 serial = ScenarioParts.Serial(() => RunChain(r, g, steps: 4));
            Assert.Equal("", Invariance.Difference(first, again));
            Assert.Equal("", Invariance.Difference(first, serial));
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }
    }
}

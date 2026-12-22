// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Modes = gs.MeshMiteredOffset.OffsetModes;
using Status = gs.MeshMiteredOffset.OffsetStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> #2363: what lies nearer to the input than about the distance is left out of the arrangement of a mitered offset (DistanceCore, docs/design/MITERED_COVERED_CUT_LINES.md section 7a) </summary>
    public class DistanceCoreTests
    {
        static MeshMiteredOffset Offset(DMesh3 m, Modes mode, double d, double fraction, Action<MeshMiteredOffset> setup = null)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MinBoxOverlaps = 0, MinCrossings = 0, CoreFraction = fraction, CoreCellsPerPair = double.MaxValue };
            setup?.Invoke(op);
            op.Compute();
            return op;
        }

        const double Default = 0.992;

        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("pinTurned", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        [InlineData("boreTurned", Modes.Outward, 0.15)]
        [InlineData("bore", Modes.DoubleSided, 0.03)]
        public void Offset_SameMesh_FewerPieces(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            var booleans = new List<ExactMeshBoolean>();
            MeshMiteredOffset without = Offset(m, mode, d, 0, o => o.BooleanCreatedHook = booleans.Add), with = Offset(m, mode, d, Default, o => o.BooleanCreatedHook = booleans.Add);
            Assert.True(without.Status == Status.Success, without.Error);
            long[] pairs = booleans.Where(b => b.UsedCovers).Select(b => b.Counts["candidate_pairs"]).ToArray();
            Assert.True(pairs.Length == 2 && pairs[1] < pairs[0], string.Join(" ", pairs));
            Assert.True(with.Status == Status.Success, with.Error);
            Assert.True(with.CoreCulled > 0 && with.CoreFellBack == false);
            Assert.Equal(0, without.CoreCulled);
            Assert.Equal("", Invariance.Difference(without.Result, with.Result));
            Assert.True(with.BooleanPieces < without.BooleanPieces, $"{with.BooleanPieces} of {without.BooleanPieces} pieces");
        }

        // the cavity closes: its polyhedra reach across it, and nothing of them is in the result. The crossings are counted after the core took the faces, so few are left; that must not
        // send the boolean back to the path that cuts every line
        [Fact]
        public void Offset_ClosedCavity_WithTheUsualLimits_StaysOnTheFastPath()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply());
            DMesh3 cavity = new Sphere3Generator_NormalizedCube { Radius = 0.06, EdgeVertices = 4 }.Generate().MakeDMesh();
            cavity.ReverseOrientation();
            MeshEditor.Append(m, cavity);
            var op = new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = 0.12, MaxPieces = 2000 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCoveredLines);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.InRange(Invariance.Volume(op.Result), 1.24 * 1.24 * 1.24 * (1 - 1e-9), 1.24 * 1.24 * 1.24 * (1 + 1e-9));
        }

        // a core that reaches beyond the offset takes parts of its boundary, or all of it: the result is open or empty, and the boolean runs again without the core
        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("boreTurned", Modes.Outward, 0.15)]
        [InlineData("bore", Modes.DoubleSided, 0.03)]
        public void Offset_ACoreThatIsTooLarge_IsNoticed(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset without = Offset(m, mode, d, 0);
            int fellBack = 0;
            foreach (double fraction in new[] { 1.1, 1.3, 4 }) {
                MeshMiteredOffset with = Offset(m, mode, d, fraction);
                Assert.True(with.Status == Status.Success, fraction + ": " + with.Error);
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                fellBack += with.CoreFellBack ? 1 : 0;
            }
            Assert.True(fellBack >= 2, $"{fellBack}");
        }

        // one polyhedron after the other is taken away: the offset has a notch or a void there. With the core the outcome is the same, or a void that lies in the core is filled, and
        // then the result is the offset with every polyhedron
        [Theory]
        [InlineData("pin", Modes.Inward, 0.05, 6)]
        [InlineData("bore", Modes.Outward, 0.15, 20)]
        public void Offset_WithAPolyhedronMissing_TheSameOutcome_OrTheVoidIsFilled(string part, Modes mode, double d, int runs)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            DMesh3 complete = Offset(m, mode, d, 0).Result;
            int notches = 0, fellBack = 0;
            for (int k = 0; k < runs; ++k) {
                int skip = 7 * k;
                Action<MeshMiteredOffset> setup = op => op.PolyhedraHook = combined => {
                    var components = new MeshConnectedComponents(combined);
                    components.FindConnectedT();
                    int[][] parts = components.Components.Select(c => c.Indices).OrderBy(c => c.Min()).ToArray();
                    foreach (int t in parts[skip % parts.Length])
                        combined.RemoveTriangle(t, true, false);
                };
                MeshMiteredOffset without = Offset(m, mode, d, 0, setup), with = Offset(m, mode, d, Default, setup);
                fellBack += with.CoreFellBack ? 1 : 0;
                notches += without.Status == Status.Success ? 0 : 1;
                if (without.Status == Status.Success || with.Status != Status.Success) {
                    Assert.Equal(without.Status, with.Status);
                    if (with.Status == Status.Success)
                        Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                } else
                    CoveredCutLinesTests.AssertSameSolid(complete, with.Result, "missing " + skip);
            }
            Assert.True(notches > 0 && fellBack > 0, $"{notches} notches, {fellBack} times without the core");
        }

        // at its rim a sheet ends flat, so points beyond the rim are nearer than the distance and outside
        [Fact]
        public void Offset_OpenSheet_WithoutTheCore()
        {
            DMesh3 m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0.3), new Vector3d(0, 1, 0) })
                m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            var booleans = new List<ExactMeshBoolean>();
            MeshMiteredOffset op = Offset(m, Modes.DoubleSided, 0.1, Default, o => o.BooleanCreatedHook = booleans.Add);
            Assert.True(op.Status == Status.Success, op.Error);
            Assert.True(booleans.Count > 0 && booleans.All(b => b.UsedCore == false));
            Assert.True(op.UsedCoveredLines);
            Assert.True(op.CoreCulled == 0 && op.CoreFellBack == false);
        }

        [Theory]
        [InlineData("pinTurned", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        public void Offset_AnyLoopOrder_Repeated_Reused_BitIdentical(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset first = Offset(m, mode, d, Default);
            Assert.True(first.CoreCulled > 0);
            Action<MeshMiteredOffset> same = op => {
                Assert.Equal("", Invariance.Difference(first.Result, op.Result));
                Assert.Equal(first.BooleanPieces, op.BooleanPieces);
                Assert.Equal(first.CoreCulled, op.CoreCulled);
            };
            bool serial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 1, 2 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    same(Offset(m, mode, d, Default));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = serial;
            }
            same(Offset(m, mode, d, Default));
            // one instance: a core that is too large, none, and the usual one again
            foreach (double fraction in new[] { 1.3, 0, Default }) {
                first.CoreFraction = fraction;
                Assert.True(first.Compute(), first.Error);
            }
            same(Offset(m, mode, d, Default));
        }

        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        public void Offset_EveryFrame_AsWithoutTheCore_Pow2FramesBitForBit(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset reference = Offset(m, mode, d, Default);
            int exact = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(m, s);
                MeshMiteredOffset without = Offset(moved, mode, s.ApplyLength(d), 0), with = Offset(moved, mode, s.ApplyLength(d), Default);
                Assert.True(with.Status == Status.Success, s.Name + ": " + with.Error);
                Assert.True(with.CoreCulled > 0 && with.CoreFellBack == false, s.Name);
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero) {
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(with.Result, s)));
                    Assert.Equal(reference.BooleanPieces, with.BooleanPieces);
                    ++exact;
                }
            }
            Assert.Equal(2, exact);
        }

        // random boxes against the distances of points in them: inside only if every point is nearer, outside never where a cell with room around it is
        [Fact]
        public void Ask_AgreesWithTheDistancesOfPoints()
        {
            DMesh3 m = CoveredCutLinesTests.Part("boreTurned");
            const double reach = 0.13;
            Func<Vector3d, Vector3d, int> ask = DistanceCore.Create(m, reach, reach / 8, reach / 8, double.MaxValue);
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(5);
            Func<double> u = rnd.NextDouble;
            var count = new int[3];
            for (int i = 0; i < 4000; ++i) {
                var c = new Vector3d(2 * u() - 1, 2 * u() - 1, 2 * u() - 1);
                var h = 0.06 * new Vector3d(u(), u(), u());
                int state = ask(c - h, c + h);
                ++count[state + 1];
                double nearest = double.MaxValue, farthest = 0;
                for (int k = 0; k < 9; ++k) {
                    Vector3d p = k == 8 ? c : c + new Vector3d((k & 1) != 0 ? h.x : -h.x, (k & 2) != 0 ? h.y : -h.y, (k & 4) != 0 ? h.z : -h.z);
                    double dist = Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(p), p).DistanceSquared);
                    nearest = Math.Min(nearest, dist); farthest = Math.Max(farthest, dist);
                }
                if (state == 1) Assert.True(farthest < reach, $"{c} {h}: {farthest}");
                if (state == -1) Assert.True(nearest > reach - 2 * Math.Sqrt(3) * reach / 8, $"{c} {h}: {nearest}");
                if (farthest + h.Length < reach - 2 * Math.Sqrt(3) * reach / 8) Assert.Equal(1, state);
            }
            Assert.True(count.All(n => n > 200), string.Join(" ", count));
            Assert.Equal(-1, ask(new Vector3d(50, 0, 0), new Vector3d(51, 1, 1)));
        }

        // the questions must cost less than the pairs that they can save: larger cells for few pairs, none where they would be too large; and never more than the memory allows
        [Fact]
        public void Create_CellsPerPair()
        {
            DMesh3 m = CoveredCutLinesTests.Part("pin");
            double area = m.TriangleIndices().Sum(t => m.GetTriArea(t));
            foreach ((double most, double cells) in new[] { (2000, 2000), (1e9, DistanceCore.MaxSurfaceCells) }) {
                double cell = Math.Sqrt(area / cells);
                Assert.NotNull(DistanceCore.Create(m, 8 * cell, 0.1 * cell, 1.001 * cell, most));
                Assert.Null(DistanceCore.Create(m, 8 * cell, 0.1 * cell, 0.999 * cell, most));
            }
            Assert.Null(DistanceCore.Create(m, 1, 0.1, 0.3, 0));
        }

        // a cone with a large surface, a small distance and few pairs: without the core, bit for bit; fans of narrow triangles: all lines are cut, as without the core
        [Theory]
        [InlineData(true, Modes.Inward, 0.03)]
        [InlineData(false, Modes.Outward, 0.1)]
        public void Offset_WhereItDoesNotPay_NoCore(bool needle, Modes mode, double d)
        {
            DMesh3 m = needle ? CoveredCutLinesTests.Revolved(32, (0, 0), (1, 0), (0.01, 3), (0, 3)) : CoveredCutLinesTests.Revolved(40, (0, -0.4), (1.4, -0.4), (1.4, 0), (1, 0), (0.05, 2), (0, 2));
            var ops = new List<MeshMiteredOffset>();
            foreach (double fraction in new[] { 0, Default }) {
                ops.Add(new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d, CoreFraction = fraction, ConvexInsetEnabled = false });
                Assert.True(ops[ops.Count - 1].Compute(), ops[ops.Count - 1].Error);
            }
            Assert.Equal(needle, ops[1].UsedCoveredLines);
            Assert.Equal(0, ops[1].CoreCulled);
            Assert.Equal(ops[0].BooleanPieces, ops[1].BooleanPieces);
            Assert.Equal("", Invariance.Difference(ops[0].Result, ops[1].Result));
        }

        // one boolean, used again: a core that takes everything is given up each time, and stays set for the next call; without a mesh as output nothing could show a gap
        [Fact]
        public void Boolean_ACoreThatTakesEverything_GivenUpEachTime()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 0.5, 0.25), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh());
            Assert.True(new MergeCoincidentEdges(m).Apply());
            var plain = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m };
            Assert.True(plain.Compute(), plain.Error);
            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m, CoverCore = pairs => (min, max) => 1 };
            for (int run = 0; run < 2; ++run) {
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.CoreFellBack && op.UsedCore == false && op.CoreCulled == 0);
                Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
            }
            op.CoverCore = pairs => (min, max) => -1;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCore && op.CoreFellBack == false);
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
            op.CoverCore = null;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCore == false && op.CoreFellBack == false);
            op.CoverCore = pairs => (min, max) => 1;
            op.RetainClassification = op.SkipMeshOutput = true;
            Assert.True(op.Compute(), op.Error);
            Assert.False(op.UsedCore);
        }

        // a refusal by the rounding is no gap: no second run
        [Fact]
        public void Offset_RefusedByTheRounding_NotRepeated()
        {
            int runs = 0;
            MeshMiteredOffset op = Offset(CoveredCutLinesTests.Part("pinTurned"), Modes.Inward, 0.05, Default, o => o.BooleanCreatedHook = b => { b.FirstRepairMaxPassesForTests = 0; ++runs; });
            Assert.True(op.Status != Status.Success, op.Status.ToString());
            Assert.Contains("rounding", op.Error);
            Assert.True(op.CoreCulled > 0 && op.CoreFellBack == false && runs > 0);
        }
    }
}

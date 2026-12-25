using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.MeshRobustRepairResolvesTests;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The final measures of an Apply() take the solids, trees and the answer of the last volume check that exist instead of computing them again. Everything it gives has to be the same as without that,
    /// bit for bit (DisableApplyCacheOnThisThread switches it off), and nothing of it stays in memory after the Apply()
    /// </summary>
    public class MeshRobustRepairKeptTreesTests
    {
        static MeshRobustRepair Applied(DMesh3 input, Action<MeshRobustRepair> settings, bool kept)
        {
            bool before = MeshRobustRepair.DisableApplyCacheOnThisThread;
            MeshRobustRepair.DisableApplyCacheOnThisThread = kept == false;
            try {
                var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, MeasureResultVolumeIoU = true, MeasureLostArea = true, MarkLostSurface = true, MeasureAddedSurface = true, MeasureFilledSpace = true };
                settings?.Invoke(r);
                r.Apply();
                return r;
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = before;
            }
        }

        static MeshRobustRepair AssertTheSame(DMesh3 input, string name, Action<MeshRobustRepair> settings = null)
        {
            MeshRobustRepair r = Applied(input, settings, true), old = Applied(input, settings, false);
            Assert.Equal(name + "\n" + Report(old), name + "\n" + Report(r));
            Assert.Equal((0, false, false), (old.FinalTreesReused, old.FinalInputSolidReused, old.FinalVolumeIoUReused));
            Assert.False(r.HoldsTrees, name + ": a tree stays in memory");
            return r;
        }

        static DMesh3 Overlapping() => Joined(Box(Vector3d.Zero, 2, 4), Box(new Vector3d(1.5, 1.25, 1), 2, 4));

        static DMesh3 WithoutTriangles(DMesh3 m, int first, int count)
        {
            var open = new DMesh3(m);
            foreach (int t in m.TriangleIndices().Skip(first).Take(count).ToList())
                open.RemoveTriangle(t);
            return open;
        }

        [Fact]
        public void AnExactResult_IsMeasuredWithTheTreesOfItsVolumeCheck_InEveryFrame()
        {
            string first = null;
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepair r = AssertTheSame(Invariance.Transformed(Overlapping(), sim), sim.Name);
                Assert.Equal((MeshRobustRepair.ResultPaths.ExactResolve, ""), (r.ResultPath, MeshRobustRepair.NotCleanReason(r.Mesh)));
                Assert.True(r.FinalInputSolidReused && r.FinalVolumeIoUReused, sim.Name);
                Assert.Equal(3, r.FinalTreesReused);        // lost area, lost surface, filled space
                Assert.Equal(1, r.ReadCopiesMade);          // (there were five equal ones)
                Assert.True(r.ResultVolumeIoU > 0.99, sim.Name + " " + r.ResultVolumeIoU);
                if (sim.IsExact) {
                    string measures = string.Join(" ", new[] { r.ResultVolumeIoU, r.LostAreaShare, r.LostSurfaceShare, r.AddedSurfaceShare, r.FilledSpaceShare }.Select(BitConverter.DoubleToInt64Bits));
                    Assert.Equal(first = first ?? measures, measures);
                }
            }
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (string c in new[] { "grid", "wrap", "open", "sheet beside", "raw reference", "inside out", "two readings", "touching", "far parts", "clean", "clean part", "refused", "surface alone", "no volume checks", "strict",
                "wrap input", "repair lost surface", "keep exact", "resolve open", "hollow", "capped sheet" })
                yield return new object[] { c };
        }

        static (DMesh3, Action<MeshRobustRepair>) Case(string name)
        {
            switch (name) {
                case "grid": return (Overlapping(), r => r.ExactResolve = false);
                case "wrap": return (Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(1.5, 1.25, 1), 2)), r => { r.ExactResolve = false; r.SkipSolidifyForTests = true; r.WrapRelativeAlpha = 40; r.WrapRelativeOffset = 400; });
                case "open": return (WithoutTriangles(Overlapping(), 5, 9), null);
                case "sheet beside": return (Joined(Overlapping(), Sheet(4)), null);
                case "raw reference": return (Crossing(), r => r.RawInputReference = true);
                case "inside out": return (Reversed(Overlapping()), null);
                case "two readings": return (Soup(Crossing(), 5, 1e-3), null);
                case "touching": return (Joined(Box(Vector3d.Zero, 1), Box(new Vector3d(2, 2, 0), 1), Box(new Vector3d(0.5, 0.25, 0.75), 1)), null);
                case "far parts": return (Joined(Overlapping(), Box(new Vector3d(5000, 0, 0), 0.5), Box(new Vector3d(5000.25, 0.3, 0.2), 0.5)), null);
                case "clean": return (Box(Vector3d.Zero, 2), null);
                case "clean part": return (Joined(Overlapping(), Box(new Vector3d(20, 0, 0), 1)), null);
                case "refused": return (Sheet(0), r => { r.AlphaWrapFallback = false; r.SolidifyResolution = 16; });
                case "surface alone": return (WithoutTriangles(Box(Vector3d.Zero, 2, 4), 0, 32), null);
                case "no volume checks": return (Overlapping(), r => r.MinVolumeIoU = 0);
                case "strict": return (WithoutTriangles(Overlapping(), 5, 9), r => r.MinVolumeIoU = 0.9999);
                case "wrap input": return (WithoutTriangles(Overlapping(), 5, 9), r => { r.ExactResolve = false; r.WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures; });
                case "repair lost surface": return (Joined(Overlapping(), Box(new Vector3d(4.5, 0, 0), 0.1)), r => { r.ExactResolve = false; r.RepairLostSurface = true; });
                case "keep exact": return (WithoutTriangles(Overlapping(), 5, 9), r => r.KeepExactOnLoss = true);
                case "resolve open": return (WithoutTriangles(Overlapping(), 5, 9), r => r.ResolveOpenInputs = true);
                case "hollow": return (Joined(Box(Vector3d.Zero, 3, 4), Reversed(Box(Vector3d.Zero, 1.5)), Box(new Vector3d(3, 0.5, 0.25), 1)), null);
                case "capped sheet": return (RobustRepairCurvedSheetFrameTests.BoxWithCurvedSheet(), r => r.ResolveLostParts = true);
                default: throw new ArgumentException(name);
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void EveryPath_GivesTheSame(string name)
        {
            (DMesh3 input, Action<MeshRobustRepair> settings) = Case(name);
            MeshRobustRepair r = AssertTheSame(input, name, settings);
            if (name == "raw reference")        // (its volume checks compare with another solid than ResultVolumeIoU)
                Assert.False(r.FinalInputSolidReused || r.FinalVolumeIoUReused);
            if (name == "no volume checks")
                Assert.False(r.FinalVolumeIoUReused);
        }

        [Fact]
        public void AnInstance_ThatIsUsedAgain_MeasuresItsNewMesh()
        {
            MeshRobustRepair r = Applied(Overlapping(), null, true);
            foreach (DMesh3 next in new[] { Overlapping(), Joined(Box(Vector3d.Zero, 2, 4), Box(new Vector3d(1, 2.5, 0.5), 1, 3)) }) {
                r.Mesh = new DMesh3(next);
                r.Apply();
                Assert.Equal(Report(Applied(next, null, false)), Report(r));
                Assert.True(r.FinalVolumeIoUReused);
            }
        }

        /// <summary> a cancel at any time leaves no tree and no shared copy, and a later run is not touched by it </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACancel_LeavesNothing(bool twoReadings)
        {
            DMesh3 input = twoReadings ? Soup(Crossing(), 5, 1e-3) : Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(1.5, 1.25, 1), 2));
            Action<MeshRobustRepair> coarse = r => { r.SolidifyResolution = 12; r.AlphaWrapFallback = false; };
            string expected = Report(Applied(input, coarse, false));
            int asked = 0;
            Applied(input, r => { coarse(r); r.CancelF = () => { asked++; return false; }; }, true);
            for (int k = 1; k <= 6; ++k) {
                int at = asked * k / 7, n = 0;
                MeshRobustRepair r = Applied(input, x => { coarse(x); x.CancelF = () => ++n > at; }, true);
                Assert.False(r.HoldsTrees);
                Assert.True(r.Mesh.TriangleCount > 0 && r.Mesh.CheckValidity(eFailMode: FailMode.ReturnOnly));
                r.CancelF = () => false;
                r.Mesh = new DMesh3(input);
                r.Apply();
                Assert.Equal(expected, Report(r));
            }
        }

        [Fact]
        public void AResultThatIsChangedAfterItsCheck_IsMeasuredAgain()
        {
            // (a body that the exact result does not have: the solid changes, the answer of the check before is not its answer)
            Action<MeshRobustRepair> settings = r => r.AfterApplyCoreTestHook = m => MeshEditor.Append(m, Box(new Vector3d(9, 0, 0), 1.5));
            MeshRobustRepair kept = AssertTheSame(Overlapping(), "changed", settings);
            Assert.True(kept.FinalInputSolidReused);
            Assert.False(kept.FinalVolumeIoUReused);
            Assert.True(kept.ResultVolumeIoU < 0.9);
        }

        /// <summary> without ResultVolumeIoU nothing builds the solid of the changed result before the measures ask for its tree </summary>
        [Fact]
        public void AResultThatIsChanged_IsNotMeasuredWithItsOldTree()
        {
            Action<MeshRobustRepair> settings = r => {
                r.MeasureResultVolumeIoU = false;
                r.AfterApplyCoreTestHook = m => MeshEditor.Append(m, Box(new Vector3d(9, 0, 0), 1.5));
            };
            AssertTheSame(Overlapping(), "changed", settings);
        }

        /// <summary> the answer of a volume check counts only for the same solid and the same question </summary>
        [Fact]
        public void AnAnswer_IsNotThatOfAnotherQuestion()
        {
            var solid = MeshRepairMetrics.SolidReference.Unoriented(Box(Vector3d.Zero, 1));
            var answer = new MeshRepairMetrics.VolumeAnswer(solid, 0.99, true, 8, 0.5);
            Assert.True(answer.Answers(solid, 0.99, true, 8));
            Assert.False(answer.Answers(MeshRepairMetrics.SolidReference.Unoriented(Box(Vector3d.Zero, 1)), 0.99, true, 8));
            Assert.False(answer.Answers(solid, 0.98, true, 8));
            Assert.False(answer.Answers(solid, 0.99, false, 8));
            Assert.False(answer.Answers(solid, 0.99, true, 9));
        }

        static DMesh3 Damaged(int seed)
        {
            var q = new Random(seed);
            var m = new DMesh3();
            for (int k = 1 + q.Next(3); k > 0; --k) {
                DMesh3 b = Box(new Vector3d(3 * q.NextDouble(), 3 * q.NextDouble(), 3 * q.NextDouble()), 0.4 + 1.2 * q.NextDouble(), 1 + q.Next(2));
                MeshEditor.Append(m, q.Next(4) == 0 ? Reversed(b) : b);
            }
            if (q.Next(4) == 0) MeshEditor.Append(m, Sheet(3 * q.NextDouble()));
            if (q.Next(2) == 0)
                foreach (int t in m.TriangleIndices().ToArray())
                    if (q.Next(8) == 0) m.ReverseTriOrientation(t);
            if (q.Next(3) == 0)
                foreach (int t in m.TriangleIndices().ToArray())
                    if (q.Next(15) == 0) m.RemoveTriangle(t);
            return q.Next(4) == 0 ? Soup(m, q.Next(6), q.Next(2) == 0 ? 1e-11 : 1e-3) : m;
        }

        /// <summary>
        /// Random damaged models, with what an Apply() keeps between its stages and with nothing kept: every output is the same. The two readings of the input as given (RawInputReference,
        /// AcceptInputAsGiven) differed where triangles disagree in orientation: with nothing kept they were read as #3132 reads them
        /// </summary>
        [Fact]
        public void RandomDamagedModels_GiveTheSame()
        {
            var paths = new HashSet<MeshRobustRepair.ResultPaths>();
            // (the even ones with RawInputReference: each of these six differed)
            foreach (int seed in new[] { 1, 3, 5, 7, 9, 11, 20, 58, 60, 66, 68, 84 }) {
                MeshRobustRepair r = AssertTheSame(Damaged(seed), "seed " + seed, x => { x.SolidifyResolution = 8; x.AlphaWrapFallback = false; x.RawInputReference = seed % 2 == 0; });
                paths.Add(r.ResultPath);
            }
            Assert.True(paths.Count >= 2, string.Join(", ", paths));
        }

        /// <summary> the reading drops doubled triangles and refuses the box, the input as given accepts it, although the triangles of a small part disagree in orientation </summary>
        [Fact]
        public void AResultAcceptedAsGiven_WithTrianglesThatDisagree_IsTheSame()
        {
            DMesh3 part = Box(new Vector3d(3, 0, 0), 0.05);
            part.ReverseTriOrientation(5);
            foreach (Similarity sim in Similarity.All().Where(f => f.IsExact)) {
                MeshRobustRepair r = AssertTheSame(Invariance.Transformed(Joined(MeshRobustRepairAcceptInputAsGivenTests.OpenBoxWithDoubledTriangles(), part), sim), sim.Name);
                Assert.True(r.AcceptedAsGiven, sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            }
        }
    }
}

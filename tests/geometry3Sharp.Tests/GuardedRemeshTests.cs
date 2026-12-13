using System;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> GuardedRemesh (#2664, option C): the self-intersection guard only for results that have a crossing. </summary>
    public class GuardedRemeshTests
    {
        // the g3cli settings of RemesherSafePresetTests.Setup (smoothing 0.5, projection onto the input, creases 30), 20 passes, serial
        static Func<DMesh3, Remesher> Make(DMesh3 input, double edge) => m => {
            var r = new Remesher(m) { MinTriangleQuality = 0.2 };
            RemesherSafePresetTests.Setup(r, input, edge, false, false);
            return r;
        };
        static readonly Action<Remesher> Passes = r => RemesherSafePresetTests.Run(r, false);

        static DMesh3 Plain(DMesh3 input, double edge, bool guard)
        {
            var m = new DMesh3(input);
            Remesher r = Make(input, edge)(m);
            r.PreventSelfIntersections = guard;
            Passes(r);
            return m;
        }

        static DMesh3 FoldedTube() => RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void CrossingResult_IsRemeshedAgainWithTheGuard_BitIdenticalToTheGuardedRemesher()
        {
            DMesh3 input = FoldedTube();
            Assert.True(MeshRepairMetrics.SelfIntersections(Plain(input, 0.8, false)) > 0, "without the guard the walls fold through each other");
            var m = new DMesh3(input);
            var st = GuardedRemesh.Run(m, Make(input, 0.8), Passes, 0);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, st);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, true), m));
        }

        [Fact]
        public void CleanResult_IsTheUnguardedOne_NoRerun()
        {
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)), EdgeVertices = 12 };
            gen.Generate();
            DMesh3 input = gen.MakeDMesh();
            DMesh3 plain = Plain(input, 0.16, false);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(plain));
            var m = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.Unguarded, GuardedRemesh.Run(m, Make(input, 0.16), Passes));
            Assert.Equal("", Invariance.Difference(plain, m));
        }

        [Fact]
        public void LargeResult_KeepsTheUnguardedResult_AndSaysSo()
        {
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            int n = plain.TriangleCount;
            Assert.True(MeshRepairMetrics.SelfIntersections(plain) > 0);
            var m = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.TooLargeForRerun, GuardedRemesh.Run(m, Make(input, 0.8), Passes, n - 1));
            Assert.Equal("", Invariance.Difference(plain, m));
            // the limit is on the result size: at exactly n triangles the rerun is made
            var m2 = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(m2, Make(input, 0.8), Passes, n));
        }

        [Fact]
        public void IntersectingInput_IsReported_NoRerun()
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            var shifted = new DMesh3(input);
            MeshTransforms.Translate(shifted, new Vector3d(0.3, 0, 0.4));
            new MeshEditor(input).AppendMesh(shifted);
            Assert.True(MeshRepairMetrics.SelfIntersections(input) > 0);
            var m = new DMesh3(input);
            var st = GuardedRemesh.Run(m, Make(input, 0.8), Passes, 0);
            Assert.Equal(GuardedRemeshStatus.InputIntersecting, st);
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, false), m));
        }

        [Fact]
        public void Invariance_OverSimilarities()
        {
            DMesh3 input = FoldedTube();
            Func<DMesh3, double, (DMesh3, GuardedRemeshStatus)> run = (inp, e) => {
                var m = new DMesh3(inp);
                var st = GuardedRemesh.Run(m, Make(inp, e), Passes, 0);
                return (m, st);
            };
            var (m0, st0) = run(input, 0.8);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, st0);
            foreach (Similarity s in Similarity.All()) {
                var (m, st) = run(Invariance.Transformed(input, s), s.ApplyLength(0.8));
                if (s.IsExact) {
                    Assert.Equal(st0, st);
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                }
                Assert.True(Invariance.AllFinite(m), s.Name);
            }
        }

        [Fact]
        public void ArgumentsAreChecked_AndRunIsRepeatable()
        {
            DMesh3 input = FoldedTube();
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(null, Make(input, 0.8), Passes));
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(input, null, Passes));
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(input, Make(input, 0.8), null));
            var a = new DMesh3(input); var b = new DMesh3(input);
            GuardedRemesh.Run(a, Make(input, 0.8), Passes, 0);
            GuardedRemesh.Run(b, Make(input, 0.8), Passes, 0);
            Assert.Equal("", Invariance.Difference(a, b));
        }
    }
}

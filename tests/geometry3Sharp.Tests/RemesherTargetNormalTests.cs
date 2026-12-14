using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.PreventTargetNormalFlips (#2404): folds at the rim of a thin rounded cylinder. </summary>
    public class RemesherTargetNormalTests
    {
        static int MaxInverted(double edge, bool flag, int passes, bool parallel = false)
        {
            DMesh3 input = RemesherIssueCasesTests.RoundedCylinder(0.1, 10, 16);
            DMesh3 m = new DMesh3(input);
            Remesher r = RemesherIssueCasesTests.Remesher(m, input, edge, minQuality: 0.2, targetNormal: flag);
            r.EnableParallelSmooth = parallel;
            int max = 0;
            for (int k = 1; k <= passes; ++k) {
                r.BasicRemeshPass();
                max = Math.Max(max, RemesherIssueCasesTests.InvertedTriangles(m, input));
            }
            return max;
        }

        // measured (inverted triangles, peak over 30 passes): without 25 / 65 / 221 at edge 0.1 / 0.05 / 0.04, with 2 / 2 / 2
        [Theory]
        [InlineData(0.1, 25)]
        [InlineData(0.05, 65)]
        [InlineData(0.04, 221)]
        public void ThinRoundedCylinder_FewerFoldsWithTheCheck(double edge, int without)
        {
            Assert.Equal(without, MaxInverted(edge, false, 30));
            Assert.InRange(MaxInverted(edge, true, 30), 0, 3);
        }

        [Fact]
        public void Check_IsOffByDefault()
        {
            Assert.False(new Remesher(new DMesh3()).PreventTargetNormalFlips);
        }

        [Fact]
        public void Result_IsTheSame_SerialAndParallel_AndOverSimilarities()
        {
            DMesh3 input = RemesherIssueCasesTests.RoundedCylinder(0.1, 10, 16);
            Func<DMesh3, double, bool, DMesh3> run = (inp, e, par) => {
                DMesh3 m = new DMesh3(inp);
                Remesher r = RemesherIssueCasesTests.Remesher(m, inp, e, minQuality: 0.2, targetNormal: true);
                r.EnableParallelSmooth = par;
                for (int k = 0; k < 14; ++k) r.BasicRemeshPass();
                return m;
            };
            DMesh3 m0 = run(input, 0.1, false);
            Assert.Equal("", Invariance.Difference(m0, run(input, 0.1, false)));
            Assert.Equal("", Invariance.Difference(m0, run(input, 0.1, true)));
            foreach (Similarity s in Similarity.All())
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(run(Invariance.Transformed(input, s), s.ApplyLength(0.1), false), s)));
        }
    }
}

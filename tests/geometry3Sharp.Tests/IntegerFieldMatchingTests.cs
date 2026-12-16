using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>S1 of the global rounding spike (#2535): matching and cone indices of a cross field. Spike tests.</summary>
    public class IntegerFieldMatchingTests
    {
        readonly ITestOutputHelper o;
        public IntegerFieldMatchingTests(ITestOutputHelper output) { o = output; }

        static int Chi(DMesh3 m) => m.VertexCount - m.EdgeCount + m.TriangleCount;

        public static IEnumerable<object[]> Shapes()
        {
            yield return new object[] { "sphere" };
            yield return new object[] { "box" };
            yield return new object[] { "torus" };
            yield return new object[] { "boxWithHole" };
        }

        static DMesh3 Shape(string n)
        {
            switch (n) {
                case "sphere": return new Sphere3Generator_NormalizedCube() { EdgeVertices = 12 }.Generate().MakeDMesh();
                case "box": return new TrivialBox3Generator().Generate().MakeDMesh();
                case "torus": return CrossFieldShapes.TorusMesh();
                default: return CrossFieldShapes.BoxWithHole();
            }
        }

        [Theory, MemberData(nameof(Shapes))]
        public void IndexSum_IsFourChi(string name)
        {
            DMesh3 m = Shape(name);
            Assert.True(m.IsClosed());
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var im = new IntegerFieldMatching(m);
            Assert.True(im.Compute(cf));
            // Gauss-Bonnet: the exact (unrounded) indices sum to 4 chi to rounding error, whatever the field
            double sq = 0; foreach (int v in m.VertexIndices()) sq += im.IndexReal[v];
            Assert.Equal(4.0 * Chi(m), sq, 6);
            // every matching residual is within a quarter of a quarter turn
            foreach (int e in m.EdgeIndices()) Assert.True(Math.Abs(im.Residual[e]) <= Math.PI / 4 + 1e-12);
            o.WriteLine(name + ": chi " + Chi(m) + " sum of exact indices " + sq.ToString("F6") + ", rounded sum " + im.IndexSum + ", cones " + im.Cones + ", max index residual " + im.MaxIndexResidual.ToString("F3") + ", CrossField singular faces " + cf.SingularFaces.Count + " (4 IndexSum " + 4 * cf.IndexSum + ")");
        }

        [Theory, MemberData(nameof(Shapes))]
        public void ConeVertices_AreTheFieldsSingularFaces_AndTheClassesSumToFourChiMod4(string name)
        {
            DMesh3 m = Shape(name);
            var cf = new CrossField(m); Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var im = new IntegerFieldMatching(m); Assert.True(im.Compute(cf));
            // one cone vertex per singular face of the field (on these four shapes), at residual below 1/16
            Assert.Equal(cf.SingularFaces.Count, im.Cones);
            Assert.Equal(0, im.OverResidual);
            // the index of a vertex is known mod 4 only (the unfolded turn wraps); the lifted sum agrees with 4 chi mod 4
            Assert.Equal(0, (((im.IndexSum - 4 * Chi(m)) % 4) + 4) % 4);
        }

        [Theory, MemberData(nameof(Shapes))]
        public void PairCones_CancelsOppositeConesAndChangesNothingElse(string name)
        {
            DMesh3 m = Shape(name);
            var cf = new CrossField(m); Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var im = new IntegerFieldMatching(m); Assert.True(im.Compute(cf));
            int plus = 0, minus = 0; foreach (int v in m.VertexIndices()) { if (im.Index[v] == 1) ++plus; else if (im.Index[v] == -1) ++minus; }
            double[] before = (double[])im.IndexReal.Clone(); int[] cls = (int[])im.Index.Clone(); int cones0 = im.Cones;
            double diag = m.GetBounds().DiagonalLength;
            int pairs = im.PairCones(10 * diag);       // every +1 / -1 pair that can be matched
            o.WriteLine(name + ": +1 cones " + plus + ", -1 cones " + minus + ", pairs " + pairs + ", cones " + cones0 + " -> " + im.Cones);
            Assert.Equal(Math.Min(plus, minus), pairs);
            Assert.Equal(cones0 - 2 * pairs, im.Cones);
            int changed = 0;
            foreach (int v in m.VertexIndices()) if (Math.Abs(im.IndexReal[v] - before[v]) > 1e-9) { ++changed; Assert.True(Math.Abs(cls[v]) == 1, "a vertex that was not a unit cone changed"); }
            Assert.Equal(2 * pairs, changed);
            foreach (int e in m.EdgeIndices()) Assert.Equal(((im.PLift[e] % 4) + 4) % 4, im.Match[e]);
        }

        [Theory, MemberData(nameof(Shapes))]
        public void SeamlessMap_RealSolve_Reports(string name)
        {
            DMesh3 m = Shape(name);
            var cf = new CrossField(m); Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var im = new IntegerFieldMatching(m); Assert.True(im.Compute(cf));
            double sumEdge = 0; foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); sumEdge += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
            double h = 2 * sumEdge / m.EdgeCount;
            im.PairCones(1.0 * h);
            var sm = new SeamlessMapSolve(im, h);
            bool ok = sm.Compute();
            o.WriteLine(name + ": ok " + ok + " " + sm.Failure + " cones " + im.Cones + " seam edges " + sm.SeamEdgeCount + " classes " + sm.Classes + " flipped faces " + sm.FlippedFaces + "/" + m.TriangleCount + " flipped area " + sm.FlippedAreaShare.ToString("P3") + " max seam residual " + sm.MaxSeamResidual.ToString("E1"));
            Assert.True(ok);
            bool rok = sm.Round();
            o.WriteLine(name + ": rounded ok " + rok + " batches " + sm.RoundBatches + " max shift " + sm.MaxRoundShift.ToString("F2") + " flipped faces " + sm.RoundedFlippedFaces + " area " + sm.RoundedFlippedAreaShare.ToString("P3"));
            Assert.True(rok);
            var st = SeamlessMapSolve.RoundWithStiffening(im, h);
            Assert.True(st != null && st.Rounded);
            o.WriteLine(name + ": stiffened rounds " + st.StiffeningRounds + " flipped faces " + st.RoundedFlippedFaces + " area " + st.RoundedFlippedAreaShare.ToString("P3"));
            Assert.True(st.RoundedFlippedAreaShare <= sm.RoundedFlippedAreaShare + 1e-12, "stiffening keeps the best run, never worse than the first");
        }

        [Fact]
        public void SeamlessMap_Sphere_IsFoldFree_AndTheOtherRotationSenseFolds()
        {
            DMesh3 m = Shape("sphere");
            var cf = new CrossField(m); Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var im = new IntegerFieldMatching(m); Assert.True(im.Compute(cf));
            double sumEdge = 0; foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); sumEdge += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
            double h = 2 * sumEdge / m.EdgeCount;
            var good = new SeamlessMapSolve(im, h); Assert.True(good.Compute());
            Assert.Equal(0, good.FlippedFaces);
            var bad = new SeamlessMapSolve(im, h) { RotationSenseForTest = -1 }; Assert.True(bad.Compute());
            o.WriteLine("mutant: flipped faces " + bad.FlippedFaces + " area " + bad.FlippedAreaShare.ToString("P2") + " energy-free seam residual " + bad.MaxSeamResidual.ToString("E1"));
            Assert.True(bad.FlippedAreaShare > 0.01, "the mutant must fold at least 1 % of the area, got " + bad.FlippedAreaShare);
        }
    }
}

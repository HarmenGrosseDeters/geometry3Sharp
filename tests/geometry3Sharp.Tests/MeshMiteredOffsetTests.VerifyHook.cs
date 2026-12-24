using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // the diagnostic hook of the result distance verification (#2363 refusal diagnosis): it sees the boolean's result before the 0.9 d check can refuse it
    public class MeshMiteredOffsetTests_VerifyHook
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.5, 0.25)) }.Generate().MakeDMesh();

        [Fact]
        public void Hook_SeesTheResultBeforeVerification_AndDoesNotChangeIt()
        {
            double d = 0.05;
            var seen = new List<(int resTris, int inTris, double dWork)>();
            var hooked = new MeshMiteredOffset { Mesh = Box(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
            MiteredOffsetHooks.SetVerifyHook(hooked, (r, inp, dw) => seen.Add((r.TriangleCount, inp.TriangleCount, dw)));
            Assert.True(hooked.Compute());
            var plain = new MeshMiteredOffset { Mesh = Box(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
            Assert.True(plain.Compute());

            Assert.Single(seen);
            Assert.Equal(12, seen[0].inTris);
            Assert.True(seen[0].resTris > 0);
            double ratio = System.Math.Log(seen[0].dWork / d, 2.0);      // (the work frame is the input scaled by a power of two)
            Assert.True(seen[0].dWork > 0 && System.Math.Abs(ratio - System.Math.Round(ratio)) < 1e-9, "dWork = " + seen[0].dWork);
            Assert.Equal("", Invariance.Difference(plain.Result, hooked.Result));
        }

        // The library's check allows 5 % more than sqrt(3) MiterLimit d; a result that only a tapered wedge makes possible has to keep 2 % (as the oracle). No corner comes near these bounds by
        // itself any more, so the hook moves the farthest vertex of the result out to the factor
        [Theory]
        [InlineData(true, 1.01, true)]
        [InlineData(true, 1.03, false)]
        [InlineData(false, 1.03, true)]
        [InlineData(false, 1.06, false)]
        public void DistanceBound_IsNarrowerWithATaperedWedge(bool taper, double factor, bool accepted)
        {
            DMesh3 m = taper ? MeshMiteredOffsetRisingClipPlaneTests.WithOverlappingBoxes(MeshMiteredOffsetRisingClipPlaneTests.BoxWithBoss(0.25, 1.0, 0)) : MeshMiteredOffsetRisingClipPlaneTests.BossWithoutATaper();
            const double limit = 1.2;
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.1, MiterLimit = limit };
            int calls = 0;
            MiteredOffsetHooks.SetVerifyHook(op, (result, input, d) => {
                calls++;
                var tree = new DMeshAABBTree3(input, true);
                int far = -1;
                double max = 0;
                foreach (int v in result.VertexIndices()) {
                    tree.FindNearestTriangleByClosestPoint(result.GetVertex(v), out double dist);
                    if (dist > max) { max = dist; far = v; }
                }
                Vector3d p = result.GetVertex(far);
                int tid = tree.FindNearestTriangle(p);
                Vector3d q = MeshQueries.TriangleDistance(input, tid, p).TriangleClosest;
                Vector3d moved = q + (p - q) / max * (factor * System.Math.Sqrt(3.0) * limit * d);
                tree.FindNearestTriangleByClosestPoint(moved, out double at);
                Assert.Equal(factor, at / (System.Math.Sqrt(3.0) * limit * d), 1e-3);
                result.SetVertex(far, moved);
            });
            op.Compute();
            Assert.True(calls > 0);
            Assert.True(accepted == !op.Error.Contains("exceeds mitered offset bound"), op.Status + " " + op.Error);
        }
    }
}

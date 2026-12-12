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
    }
}

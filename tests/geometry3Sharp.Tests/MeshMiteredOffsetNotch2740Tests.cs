using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2740: the result distance check accepted a notch down to 0.90 d; it refuses below 0.95 d, the move that rounding is allowed
    public class MeshMiteredOffsetNotch2740Tests
    {
        static DMesh3 Box(double h) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(h, h, h)) }.Generate().MakeDMesh();

        [Theory]
        [InlineData(0.998, true)]
        [InlineData(0.97, true)]
        [InlineData(0.951, true)]
        [InlineData(0.949, false)]
        [InlineData(0.93, false)]
        public void NotchBelow095_IsRefused(double factor, bool accepted)
        {
            const double d = 0.1;
            foreach (string name in new[] { "identity", "2^20", "2^-20" }) {
                double s = name == "identity" ? 1 : name == "2^20" ? 1048576 : 1.0 / 1048576;
                DMesh3 input = Box(s), res = Box((1.0 + d) * s);
                // one corner pulled towards a face, so that it lies at factor * d from the input
                int corner = 0;
                foreach (int vid in res.VertexIndices()) {
                    Vector3d v = res.GetVertex(vid);
                    if (v.x > 0 && v.y > 0 && v.z > 0) corner = vid;
                }
                res.SetVertex(corner, new Vector3d((1.0 + factor * d) * s, s, s));
                bool ok = MeshMiteredOffset.verify_result_distances_core(res, input, null, d * s, MeshMiteredOffset.OffsetModes.Outward, 4.0,
                    CancellationToken.None, out MeshMiteredOffset.OffsetStatus status, out string message);
                Assert.Equal(accepted, ok);
                Assert.Equal(accepted ? MeshMiteredOffset.OffsetStatus.Success : MeshMiteredOffset.OffsetStatus.Failed, status);
                if (!accepted)
                    Assert.Contains("below offset distance bound (0.95*d)", message);
            }
        }

        // the refusal of Compute() names the other offset
        [Fact]
        public void Refusal_NamesMeshOffset()
        {
            var op = new MeshMiteredOffset { Mesh = Box(1.0), Distance = 0.1, MaxPieces = 1 };
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, op.Status);
            Assert.EndsWith(MeshMiteredOffset.RoundedOffsetAdvice, op.Error);
            // (MeshOffset refuses open sheets: no advice for DoubleSided)
            op.Mode = MeshMiteredOffset.OffsetModes.DoubleSided;
            Assert.False(op.Compute());
            Assert.DoesNotContain("MeshOffset", op.Error);
            // nor for invalid input: MeshOffset would not help
            op = new MeshMiteredOffset { Mesh = new DMesh3(), Distance = 0.1 };
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InvalidInput, op.Status);
            Assert.DoesNotContain("MeshOffset", op.Error);
        }
    }
}

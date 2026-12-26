using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR8.OpenContract
{
    // Open contract, not a confirmed fault: UVPacker.Padding says a gap that does not fit "is lowered until they do", and it is.
    // What is left to the charts is not promised. The threshold 0.05 is a proposal.
    public class UVPackingR8Tests
    {
        // 500 separate unit squares
        static DMesh3 squares(out Vector2d[] uv)
        {
            var m = new DMesh3();
            var list = new System.Collections.Generic.List<Vector2d>();
            for (int i = 0; i < 500; ++i) {
                int b = m.VertexCount;
                foreach (var q in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }) {
                    m.AppendVertex(new Vector3d(q.x + 3 * i, q.y, 0));
                    list.Add(q);
                }
                m.AppendTriangle(b, b + 1, b + 2);
                m.AppendTriangle(b, b + 2, b + 3);
            }
            uv = list.ToArray();
            return m;
        }

        [Fact]
        public void UVPacker_PaddingThatCannotBeMet_ChartsKeepArea()
        {
            DMesh3 m = squares(out Vector2d[] uv);
            var packer = new UVPacker(m) { UV = uv, Padding = 0.05 };
            ParameterizationResult r = packer.Compute();
            Assert.True(!r.Succeeded || packer.Coverage > 0.05, r.Status + " with coverage " + packer.Coverage);
        }

        [Fact]
        public void UVAtlasGenerator_PaddingThatCannotBeMet_ChartsKeepArea()
        {
            var atlas = new UVAtlasGenerator(squares(out _)) { Padding = 0.05 };
            bool ok = atlas.Compute();
            Assert.True(!ok || atlas.Coverage > 0.05, atlas.Status + " with coverage " + atlas.Coverage);
        }
    }
}

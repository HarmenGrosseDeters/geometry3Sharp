using System.Linq;
using g3;

namespace g3.Examples
{
    /// <summary>Skin weights for given bones (MeshSkinWeights), and the mesh moved by those bones.</summary>
    public static class SkinWeightsExample
    {
        /// <summary>
        /// A bar of length 10 along x with two bones that meet in its middle: the second one bends by 90 degrees about z. Returns the bent bar
        /// and, per vertex id, how much it follows the second bone.
        /// </summary>
        public static DMesh3 BendBar(out double[] followsSecond)
        {
            DMesh3 bar = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5, 0.5, 0.5)), EdgeVertices = 21, NoSharedVertices = false
            }.Generate().MakeDMesh();

            var skin = new MeshSkinWeights(bar, new[] {
                new Segment3d(new Vector3d(-4.8, 0, 0), Vector3d.Zero),
                new Segment3d(Vector3d.Zero, new Vector3d(4.8, 0, 0)),
            }) {
                ClosedMesh = bar, // closed and without inner walls: no solid needs to be made of it
            };
            followsSecond = new double[bar.MaxVertexID];
            if (!skin.Compute())
                return null; // skin.ResultStatus tells why

            const int n = MeshSkinWeights.BonesPerVertex;
            foreach (int v in bar.VertexIndices())
                followsSecond[v] = Enumerable.Range(v * n, n).Where(k => skin.BoneIndex[k] == 1).Sum(k => skin.Weight[k]);

            // a bone turns about its joint J: x -> R (x - J) + J, so its translation is J - R J; here J is the origin
            var turn = Quaterniond.AxisAngleD(Vector3d.AxisZ, 90);
            Vector3d joint = Vector3d.Zero;
            return skin.Deform(new[] { Quaterniond.Identity, turn }, new[] { Vector3d.Zero, joint - turn * joint });
        }
    }
}

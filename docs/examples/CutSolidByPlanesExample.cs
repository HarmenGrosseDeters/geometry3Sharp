using System;
using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Cut a closed solid with several planes at once into closed pieces that fit without a gap: two neighbours have the same triangles, reversed, on their
    /// common face, so an exact union of the pieces is the solid again. Cutting the pieces of one cut again with the next plane does not promise that
    /// for oblique planes, because each cut rounds its new corners. The input is not changed.
    /// </summary>
    public static class CutSolidByPlanesExample
    {
        /// <summary>
        /// pieceOf gets, for a part of the solid, on which side of each plane it is (true: the side the normal points to) and returns the number of its piece,
        /// from 1 (0: leave it out). The normals may have any length; an origin more than about 1e9 sizes of the solid away is refused. Parts with the same number are one piece. null: every plane cuts the whole solid
        /// </summary>
        public static List<DMesh3> Run(DMesh3 solid, IReadOnlyList<Vector3d> origins, IReadOnlyList<Vector3d> normals, Func<bool[], int> pieceOf = null)
        {
            if (origins.Count != normals.Count || (pieceOf == null && origins.Count > 30))
                throw new ArgumentException("one origin per normal, and pieceOf for more than 30 planes");
            if (solid.TriangleCount == 0 || !(MeshMeasurements.VolumeArea(solid, solid.TriangleIndices(), solid.GetVertex).x > 0))
                throw new ArgumentException("the solid is empty or inside out: repair it first");
            var inputs = new List<DMesh3> { solid };
            for (int i = 0; i < origins.Count; ++i)
                inputs.Add(HalfSpace(solid.CachedBounds, origins[i], normals[i]));

            var partition = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                // w[0] > 0: inside the solid; w[i + 1] > 0: on the side of plane i that its normal points to. 0: no material
                MaterialOf = w => {
                    if (w[0] <= 0)
                        return 0;
                    var above = new bool[w.Length - 1];
                    int number = 1;
                    for (int i = 0; i < above.Length; ++i) {
                        above[i] = w[i + 1] > 0;
                        number += above[i] ? 1 << i : 0;
                    }
                    return pieceOf == null ? number : pieceOf(above);
                },
                StrictRounding = true
            };
            if (!partition.Compute())
                throw new InvalidOperationException(partition.Status + ": " + partition.Error);
            var pieces = new List<DMesh3>();
            foreach (int id in partition.MaterialIds)
                pieces.Add(partition.ExtractMaterial(id));
            return pieces;
        }

        // a box with one face in the plane, on the side the normal points to, large enough to stand for the half space around the solid
        static DMesh3 HalfSpace(AxisAlignedBox3d bounds, Vector3d origin, Vector3d normal)
        {
            double size = 2 * bounds.DiagonalLength;
            // (the rounding of the distance to a far origin would move the plane)
            if (!origin.IsFinite || !((origin - bounds.Center).MaxAbs <= 1e9 * size))
                throw new ArgumentException("give a point of the plane near the solid");
            if (!normal.IsFinite || normal.MaxAbs == 0)
                throw new ArgumentException("a normal has no direction");
            double largest = normal.MaxAbs;      // (first, so that a very short or long normal has a length)
            normal = new Vector3d(normal.x / largest, normal.y / largest, normal.z / largest).Normalized;
            double height = MathUtil.Clamp((bounds.Center - origin).Dot(normal), -size, size);      // (of the center of the solid over the plane)
            Vector3d inPlane = bounds.Center - height * normal, x = Vector3d.Zero, y = Vector3d.Zero;
            Vector3d.ComputeOrthogonalComplement(1, normal, ref x, ref y);
            var box = new Box3d(inPlane + size * normal, x, y, normal, new Vector3d(size, size, size));
            return new TrivialBox3Generator { Box = box, NoSharedVertices = false }.Generate().MakeDMesh();
        }
    }
}

using System;

namespace g3
{
    // Pairs that are apart although their boxes overlap (#2764, docs/internal/design/ROUNDING_EFFORT_CHARGE.md). The box of a long thin triangle that lies askew to the
    // axes is as large as the triangle is long, so an edit at such a triangle had an exact test with each of thousands of far triangles, and a solid that repairs
    // in one frame ran out of MaxPairTests in another. A pair that a separating axis of one of its triangles proves apart (TriangleSeparatingAxes, the filter of the
    // full pair search) gets no exact test: it is one more box neighbour, and is charged as one. The decisions are those of the exact test.
    public partial class MeshRoundingRepair
    {
        // for tests: Apply on this thread tests every box pair of an evaluation, as before
        [ThreadStatic] internal static bool NoFarPairsOnThisThread;
        bool useFarPairs = true;
        // the pairs of the evaluations of the last Apply that got no exact test
        internal long FarPairs;

        // the axes of the added triangle at hand (farOf: its index in the edit, -1: not computed yet) and of its neighbour
        readonly double[] farAxes = new double[TriangleSeparatingAxes.Stride], farAxesU = new double[TriangleSeparatingAxes.Stride];
        int farOf = -1;

        // added triangle i (at T) and the triangle u of the mesh (at U) are proven to have no common point (so they share no vertex)
        bool far_apart(int i, Index3i t, ref Triangle3d T, Index3i u, ref Triangle3d U)
        {
            if (far_apart(i, ref T, ref U) == false)
                return false;
            if (check && intersects(t, ref T, u, ref U))
                throw new InvalidOperationException("MeshRoundingRepair check: a separating axis for two triangles that intersect");
            return true;
        }

        // the same for any two triangles; i names T until farOf is set back (the caller does, before each new list of triangles)
        internal bool far_apart(int i, ref Triangle3d T, ref Triangle3d U)
        {
            if (useFarPairs == false)
                return false;
            if (farOf != i) {
                TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, farAxes, 0);
                farOf = i;
            }
            bool apart = TriangleSeparatingAxes.Apart(farAxes, 0, U.V0, U.V1, U.V2);
            if (apart == false) {
                TriangleSeparatingAxes.Compute(U.V0, U.V1, U.V2, farAxesU, 0);
                apart = TriangleSeparatingAxes.Apart(farAxesU, 0, T.V0, T.V1, T.V2);
            }
            if (apart)
                FarPairs++;
            return apart;
        }
    }
}

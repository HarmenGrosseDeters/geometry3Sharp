using System;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        // for tests: the input corner of a contracted edge always stays, as before #4682
        [ThreadStatic] internal static bool InputCornerAlwaysStaysOnThisThread;

        // A contraction keeps the end at an input corner (FixedVertexF, a preference) and moves the other end there. Where the corner belongs to a tiny feature that stands on
        // a large face, the other end lies on that face, and the whole face goes with it (#4682). Then the other direction is tried first, if
        // - it sweeps this many times less (the turned tool of 2e-5 on a unit box needs less than 1e6),
        const double TinyFeatureRatio = 1000;
        // - and the usual one sweeps at least this share of the cubed diagonal: below it the end that stays makes no difference worth another result. (Measured: at 1e-10 no result
        // of the small web files changed, at 1e-11 a few did and got no better)
        const double TinyFeatureMinSwept = 1e-10;

        // whether the move of the free end to the fixed one sweeps that much
        bool drags_large_faces(int free, int isFixed)
        {
            if (InputCornerAlwaysStaysOnThisThread)
                return false;
            // (the size of the mesh itself, not of the bound: AbsoluteTolerance and coarse coordinates raise that)
            double drag = swept(free, isFixed), diagonal = largestDiagonal;
            return drag > TinyFeatureMinSwept * diagonal * diagonal * diagonal && drag > TinyFeatureRatio * swept(isFixed, free);
        }

        // the volume between the triangles of a and where they are once a is at b, each taken alone
        [MethodImpl(JitHints.Optimize)]
        double swept(int a, int b)
        {
            Vector3d pa = Mesh.GetVertex(a), move = Mesh.GetVertex(b) - pa;
            double sum = 0;
            foreach (int t in Mesh.VtxTrianglesItr(a)) {
                Index3i tv = Mesh.GetTriangle(t);
                if (tv.a == b || tv.b == b || tv.c == b)
                    continue;
                int x = tv.a == a ? tv.b : tv.a, y = tv.c == a ? tv.b : tv.c;
                sum += Math.Abs((Mesh.GetVertex(x) - pa).Cross(Mesh.GetVertex(y) - pa).Dot(move));
            }
            return sum / 6;
        }
    }
}

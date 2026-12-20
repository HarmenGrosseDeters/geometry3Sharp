// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Decomposes a clean non-convex L-bracket into convex collision hulls and matching watertight solid parts.
    /// </summary>
    public static class ConvexDecompositionExample
    {
        public static MeshConvexDecomposition Run()
        {
            DMesh3 armX = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(1.0, 0.25, 0.5), new Vector3d(1.0, 0.25, 0.5))
            }.Generate().MakeDMesh();
            DMesh3 armY = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.25, 1.0, 0.5), new Vector3d(0.25, 1.0, 0.5))
            }.Generate().MakeDMesh();

            var union = new ExactMeshBoolean(armX, armY, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true
            };
            union.Compute();

            // Input must already be a clean closed solid (use MeshRobustRepair explicitly for broken inputs).
            var decomp = new MeshConvexDecomposition(union.Result) {
                ConcavityThreshold = 0.01,
                SearchStrategy = ConvexSearchStrategy.Mcts,
                PlaneSearchMode = ConvexPlaneSearchMode.Auto,
                CertifyConcavity = true,
                PreventHullOverlap = true,
                EmitParts = true
            };
            decomp.Compute();
            return decomp;
        }
    }
}

using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Filling holes, in place: find the boundary loops with MeshBoundaryLoops, then fill each one.
    /// MinimalHoleFill triangulates the boundary vertices (normally no new vertices) and flips towards a
    /// flat, developable fill (good for CAD-like holes); LiepaHoleFill triangulates the boundary vertices
    /// only via Liepa's O(n^3) dihedral-and-area dynamic programme with an exact soundness check;
    /// BiharmonicHoleFill isotropically remeshes the hole interior and fairs it with the C^1 cotangent
    /// bilaplacian energy (good for curved patches like sphere caps and fillets);
    /// SmoothedHoleFill adds vertices at TargetEdgeLength (absolute; at its default 0 the mean edge of the hole's boundary;
    /// smooth patches for large holes; the surface around the hole stays as it is, unless SurroundingsRemeshed says otherwise); AutoHoleFill runs MinimalHoleFill (its fill is checked against the mesh and
    /// removed if it cuts through it) and falls back to LiepaHoleFill and then SmoothedHoleFill.
    /// </summary>
    public static class HoleFillExample
    {
        /// <summary> Fills every hole of mesh. Returns the number of holes that could not be filled. </summary>
        public static int Run(DMesh3 mesh)
        {
            // collect the loops first: filling changes the mesh
            List<EdgeLoop> holes = new MeshBoundaryLoops(mesh).Loops.ToList();
            int failed = 0;
            foreach (EdgeLoop loop in holes) {
                var fill = new MinimalHoleFill(mesh, loop);
                if (!fill.Apply())          // FillTriangles: the new triangles
                    failed++;
            }
            return failed;
        }

        /// <summary> Fills every hole with LiepaHoleFill (no new vertices, dihedral-then-area DP with exact soundness check). </summary>
        public static int RunLiepa(DMesh3 mesh)
        {
            List<EdgeLoop> holes = new MeshBoundaryLoops(mesh).Loops.ToList();
            int failed = 0;
            foreach (EdgeLoop loop in holes) {
                var fill = new LiepaHoleFill(mesh, loop);
                if (!fill.Apply())
                    failed++;
            }
            return failed;
        }

        /// <summary> Fills every hole with BiharmonicHoleFill (isotropic remeshing + C^1 cotangent biharmonic fairing). </summary>
        public static int RunBiharmonic(DMesh3 mesh)
        {
            List<EdgeLoop> holes = new MeshBoundaryLoops(mesh).Loops.ToList();
            int failed = 0;
            foreach (EdgeLoop loop in holes) {
                var fill = new BiharmonicHoleFill(mesh, loop);
                if (!fill.Apply())
                    failed++;
            }
            return failed;
        }
    }
}

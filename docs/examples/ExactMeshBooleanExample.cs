using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact mesh booleans: union, intersection and difference of two closed meshes with exact arithmetic.
    /// Coplanar and touching inputs give closed results; only the output coordinates are rounded to double.
    /// </summary>
    public static class ExactMeshBooleanExample
    {
        /// <summary> Unit cube minus a box that cuts through it (coplanar faces included). Returns null and the error if Compute() fails. </summary>
        public static DMesh3 Run(ExactMeshBoolean.Operations operation, out string error)
        {
            DMesh3 cube = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            // 0.5 x 0.5 x 2 bar through the cube; its top and bottom are outside, two of its sides are coplanar with the cube's
            DMesh3 bar = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.25, 0.25, 0.5), new Vector3d(0.25, 0.25, 1)) }.Generate().MakeDMesh();

            var boolean = new ExactMeshBoolean(cube, bar, operation);   // the inputs are not modified
            if (!boolean.Compute()) {
                error = boolean.Error;                                   // why it failed (eg an input is not closed and AllowOpenMeshes = false)
                return null;
            }
            error = null;
            return boolean.Result;                                       // a new mesh

            // ExactMeshBoolean.Resolve(mesh) does the same for one self-intersecting mesh (the boundary of its solid)
        }

        /// <summary>
        /// Union of the unit cube and a copy turned by 1e-11 radians: the intersection points nearly coincide, so
        /// rounding them to double leaves slivers. SafeRounding repairs them; clean tells whether the result has no
        /// self-intersections and no degenerate triangles (checked exactly).
        /// </summary>
        public static DMesh3 NearlyCoincidentUnion(out bool clean)
        {
            DMesh3 cube = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            DMesh3 turned = new DMesh3(cube);
            MeshTransforms.Rotate(turned, new Vector3d(0.5, 0.5, 0.5), new Quaterniond(new Vector3d(0.3, 0.5, 0.8).Normalized, 1e-11 * MathUtil.Rad2Deg));

            var boolean = new ExactMeshBoolean(cube, turned, ExactMeshBoolean.Operations.Union) { SafeRounding = true };   // (the default, set here to show it)
            boolean.Compute();
            clean = boolean.RoundingClean;
            return boolean.Result;
            // ComputeExactVertices = true would give the exact rational coordinates instead (ResultExactVertices)
        }

        /// <summary>
        /// Three overlapping boxes in one operation: the region inside at least two of them (a winding number
        /// predicate over all inputs). Status says why Compute() failed, if it did.
        /// </summary>
        public static DMesh3 AtLeastTwoOfThree(out ExactMeshBoolean.BooleanStatus status)
        {
            var boxes = new System.Collections.Generic.List<DMesh3>();
            foreach (double x in new[] { 0.0, 0.5, 1.0 })      // unit cubes along x, each overlapping the next by 0.5
                boxes.Add(new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x + 0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh());

            var boolean = new ExactMeshBoolean(boxes, ExactMeshBoolean.AtLeast(2));
            // the same with any predicate on the winding numbers w[i] of the inputs, eg the symmetric difference:
            //   new ExactMeshBoolean(boxes, w => (w[0] > 0) ^ (w[1] > 0) ^ (w[2] > 0))
            // and the n-ary operations: new ExactMeshBoolean(boxes, ExactMeshBoolean.Operations.Union)
            boolean.Compute();
            status = boolean.Status;                                     // Success, InvalidInput or OpenInput
            return boolean.Result;                                       // null unless Success
        }

        /// <summary>
        /// Warm-up for an interactive application: the first exact boolean in a process takes about 0.4 to 0.6 s, almost all of it
        /// JIT compilation of the boolean code (a second call takes a few ms). Run this once, eg on a loading screen or a background
        /// thread: it runs every operation, with and without face provenance, on two boxes and two small spheres (the spheres reach
        /// the code paths of non-axis-aligned inputs; boxes alone leave about 100 ms for the first real edit). Returns false if a call failed.
        /// </summary>
        public static bool WarmUp()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            DMesh3 box2 = new DMesh3(box);
            MeshTransforms.Translate(box2, new Vector3d(1, 0.25, 0.25));
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
            DMesh3 sphere2 = new DMesh3(sphere);
            MeshTransforms.Translate(sphere2, new Vector3d(0.7, 0.2, 0.1));

            bool ok = true;
            foreach (ExactMeshBoolean.Operations operation in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference, ExactMeshBoolean.Operations.Intersection }) {
                foreach (bool provenance in new[] { false, true }) {
                    foreach (DMesh3[] pair in new[] { new[] { box, box2 }, new[] { sphere, sphere2 } }) {
                        var boolean = new ExactMeshBoolean(pair[0], pair[1], operation) { SafeRounding = true, TrackFaceProvenance = provenance };
                        ok &= boolean.Compute();
                    }
                }
            }
            return ok;
            // measured (net10.0, 4 cores): about 0.6 s once, then the first real edit of a 588-triangle pair takes 19 ms instead of 485 to 585 ms
        }
    }
}

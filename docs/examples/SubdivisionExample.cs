using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Crease-aware Catmull-Clark (<see cref="CatmullClarkSubdivision"/>) and Loop (<see cref="LoopSubdivision"/>) subdivision examples.
    /// </summary>
    public static class SubdivisionExample
    {
        /// <summary>
        /// Subdivides a unit cube with an infinitely sharp crease loop on the bottom face, projects vertices to the exact limit surface,
        /// and returns analytic unit limit normals.
        /// </summary>
        public static DPolyMesh CatmullClarkCubeWithCrease(out Vector3d[] limitNormals)
        {
            var cube = new DPolyMesh();
            cube.AppendVertex(0, 0, 0);
            cube.AppendVertex(1, 0, 0);
            cube.AppendVertex(1, 1, 0);
            cube.AppendVertex(0, 1, 0);
            cube.AppendVertex(0, 0, 1);
            cube.AppendVertex(1, 0, 1);
            cube.AppendVertex(1, 1, 1);
            cube.AppendVertex(0, 1, 1);

            // Outward CCW faces, each with its own face group.
            cube.AppendQuad(0, 3, 2, 1, 0); // bottom (z = 0)
            cube.AppendQuad(4, 5, 6, 7, 1); // top (z = 1)
            cube.AppendQuad(0, 1, 5, 4, 2); // front (y = 0)
            cube.AppendQuad(2, 3, 7, 6, 3); // back (y = 1)
            cube.AppendQuad(0, 4, 7, 3, 4); // left (x = 0)
            cube.AppendQuad(1, 2, 6, 5, 5); // right (x = 1)

            var cc = new CatmullClarkSubdivision(cube) {
                Levels = 2,
                ProjectToLimitSurface = true,
                ComputeLimitNormals = true
            };
            cc.SetCrease(0, 1, double.PositiveInfinity);
            cc.SetCrease(1, 2, double.PositiveInfinity);
            cc.SetCrease(2, 3, double.PositiveInfinity);
            cc.SetCrease(3, 0, double.PositiveInfinity);

            if (!cc.Compute()) {
                limitNormals = null;
                return null;
            }
            limitNormals = cc.LimitNormals;
            return cc.Result;
        }

        /// <summary>
        /// Applies two levels of Loop subdivision with exact limit-surface projection to a closed octahedron while preserving triangle groups.
        /// </summary>
        public static DMesh3 LoopOctahedron()
        {
            var oct = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: true);
            int px = oct.AppendVertex(new Vector3d(1, 0, 0));
            int nx = oct.AppendVertex(new Vector3d(-1, 0, 0));
            int py = oct.AppendVertex(new Vector3d(0, 1, 0));
            int ny = oct.AppendVertex(new Vector3d(0, -1, 0));
            int pz = oct.AppendVertex(new Vector3d(0, 0, 1));
            int nz = oct.AppendVertex(new Vector3d(0, 0, -1));

            oct.AppendTriangle(px, py, pz, 0);
            oct.AppendTriangle(py, nx, pz, 1);
            oct.AppendTriangle(nx, ny, pz, 2);
            oct.AppendTriangle(ny, px, pz, 3);
            oct.AppendTriangle(py, px, nz, 4);
            oct.AppendTriangle(nx, py, nz, 5);
            oct.AppendTriangle(ny, nx, nz, 6);
            oct.AppendTriangle(px, ny, nz, 7);

            var loop = new LoopSubdivision(oct) {
                Levels = 2,
                ProjectToLimitSurface = true,
                PreserveAttributes = true
            };
            return loop.Compute() ? loop.Result : null;
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;

namespace g3
{
    /// <summary>
    /// Create a mesh that contains a planar element for each point and normal
    /// (currently only triangles)
    /// </summary>
    public class PointSplatsGenerator : MeshGenerator
    {
        public IEnumerable<int> PointIndices;
        public int PointIndicesCount = -1;      // you can set this to avoid calling Count() on enumerable

        public Func<int, Vector3d> PointF;      // required
        public Func<int, Vector3d> NormalF;     // required
        public double Radius = 1.0f;

        public PointSplatsGenerator()
        {
            WantUVs = false;
        }

        public override MeshGenerator Generate()
        {
            int N = (PointIndicesCount == -1) ? PointIndices.Count() : PointIndicesCount;

            vertices = new VectorArray3d(N * 3);
            uv = null;
            normals = new VectorArray3f(vertices.Count);
            triangles = new IndexArray3i(N);

            Matrix2f matRot = new Matrix2f(120 * MathUtil.Deg2Radf);
            Vector2f uva = new Vector2f(0, Radius);
            Vector2f uvb = matRot * uva;
            Vector2f uvc = matRot * uvb;

            int vi = 0;
            int ti = 0;
            foreach (int pid in PointIndices) {
                Vector3d v = PointF(pid);
                Vector3d n = NormalF(pid);
                Vector3d dir = n;
                Vector3f nf = (Vector3f)n.Normalized;
                // the frame is built in float: a normal outside its range is brought to unit length first
                double size = Math.Max(Math.Abs(n.x), Math.Max(Math.Abs(n.y), Math.Abs(n.z)));
                if (size > 0 && !(size >= 1e-6 && size <= 1e18) && !double.IsInfinity(size)) {
                    dir = (n / size).Normalized;
                    nf = (Vector3f)dir;
                }
                // and so is its origin and its corners: where the floats at the point are spaced by more than 1e-3 of the radius (a float
                // is off by up to 6e-8 of its size), the corners are added to the point in double. Not from the rounding of the point
                // itself: a point with whole coordinates is exact in float, the corners next to it are not
                bool far = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))) * 6e-8 > 1e-3 * Math.Abs(Radius);
                Frame3f f = new Frame3f(far ? Vector3d.Zero : v, dir);
                Func<Vector2f, Vector3d> place = c => far ? v + (Vector3d)f.FromPlaneUV(c, 2) : (Vector3d)f.FromPlaneUV(c, 2);
                normals[vi] = normals[vi + 1] = normals[vi + 2] = nf;
                triangles.Set(ti++, vi, vi + 1, vi + 2, Clockwise);
                vertices[vi++] = place(uva);
                vertices[vi++] = place(uvb);
                vertices[vi++] = place(uvc);
            }

            return this;
        }



        /// <summary>
        /// shortcut utility
        /// </summary>
        public static DMesh3 Generate(IList<int> indices,
            Func<int, Vector3d> PointF, Func<int, Vector3d> NormalF,
            double radius)
        {
            var gen = new PointSplatsGenerator() {
                PointIndices = indices,
                PointIndicesCount = indices.Count,
                PointF = PointF, NormalF = NormalF, Radius = radius
            };
            return gen.Generate().MakeDMesh();
        }

    }
}

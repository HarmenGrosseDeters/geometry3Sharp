// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact 3D convex hull (<see cref="ConvexHull3"/>): builds the hull of a point cloud containing
    /// coplanar midpoints and an interior point, reads the exact rational volume, classifies query points,
    /// evaluates a directional support vertex, and checks closed-mesh convexity.
    /// </summary>
    public static class ConvexHull3Example
    {
        /// <summary>Summary returned by <see cref="Run()"/>.</summary>
        public struct Result
        {
            public ConvexHull3.HullStatus Status;
            public int VertexCount;
            public int FacetCount;
            public int TriangleCount;
            public BigInteger ExactVolumeNum;
            public BigInteger ExactVolumeDen;
            public int InsideLoc;
            public int BoundaryLoc;
            public int OutsideLoc;
            public Vector3d SupportCorner;
            public bool HullIsConvex;
            public DMesh3 HullMesh;
        }

        /// <summary>Run the procedural convex hull example on a cube with coplanar midpoints and an interior point.</summary>
        public static Result Run()
        {
            var pts = new List<Vector3d> {
                new Vector3d(-1, -1, -1), new Vector3d(1, -1, -1),
                new Vector3d(1, 1, -1),   new Vector3d(-1, 1, -1),
                new Vector3d(-1, -1, 1),  new Vector3d(1, -1, 1),
                new Vector3d(1, 1, 1),    new Vector3d(-1, 1, 1),
                // Coplanar edge/face midpoints and an interior point (merged out when MergeCoplanarFaces is true).
                new Vector3d(0, -1, -1),  new Vector3d(1, 0, 0),
                new Vector3d(0, 0, 0)
            };

            var hull = new ConvexHull3(pts);
            hull.Compute();
            hull.ComputeExactVolume(out BigInteger num, out BigInteger den);

            return new Result {
                Status = hull.Status,
                VertexCount = hull.HullVertices.Length,
                FacetCount = hull.HullFacets.Length,
                TriangleCount = hull.HullTriangles.Length,
                ExactVolumeNum = num,
                ExactVolumeDen = den,
                InsideLoc = hull.PointLocation(Vector3d.Zero),
                BoundaryLoc = hull.PointLocation(new Vector3d(1, 0, 0)),
                OutsideLoc = hull.PointLocation(new Vector3d(2, 0, 0)),
                SupportCorner = hull.Support(new Vector3d(1, 1, 1)),
                HullIsConvex = ConvexHull3.IsClosedMeshConvex(hull.Result),
                HullMesh = hull.Result
            };
        }
    }
}

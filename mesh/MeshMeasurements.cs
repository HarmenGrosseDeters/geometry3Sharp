using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Static measurement functions for meshes: volume and surface area, mass properties
    /// (center of mass, inertia tensor), centroids, axis-aligned and oriented bounds,
    /// extents along an axis, and genus. None of these modify the mesh.
    /// Volume integrals assume a closed mesh whose triangle normals point outward
    /// (the convention of the mesh generators); for such meshes the volume is positive,
    /// for inside-out meshes it is negative, and for open meshes it is not meaningful.
    /// </summary>
    public static class MeshMeasurements
    {

        /// <summary>
        /// Computes mass (= volume, assuming unit density), center of mass and 3x3 inertia tensor
        /// for a closed triangle set. You provide an enumerator over triangles and a vertex accessor.
        /// If bodyCoords is true, the inertia tensor is relative to the center of mass,
        /// otherwise it is relative to the world origin. The inertia tensor is row-major.
        /// Ported from WildMagic5 Wm5PolyhedralMassProperties.
        /// </summary>
        public static void MassProperties( 
            IEnumerable<Index3i> triangle_indices,
            Func<int, Vector3d> getVertexF,
            out double mass, out Vector3d center, out double[,] inertia3x3,
            bool bodyCoords = false )
        {
            const double oneDiv6 = (1.0 / 6.0);
            const double oneDiv24 = (1.0 / 24.0);
            const double oneDiv60 = (1.0 / 60.0);
            const double oneDiv120 = (1.0 / 120.0);

            // order:  1, x, y, z, x^2, y^2, z^2, xy, yz, zx
            double[] integral = new double[10] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

            // The integrals are taken relative to the first vertex: about the world origin they grow with the powers of the distance, and in map
            // coordinates the center and the tensor of a small mesh were all rounding.
            Vector3d origin = Vector3d.Zero;
            bool has_origin = false;

            foreach ( Index3i tri in triangle_indices ) {
                // Get vertices of triangle i.
                Vector3d v0 = getVertexF(tri.a);
                Vector3d v1 = getVertexF(tri.b);
                Vector3d v2 = getVertexF(tri.c);
                if (has_origin == false) {
                    origin = v0;
                    has_origin = true;
                }
                v0 -= origin; v1 -= origin; v2 -= origin;

                // Get cross product of edges and normal vector.
                Vector3d V1mV0 = v1 - v0;
                Vector3d V2mV0 = v2 - v0;
                Vector3d N = V1mV0.Cross(V2mV0);

                // Compute integral terms.
                double tmp0, tmp1, tmp2;
                double f1x, f2x, f3x, g0x, g1x, g2x;
                tmp0 = v0.x + v1.x;
                f1x = tmp0 + v2.x;
                tmp1 = v0.x * v0.x;
                tmp2 = tmp1 + v1.x * tmp0;
                f2x = tmp2 + v2.x * f1x;
                f3x = v0.x * tmp1 + v1.x * tmp2 + v2.x * f2x;
                g0x = f2x + v0.x * (f1x + v0.x);
                g1x = f2x + v1.x * (f1x + v1.x);
                g2x = f2x + v2.x * (f1x + v2.x);

                double f1y, f2y, f3y, g0y, g1y, g2y;
                tmp0 = v0.y + v1.y;
                f1y = tmp0 + v2.y;
                tmp1 = v0.y * v0.y;
                tmp2 = tmp1 + v1.y * tmp0;
                f2y = tmp2 + v2.y * f1y;
                f3y = v0.y * tmp1 + v1.y * tmp2 + v2.y * f2y;
                g0y = f2y + v0.y * (f1y + v0.y);
                g1y = f2y + v1.y * (f1y + v1.y);
                g2y = f2y + v2.y * (f1y + v2.y);

                double f1z, f2z, f3z, g0z, g1z, g2z;
                tmp0 = v0.z + v1.z;
                f1z = tmp0 + v2.z;
                tmp1 = v0.z * v0.z;
                tmp2 = tmp1 + v1.z * tmp0;
                f2z = tmp2 + v2.z * f1z;
                f3z = v0.z * tmp1 + v1.z * tmp2 + v2.z * f2z;
                g0z = f2z + v0.z * (f1z + v0.z);
                g1z = f2z + v1.z * (f1z + v1.z);
                g2z = f2z + v2.z * (f1z + v2.z);

                // Update integrals.
                integral[0] += N.x * f1x;
                integral[1] += N.x * f2x;
                integral[2] += N.y * f2y;
                integral[3] += N.z * f2z;
                integral[4] += N.x * f3x;
                integral[5] += N.y * f3y;
                integral[6] += N.z * f3z;
                integral[7] += N.x * (v0.y * g0x + v1.y * g1x + v2.y * g2x);
                integral[8] += N.y * (v0.z * g0y + v1.z * g1y + v2.z * g2y);
                integral[9] += N.z * (v0.x * g0z + v1.x * g1z + v2.x * g2z);
            }

            integral[0] *= oneDiv6;
            integral[1] *= oneDiv24;
            integral[2] *= oneDiv24;
            integral[3] *= oneDiv24;
            integral[4] *= oneDiv60;
            integral[5] *= oneDiv60;
            integral[6] *= oneDiv60;
            integral[7] *= oneDiv120;
            integral[8] *= oneDiv120;
            integral[9] *= oneDiv120;

            // mass
            mass = integral[0];

            // center of mass, relative to the first vertex
            Vector3d c = new Vector3d(integral[1], integral[2], integral[3]) / mass;
            center = origin + c;

            // inertia3x3 relative to the first vertex
            inertia3x3 = new double[3, 3];
            inertia3x3[0,0] = integral[5] + integral[6];
            inertia3x3[0,1] = -integral[7];
            inertia3x3[0,2] = -integral[9];
            inertia3x3[1,0] = inertia3x3[0,1];
            inertia3x3[1,1] = integral[4] + integral[6];
            inertia3x3[1,2] = -integral[8];
            inertia3x3[2,0] = inertia3x3[0,2];
            inertia3x3[2,1] = inertia3x3[1,2];
            inertia3x3[2,2] = integral[4] + integral[5];

            // inertia3x3 relative to the center of mass, or to the world origin (without a division by the mass, which can be 0)
            if (bodyCoords)
                shift_inertia(inertia3x3, -mass, Vector3d.Zero, c);
            else
                shift_inertia(inertia3x3, mass, new Vector3d(integral[1], integral[2], integral[3]), origin);
        }

        // parallel axis theorem: the tensor of a body with this mass and these first moments, after a move by d
        static void shift_inertia(double[,] inertia, double mass, Vector3d moments, Vector3d d)
        {
            double xx = d.x * (mass * d.x + 2 * moments.x), yy = d.y * (mass * d.y + 2 * moments.y), zz = d.z * (mass * d.z + 2 * moments.z);
            inertia[0,0] += yy + zz;
            inertia[0,1] -= mass * d.x * d.y + (d.x * moments.y + d.y * moments.x);
            inertia[0,2] -= mass * d.z * d.x + (d.z * moments.x + d.x * moments.z);
            inertia[1,0] = inertia[0,1];
            inertia[1,1] += zz + xx;
            inertia[1,2] -= mass * d.y * d.z + (d.y * moments.z + d.z * moments.y);
            inertia[2,0] = inertia[0,2];
            inertia[2,1] = inertia[1,2];
            inertia[2,2] += xx + yy;
        }

        /// <summary>
        /// Computes mass (= volume), center of mass and 3x3 row-major inertia tensor of a closed mesh.
        /// See the overload taking a triangle enumerator for details.
        /// </summary>
        public static void MassProperties(
            DMesh3 mesh,
            out double mass, out Vector3d center, out double[,] inertia3x3,
            bool bodyCoords = false)
        {
            MassProperties(
                mesh.Triangles(),
                (vID) => { return mesh.GetVertex(vID); },
                out mass, out center, out inertia3x3, bodyCoords);
        }



        /// <summary>
        /// Compute volume and surface area of a set of triangles of mesh, using getVertexF to look up
        /// vertex positions (eg mesh.GetVertex). Return value is (volume, area), ie x = volume, y = area.
        /// Volume is positive for a closed mesh with outward-facing normals. If the triangles don't
        /// define a closed region, the volume is not meaningful.
        /// Example: <c>Vector2d va = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);</c>
        /// </summary>
        public static Vector2d VolumeArea( DMesh3 mesh, IEnumerable<int> triangles,
            Func<int, Vector3d> getVertexF)
        {
            double mass_integral = 0.0;
            double area_sum = 0;
            foreach (int tid in triangles) {
                Index3i tri = mesh.GetTriangle(tid);
                // Get vertices of triangle i.
                Vector3d v0 = getVertexF(tri.a);
                Vector3d v1 = getVertexF(tri.b);
                Vector3d v2 = getVertexF(tri.c);

                // Get cross product of edges and (un-normalized) normal vector.
                Vector3d V1mV0 = v1 - v0;
                Vector3d V2mV0 = v2 - v0;
                Vector3d N = V1mV0.Cross(V2mV0);

                area_sum += 0.5 * N.Length;

                double tmp0 = v0.x + v1.x;
                double f1x = tmp0 + v2.x;
                mass_integral += N.x * f1x;
            }

            return new Vector2d(mass_integral * (1.0/6.0), area_sum);
        }



        /// <summary>
        /// Compute area of one-ring of mesh vertex by summing triangle areas.
        /// If bDisjoint = true, each triangle area is multiplied by 1/3, so that summing over
        /// all vertices gives the total mesh area.
        /// </summary>
        public static double VertexOneRingArea( DMesh3 mesh, int vid, bool bDisjoint = true )
        {
            double sum = 0;
            double mul = (bDisjoint) ? (1.0/3.0) : 1.0;
            foreach (int tid in mesh.VtxTrianglesItr(vid))
                sum += mesh.GetTriArea(tid) * mul;
            return sum;
        }



        /// <summary>
        /// Average of the given points (NaN if the sequence is empty).
        /// </summary>
        public static Vector3d Centroid(IEnumerable<Vector3d> vertices)
        {
            Vector3d centroid = Vector3d.Zero;
            int N = 0;
            foreach (Vector3d v in vertices) {
                centroid += v;
                N++;
            }
            return centroid / (double)N;
        }

        /// <summary>
        /// Average of PositionF(t) over the given values (NaN if the sequence is empty).
        /// </summary>
        public static Vector3d Centroid<T>(IEnumerable<T> values, Func<T, Vector3d> PositionF)
        {
            Vector3d centroid = Vector3d.Zero;
            int N = 0;
            foreach (T t in values) { 
                centroid += PositionF(t);
                N++;
            }
            return centroid / (double)N;
        }


        /// <summary>
        /// Average vertex position of the mesh (not area-weighted). If bOnlyTriVertices is true,
        /// vertices without any edges (isolated vertices) are ignored.
        /// </summary>
        public static Vector3d Centroid(DMesh3 mesh, bool bOnlyTriVertices = true)
        {
            if (bOnlyTriVertices) {
                Vector3d centroid = Vector3d.Zero;
                int N = 0;
                foreach (int vid in mesh.VertexIndices()) {
                    if (mesh.GetVtxEdgeCount(vid) > 0) {
                        centroid += mesh.GetVertex(vid);
                        N++;
                    }
                }
                return centroid / (double)N;
            } else
                return Centroid(mesh.Vertices());
        }



        /// <summary>
        /// Axis-aligned bounding box of all mesh vertices (including isolated ones), with each vertex
        /// first mapped through TransformF if it is not null. Returns AxisAlignedBox3d.Empty for a mesh
        /// without vertices. For untransformed bounds, DMesh3.GetBounds() / CachedBounds are equivalent.
        /// </summary>
        public static AxisAlignedBox3d Bounds(DMesh3 mesh, Func<Vector3d, Vector3d> TransformF )
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            if (TransformF == null) {
                foreach (Vector3d v in mesh.Vertices())
                    bounds.Contain(v);
            } else {
                foreach (Vector3d v in mesh.Vertices()) {
                    Vector3d vT = TransformF(v);
                    bounds.Contain(ref vT);
                }
            }
            return bounds;
        }
        /// <summary>
        /// Axis-aligned bounding box of all vertices of an IMesh, optionally mapped through TransformF.
        /// </summary>
        public static AxisAlignedBox3d Bounds(IMesh mesh, Func<Vector3d, Vector3d> TransformF )
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            if (TransformF == null) {
                foreach (int vID in mesh.VertexIndices())
                    bounds.Contain(mesh.GetVertex(vID));
            } else {
                foreach (int vID in mesh.VertexIndices()) {
                    Vector3d vT = TransformF(mesh.GetVertex(vID));
                    bounds.Contain(ref vT);
                }
            }
            return bounds;
        }


        /// <summary>
        /// Axis-aligned bounding box of the given vertices, optionally mapped through TransformF.
        /// </summary>
        public static AxisAlignedBox3d BoundsV(IMesh mesh, IEnumerable<int> vertexIndices, Func<Vector3d, Vector3d> TransformF = null)
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            if (TransformF == null) {
                foreach (int vid in vertexIndices) 
                    bounds.Contain(mesh.GetVertex(vid));
            } else {
                foreach (int vid in vertexIndices)
                    bounds.Contain(TransformF(mesh.GetVertex(vid)));
            }
            return bounds;
        }



        /// <summary>
        /// Axis-aligned bounding box of the vertices of the given triangles, optionally mapped through TransformF.
        /// </summary>
        public static AxisAlignedBox3d BoundsT(IMesh mesh, IEnumerable<int> triangleIndices, Func<Vector3d, Vector3d> TransformF = null )
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            if (TransformF == null) {
                foreach ( int tid in triangleIndices ) {
                    Index3i tri = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j)
                        bounds.Contain(mesh.GetVertex(tri[j]));
                }
            } else {
                foreach ( int tid in triangleIndices ) {
                    Index3i tri = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j)
                        bounds.Contain( TransformF(mesh.GetVertex(tri[j])) );
                }
            }
            return bounds;
        }





        /// <summary>
        /// Sum of the areas of the given triangles.
        /// </summary>
        public static double AreaT(DMesh3 mesh, IEnumerable<int> triangleIndices)
        {
            double area = 0;
            foreach (int tid in triangleIndices) 
                area += mesh.GetTriArea(tid);
            return area;
        }


        /// <summary>
        /// Calculate extents of mesh along axes of frame, with optional transform (applied before
        /// mapping into the frame). The returned box is in the local coordinates of the frame.
        /// </summary>
        public static AxisAlignedBox3d BoundsInFrame(DMesh3 mesh, Frame3f frame, Func<Vector3d, Vector3d> TransformF = null)
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            if (TransformF == null) {
                foreach (Vector3d v in mesh.Vertices()) {
                    Vector3d fv = frame.ToFrameP(v);
                    bounds.Contain(ref fv);
                }
            } else {
                foreach (Vector3d v in mesh.Vertices()) {
                    Vector3d vT = TransformF(v);
                    Vector3d fv = frame.ToFrameP(ref vT);
                    bounds.Contain(ref fv);
                }
            }
            return bounds;
        }


        /// <summary>
        /// Calculate extents of mesh along an axis, with optional transform
        /// </summary>
        public static Interval1d ExtentsOnAxis(DMesh3 mesh, Vector3d axis, Func<Vector3d, Vector3d> TransformF = null)
        {
            Interval1d extent = Interval1d.Empty;
            if (TransformF == null) {
                foreach (Vector3d v in mesh.Vertices()) 
                    extent.Contain(v.Dot(ref axis));
            } else {
                foreach (Vector3d v in mesh.Vertices()) {
                    Vector3d vT = TransformF(v);
                    extent.Contain(vT.Dot(ref axis));
                }
            }
            return extent;
        }


        /// <summary>
        /// Calculate extents of mesh along an axis, with optional transform
        /// </summary>
        public static Interval1d ExtentsOnAxis(IMesh mesh, Vector3d axis, Func<Vector3d, Vector3d> TransformF = null)
        {
            Interval1d extent = Interval1d.Empty;
            if (TransformF == null) {
                foreach (int vid in mesh.VertexIndices())
                    extent.Contain(mesh.GetVertex(vid).Dot(ref axis));
            } else {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d vT = TransformF(mesh.GetVertex(vid));
                    extent.Contain(vT.Dot(ref axis));
                }
            }
            return extent;
        }





        /// <summary>
        /// Calculate the two most extreme vertices along an axis, with optional transform.
        /// Returns (min vertex ID, max vertex ID); both are DMesh3.InvalidID if the mesh has no vertices.
        /// </summary>
        public static Interval1i ExtremeVertices(DMesh3 mesh, Vector3d axis, Func<Vector3d, Vector3d> TransformF = null)
        {
            Interval1d extent = Interval1d.Empty;
            Interval1i extreme = new Interval1i(DMesh3.InvalidID, DMesh3.InvalidID);
            if (TransformF == null) {
                foreach (int vid in mesh.VertexIndices()) {
                    double t = mesh.GetVertex(vid).Dot(ref axis);
                    // two separate tests: the first vertex is both the min and the max so far
                    if ( t < extent.a ) {
                        extent.a = t;
                        extreme.a = vid;
                    }
                    if ( t > extent.b ) {
                        extent.b = t;
                        extreme.b = vid;
                    }
                }
            } else {
                foreach (int vid in mesh.VertexIndices()) {
                    double t = TransformF(mesh.GetVertex(vid)).Dot(ref axis);
                    if (t < extent.a) {
                        extent.a = t;
                        extreme.a = vid;
                    }
                    if (t > extent.b) {
                        extent.b = t;
                        extreme.b = vid;
                    }
                }
            }
            return extreme;
        }





        /// <summary>
        /// Result of <see cref="MeshMeasurements.Genus(DMesh3)"/>. Genus is only meaningful if Valid is true; otherwise
        /// one of the flags says why it could not be computed.
        /// </summary>
        public struct GenusResult
        {
            public bool Valid;
            public int Genus;
            public bool HasBoundary;
            public bool MultipleConnectedComponents;
            public bool HasBowtieVertices;
            /// <summary> the surface has only one side (eg a Klein bottle): its triangles cannot all be turned the same way </summary>
            public bool IsNotOrientable;
        }
        /// <summary>
        /// Compute the topological genus (number of handles) of the mesh via the Euler characteristic,
        /// eg 0 for a sphere, 1 for a torus. Only valid for a closed, orientable, single-component mesh without
        /// bowtie vertices; otherwise Valid is false and HasBoundary, MultipleConnectedComponents,
        /// HasBowtieVertices or IsNotOrientable is set. Isolated vertices are ignored, and so is the orientation of
        /// the triangles (some of them may be turned the wrong way).
        /// </summary>
        public static GenusResult Genus(DMesh3 mesh)
        {
            GenusResult result = new GenusResult() { Valid = false, Genus = -1 };

            if (! mesh.CachedIsClosed ) {
                result.HasBoundary = true;
                return result;
            }

            MeshConnectedComponents compT = new MeshConnectedComponents(mesh);
            compT.FindConnectedT();
            if ( compT.Count > 1 ) {
                result.MultipleConnectedComponents = true;
                return result;
            }
            int isolated_verts = 0;
            foreach ( int vid in mesh.VertexIndices() ) {
                if ( mesh.IsBowtieVertex(vid) ) {
                    result.HasBowtieVertices = true;
                    return result;
                }
                if (mesh.GetVtxTriangleCount(vid) == 0)
                    isolated_verts++;
            }

            if (is_orientable(mesh) == false) {
                result.IsNotOrientable = true;
                return result;
            }

            int V = mesh.VertexCount - isolated_verts;
            int F = mesh.TriangleCount;
            int E = mesh.EdgeCount;

            result.Genus = (2 - (V + F - E)) / 2;
            result.Valid = true;
            return result;
        }

        // can the triangles be turned so that every edge runs in opposite directions in its two triangles?
        static bool is_orientable(DMesh3 mesh)
        {
            sbyte[] turned = new sbyte[mesh.MaxTriangleID];         // 0: not reached yet, 1: as it is, -1: turned
            Stack<int> stack = new Stack<int>();
            foreach (int start in mesh.TriangleIndices()) {
                if (turned[start] != 0)
                    continue;
                turned[start] = 1;
                stack.Push(start);
                while (stack.Count > 0) {
                    int tid = stack.Pop();
                    Index3i tv = mesh.GetTriangle(tid), te = mesh.GetTriEdges(tid);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = mesh.GetEdgeT(te[j]);
                        int nbr = (et.a == tid) ? et.b : et.a;
                        if (nbr == DMesh3.InvalidID)
                            continue;
                        Index3i nv = mesh.GetTriangle(nbr);
                        bool same_direction = IndexUtil.find_tri_ordered_edge(tv[j], tv[(j + 1) % 3], ref nv) != DMesh3.InvalidID;
                        sbyte want = (sbyte)(same_direction ? -turned[tid] : turned[tid]);
                        if (turned[nbr] == 0) {
                            turned[nbr] = want;
                            stack.Push(nbr);
                        } else if (turned[nbr] != want) {
                            return false;
                        }
                    }
                }
            }
            return true;
        }



    }
}

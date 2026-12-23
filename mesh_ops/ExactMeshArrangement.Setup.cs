// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P1: input triangles, welded points and their planes
    internal partial class ExactMeshArrangement
    {
        // the exponent of the lowest set bit of v != 0 (v = m * 2^e with m odd)
        [MethodImpl(JitHints.Optimize)]
        static int lowest_exponent(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int exp = (int)((bits >> 52) & 0x7FF);
            long man = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0)
                exp = 1;
            else
                man |= 1L << 52;
            int e = exp - 1075;
            while ((man & 1) == 0) {
                man >>= 1; e++;
            }
            return e;
        }


        [MethodImpl(JitHints.Optimize)]
        void build_triangles()
        {
            MeshTriangles = new List<int>[Meshes.Count];
            int have = triangleCount, total = have;
            foreach (DMesh3 mesh in Meshes)
                total += mesh.TriangleCount;
            if (CoverMesh != null)
                total += CoverMesh.TriangleCount;
            triMesh = grown(triMesh, have, total);
            triTid = grown(triTid, have, total);
            triCorners = grown(triCorners, have, total);
            triDegenerate = grown(triDegenerate, have, total);
            triPlanes = grown(triPlanes, have, total);
            triTouch = grown(triTouch, have, total);
            int stripes = 1;
            while (stripes < 4096 && stripes < total)
                stripes <<= 1;
            if (stripes > triLocks.Length)
                triLocks = make_locks(stripes);
            for (int mi = 0; mi < Meshes.Count; ++mi) {
                DMesh3 mesh = Meshes[mi];
                var tids = new List<int>(mesh.TriangleIndices());
                int first = triangleCount;
                gParallel.ForRange(tids.Count, (k) => input_triangle(mi, mesh, tids[k], first + k));
                MeshTriangles[mi] = new List<int>(tids.Count);
                for (int k = 0; k < tids.Count; ++k)
                    MeshTriangles[mi].Add(first + k);
                triangleCount = first + tids.Count;
            }
            coverFirst = -1;
            coverTris = null;
            UsedCoverFacets = false;
            if (CoverMesh != null) {
                // (the covers: planes and corners only, of mesh -1)
                var tids = new List<int>(CoverMesh.TriangleIndices());
                coverFirst = triangleCount;
                gParallel.ForRange(tids.Count, (k) => input_triangle(-1, CoverMesh, tids[k], coverFirst + k));
                triangleCount = coverFirst + tids.Count;
                build_covers(tids);
            }
        }

        static T[] grown<T>(T[] earlier, int used, int size)
        {
            T[] a = new T[size];
            if (earlier != null)
                Array.Copy(earlier, a, used);
            return a;
        }

        [MethodImpl(JitHints.Optimize)]
        void input_triangle(int mi, DMesh3 mesh, int tid, int index)
        {
            Index3i t = mesh.GetTriangle(tid);
            triMesh[index] = mi;
            triTid[index] = tid;
            int[] vertexPoints = mi < 0 ? coverVertexPoints : VertexPoints[mi];
            triCorners[index] = new Index3i(vertexPoints[t.a], vertexPoints[t.b], vertexPoints[t.c]);
            Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
            // degenerate iff the corners are collinear, ie collinear in all three coordinate projections (exact); the
            // projection along the largest component of the normal (in doubles) first: it is not degenerate for a
            // triangle that is not, so its filter decides without the exact stage (a projection along a direction in
            // the plane, as of triangles in coordinate planes, is degenerate)
            Vector3d n = (b - a).Cross(c - a);
            double nx = Math.Abs(n.x), ny = Math.Abs(n.y), nz = Math.Abs(n.z);
            int first = (nz >= nx && nz >= ny) ? 2 : (nx >= ny) ? 0 : 1;
            bool degenerate = true;
            for (int k = 0; k < 3 && degenerate; ++k) {
                int axis = (first + k) % 3;     // projection dropping this axis
                int i = (axis + 1) % 3, j = (axis + 2) % 3;
                degenerate = ExactPredicates.Orient2d(new Vector2d(a[i], a[j]), new Vector2d(b[i], b[j]), new Vector2d(c[i], c[j])) == 0;
            }
            triDegenerate[index] = degenerate;
        }
    }
}

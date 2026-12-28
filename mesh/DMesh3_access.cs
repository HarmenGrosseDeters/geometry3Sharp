using System;
using System.Collections;
using System.Collections.ObjectModel;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// DMesh3: reading and writing vertices, triangles and edges, and the geometry of a triangle
namespace g3
{
    public partial class DMesh3
    {
        // info

        public bool IsVertex(int vID) {
            return vertices_refcount.isValid(vID);
        }
        public bool IsTriangle(int tID) {
            return triangles_refcount.isValid(tID);
        }
        public bool IsEdge(int eID) {
            return edges_refcount.isValid(eID);
        }


        // getters


        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Vector3d GetVertex(int vID) {
            debug_check_is_vertex(vID);
#if NET5_0_OR_GREATER
            ref double v = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer), (nint)(3 * vID));
            return new Vector3d(v, Unsafe.Add(ref v, 1), Unsafe.Add(ref v, 2));
#else
            int i = 3 * vID;
            return new Vector3d(vertices[i], vertices[i + 1], vertices[i + 2]);
#endif
        }
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Vector3f GetVertexf(int vID) {
            debug_check_is_vertex(vID);
#if NET5_0_OR_GREATER
            ref double v = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer), (nint)(3 * vID));
            return new Vector3f((float)v, (float)Unsafe.Add(ref v, 1), (float)Unsafe.Add(ref v, 2));
#else
            int i = 3 * vID;
            return new Vector3f((float)vertices[i], (float)vertices[i + 1], (float)vertices[i + 2]);
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetVertex(int vID, Vector3d vNewPos) {
            Debug.Assert(vNewPos.IsFinite);     // this will really catch a lot of bugs...
            debug_check_is_vertex(vID);
#if NET5_0_OR_GREATER
            ref double v = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer), (nint)(3 * vID));
            v = vNewPos.x; Unsafe.Add(ref v, 1) = vNewPos.y; Unsafe.Add(ref v, 2) = vNewPos.z;
#else
            int i = 3 * vID;
            vertices[i] = vNewPos.x; vertices[i + 1] = vNewPos.y; vertices[i + 2] = vNewPos.z;
#endif
            updateTimeStamp(true);
        }

		public Vector3f GetVertexNormal(int vID) {
            if (normals == null) {
                return Vector3f.AxisY;
            } else {
                debug_check_is_vertex(vID);
                int i = 3 * vID;
                return new Vector3f(normals[i], normals[i + 1], normals[i + 2]);
            }
		}

		public void SetVertexNormal(int vID, Vector3f vNewNormal) {
			if ( HasVertexNormals ) {
                debug_check_is_vertex(vID);
                int i = 3*vID;
				normals[i] = vNewNormal.x; normals[i+1] = vNewNormal.y; normals[i+2] = vNewNormal.z;
                updateTimeStamp(false);
			}
		}

        public Vector3f GetVertexColor(int vID) {
            if (colors == null) { 
                return Vector3f.One;
            } else {
                debug_check_is_vertex(vID);
                int i = 3 * vID;
                return new Vector3f(colors[i], colors[i + 1], colors[i + 2]);
            }
		}

		public void SetVertexColor(int vID, Vector3f vNewColor) {
			if ( HasVertexColors ) {
                debug_check_is_vertex(vID);
                int i = 3*vID;
				colors[i] = vNewColor.x; colors[i+1] = vNewColor.y; colors[i+2] = vNewColor.z;
                updateTimeStamp(false);
			}
		}

		public Vector2f GetVertexUV(int vID) {
            if (uv == null) {
                return Vector2f.Zero;
            } else {
                debug_check_is_vertex(vID);
                int i = 2 * vID;
                return new Vector2f(uv[i], uv[i + 1]);
            }
		}

		public void SetVertexUV(int vID, Vector2f vNewUV) {
			if ( HasVertexUVs ) {
                debug_check_is_vertex(vID);
                int i = 2*vID;
				uv[i] = vNewUV.x; uv[i+1] = vNewUV.y;
                updateTimeStamp(false);
			}
		}

        public bool GetVertex(int vID, ref NewVertexInfo vinfo, bool bWantNormals, bool bWantColors, bool bWantUVs)
        {
            if (vertices_refcount.isValid(vID) == false)
                return false;
            vinfo.v.Set(vertices[3 * vID], vertices[3 * vID + 1], vertices[3 * vID + 2]);
            vinfo.bHaveN = vinfo.bHaveUV = vinfo.bHaveC = false;
            if (HasVertexNormals && bWantNormals) {
                vinfo.bHaveN = true;
                vinfo.n.Set(normals[3 * vID], normals[3 * vID + 1], normals[3 * vID + 2]);
            }
            if (HasVertexColors && bWantColors) {
                vinfo.bHaveC = true;
                vinfo.c.Set(colors[3 * vID], colors[3 * vID + 1], colors[3 * vID + 2]);
            }
            if (HasVertexUVs && bWantUVs) {
                vinfo.bHaveUV = true;
                vinfo.uv.Set(uv[2 * vID], uv[2 * vID + 1]);
            }
            return true;
        }


        [System.Obsolete("GetVtxEdges will be removed in future, use VtxEdgesItr instead")]
        public ReadOnlyCollection<int> GetVtxEdges(int vID) {
            if (vertices_refcount.isValid(vID) == false)
                return null;
            return vertex_edges_list(vID).AsReadOnly();
        }

        public int GetVtxEdgeCount(int vID) {
            return vertices_refcount.isValid(vID) ? vertex_edges.Count(vID) : -1;
        }


        [System.Obsolete("GetVtxEdgeValence will be removed in future, use GetVtxEdgeCount instead")]
        public int GetVtxEdgeValence(int vID) {
            return vertex_edges.Count(vID);
        }


        public int GetMaxVtxEdgeCount() {
            int max = 0;
            foreach (int vid in vertices_refcount.Indices())
                max = Math.Max(max, vertex_edges.Count(vid));
            return max;
        }

		public NewVertexInfo GetVertexAll(int i) {
			NewVertexInfo vi = new NewVertexInfo();
			vi.v = GetVertex(i);
			if ( HasVertexNormals ) {
				vi.bHaveN = true;
				vi.n = GetVertexNormal(i);
			} else
				vi.bHaveN = false;
			if ( HasVertexColors ) {
				vi.bHaveC = true;
				vi.c = GetVertexColor(i);
			} else
				vi.bHaveC = false;
			if ( HasVertexUVs ) {
				vi.bHaveUV = true;
				vi.uv = GetVertexUV(i);
			} else
				vi.bHaveUV = false;
			return vi;
		}


        /// <summary>
        /// Compute a normal/tangent frame at vertex that is "stable" as long as
        /// the mesh topology doesn't change, meaning that one axis of the frame
        /// will be computed from projection of outgoing edge.
        /// Requires that vertex normals are available.
        /// by default, frame.Z is normal, and .X points along mesh edge
        /// if bFrameNormalY, then frame.Y is normal (X still points along mesh edge)
        /// </summary>
        public Frame3f GetVertexFrame(int vID, bool bFrameNormalY = false)
        {
            Debug.Assert(HasVertexNormals);

            int vi = 3 * vID;
            Vector3d v = new Vector3d(vertices[vi], vertices[vi + 1], vertices[vi + 2]);
            Vector3d normal = new Vector3d(normals[vi], normals[vi + 1], normals[vi + 2]);
            int eid = vertex_edges.First(vID);
            int ovi = 3 * edge_other_v(eid, vID);
            Vector3d ov = new Vector3d(vertices[ovi], vertices[ovi + 1], vertices[ovi + 2]);
            Vector3d edge = (ov - v);
            edge.Normalize();

            // orthonormal axes, as GetVertexFrameD: the quaternion of a matrix that is no rotation gives other axes
            normal.Normalize();
            Vector3d other = normal.Cross(edge);
            other.Normalize();
            edge = other.Cross(normal);
            if (bFrameNormalY)
                return new Frame3f((Vector3f)v, (Vector3f)edge, (Vector3f)normal, (Vector3f)(-other));
            else 
                return new Frame3f((Vector3f)v, (Vector3f)edge, (Vector3f)other, (Vector3f)normal);
        }




        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Index3i GetTriangle(int tID) {
            debug_check_is_triangle(tID);
#if NET5_0_OR_GREATER
            ref int t = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangles.RawBuffer), (nint)(3 * tID));
            return new Index3i(t, Unsafe.Add(ref t, 1), Unsafe.Add(ref t, 2));
#else
            int i = 3 * tID;
            return new Index3i(triangles[i], triangles[i + 1], triangles[i + 2]);
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Index3i GetTriEdges(int tID) {
            debug_check_is_triangle(tID);
#if NET5_0_OR_GREATER
            ref int t = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangle_edges.RawBuffer), (nint)(3 * tID));
            return new Index3i(t, Unsafe.Add(ref t, 1), Unsafe.Add(ref t, 2));
#else
            int i = 3 * tID;
            return new Index3i(triangle_edges[i], triangle_edges[i + 1], triangle_edges[i + 2]);
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public int GetTriEdge(int tid, int j) {
            debug_check_is_triangle(tid);
#if NET5_0_OR_GREATER
            return Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangle_edges.RawBuffer), (nint)(3 * tid + j));
#else
            return triangle_edges[3 * tid + j];
#endif
        }


        public Index3i GetTriNeighbourTris(int tID) {
            if (triangles_refcount.isValid(tID)) {
#if NET5_0_OR_GREATER
                ref int te = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangle_edges.RawBuffer), (nint)(3 * tID));
                ref int er = ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer);
                Index3i nbr_t = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int ei = 4 * Unsafe.Add(ref te, j);
                    int t0 = Unsafe.Add(ref er, ei + 2);
                    nbr_t[j] = (t0 == tID) ? Unsafe.Add(ref er, ei + 3) : t0;
                }
                return nbr_t;
#else
                int tei = 3 * tID;
                Index3i nbr_t = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int ei = 4 * triangle_edges[tei + j];
                    nbr_t[j] = (edges[ei + 2] == tID) ? edges[ei + 3] : edges[ei + 2];
                }
                return nbr_t;
#endif
            } else
                return InvalidTriangle;
        }
        /// <summary> GetTriNeighbourTris(t) for all triangles t with which[t] == value (valid ids) at 3t, 3t+1, 3t+2; the entries of the others mean nothing </summary>
        internal int[] neighbour_tris_of(byte[] which, byte value)
        {
            int[] nbrs = triangle_edges.ToArray();
#if NET5_0_OR_GREATER
            ref int nr = ref MemoryMarshal.GetArrayDataReference(nbrs);
            ref int er = ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer);
            ref byte wr = ref MemoryMarshal.GetArrayDataReference(which);
            for (int t = 0; t < which.Length; ++t) {
                if (Unsafe.Add(ref wr, t) != value) continue;
                for (int i = 3 * t; i < 3 * t + 3; ++i) {
                    int ei = 4 * Unsafe.Add(ref nr, i), first = Unsafe.Add(ref er, ei + 2);
                    Unsafe.Add(ref nr, i) = first == t ? Unsafe.Add(ref er, ei + 3) : first;
                }
            }
#else
            for (int t = 0; t < which.Length; ++t) {
                if (which[t] != value) continue;
                for (int i = 3 * t; i < 3 * t + 3; ++i) {
                    int ei = 4 * nbrs[i], first = edges[ei + 2];
                    nbrs[i] = first == t ? edges[ei + 3] : first;
                }
            }
#endif
            return nbrs;
        }
        public IEnumerable<int> TriTrianglesItr(int tID) {
            if (triangles_refcount.isValid(tID)) {
                int tei = 3 * tID;
                for (int j = 0; j < 3; ++j) {
                    int ei = 4 * triangle_edges[tei + j];
                    int nbr_t = (edges[ei + 2] == tID) ? edges[ei + 3] : edges[ei + 2];
                    if (nbr_t != DMesh3.InvalidID)
                        yield return nbr_t;
                }
            }
        }



        public int GetTriangleGroup(int tID) { 
			return (triangle_groups == null) ? -1 
                : ( triangles_refcount.isValid(tID) ? triangle_groups[tID] : 0 );
		}

		public void SetTriangleGroup(int tid, int group_id) {
			if ( triangle_groups != null ) {
                debug_check_is_triangle(tid);
                triangle_groups[tid] = group_id;
                max_group_id = Math.Max(max_group_id, group_id+1);
                updateTimeStamp(false);
			}
		}

        // MaxGroupID is one past the largest group id in use, so it is the next free id
        public int AllocateTriangleGroup() {
            return max_group_id++;
        }


        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void GetTriVertices(int tID, ref Vector3d v0, ref Vector3d v1, ref Vector3d v2) {
#if NET5_0_OR_GREATER
            ref int t = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangles.RawBuffer), (nint)(3 * tID));
            ref double vr = ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer);
            ref double a = ref Unsafe.Add(ref vr, (nint)(3 * t));
            v0.x = a; v0.y = Unsafe.Add(ref a, 1); v0.z = Unsafe.Add(ref a, 2);
            ref double b = ref Unsafe.Add(ref vr, (nint)(3 * Unsafe.Add(ref t, 1)));
            v1.x = b; v1.y = Unsafe.Add(ref b, 1); v1.z = Unsafe.Add(ref b, 2);
            ref double c = ref Unsafe.Add(ref vr, (nint)(3 * Unsafe.Add(ref t, 2)));
            v2.x = c; v2.y = Unsafe.Add(ref c, 1); v2.z = Unsafe.Add(ref c, 2);
#else
            int ai = 3 * triangles[3 * tID];
            v0.x = vertices[ai]; v0.y = vertices[ai + 1]; v0.z = vertices[ai + 2];
            int bi = 3 * triangles[3 * tID + 1];
            v1.x = vertices[bi]; v1.y = vertices[bi + 1]; v1.z = vertices[bi + 2];
            int ci = 3 * triangles[3 * tID + 2];
            v2.x = vertices[ci]; v2.y = vertices[ci + 1]; v2.z = vertices[ci + 2];
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Vector3d GetTriVertex(int tid, int j) {
#if NET5_0_OR_GREATER
            int a = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangles.RawBuffer), (nint)(3 * tid + j));
            ref double v = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer), (nint)(3 * a));
            return new Vector3d(v, Unsafe.Add(ref v, 1), Unsafe.Add(ref v, 2));
#else
            int a = triangles[3 * tid + j];
            return new Vector3d(vertices[3 * a], vertices[3 * a + 1], vertices[3 * a + 2]);
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Vector3d GetTriBaryPoint(int tID, double bary0, double bary1, double bary2) {
#if NET5_0_OR_GREATER
            ref int t = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(triangles.RawBuffer), (nint)(3 * tID));
            ref double vr = ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer);
            ref double a = ref Unsafe.Add(ref vr, (nint)(3 * t));
            ref double b = ref Unsafe.Add(ref vr, (nint)(3 * Unsafe.Add(ref t, 1)));
            ref double c = ref Unsafe.Add(ref vr, (nint)(3 * Unsafe.Add(ref t, 2)));
            return new Vector3d(
                (bary0*a + bary1*b + bary2*c),
                (bary0*Unsafe.Add(ref a, 1) + bary1*Unsafe.Add(ref b, 1) + bary2*Unsafe.Add(ref c, 1)),
                (bary0*Unsafe.Add(ref a, 2) + bary1*Unsafe.Add(ref b, 2) + bary2*Unsafe.Add(ref c, 2)));
#else
            int ai = 3 * triangles[3 * tID],
                bi = 3 * triangles[3 * tID + 1],
                ci = 3 * triangles[3 * tID + 2];
            return new Vector3d(
                (bary0*vertices[ai] + bary1*vertices[bi] + bary2*vertices[ci]),
                (bary0*vertices[ai + 1] + bary1*vertices[bi + 1] + bary2*vertices[ci + 1]),
                (bary0*vertices[ai + 2] + bary1*vertices[bi + 2] + bary2*vertices[ci + 2]));
#endif
        }

        public Vector3d GetTriNormal(int tID)
        {
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            GetTriVertices(tID, ref v0, ref v1, ref v2);
            return MathUtil.Normal(ref v0, ref v1, ref v2);
        }

        public double GetTriArea(int tID)
        {
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            GetTriVertices(tID, ref v0, ref v1, ref v2);
            return MathUtil.Area(ref v0, ref v1, ref v2);
        }

		/// <summary>
		/// Compute triangle normal, area, and centroid all at once. Re-uses vertex
		/// lookups and computes normal &amp; area simultaneously. *However* does not produce
		/// the same normal/area as separate calls, because of this.
		/// </summary>
		public void GetTriInfo(int tID, out Vector3d normal, out double fArea, out Vector3d vCentroid)
		{
			Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
			GetTriVertices(tID, ref v0, ref v1, ref v2);
			vCentroid = (1.0 / 3.0) * (v0 + v1 + v2);
			normal = MathUtil.FastNormalArea(ref v0, ref v1, ref v2, out fArea);
		}


        /// <summary>
        /// interpolate vertex normals of triangle using barycentric coordinates
        /// </summary>
        public Vector3d GetTriBaryNormal(int tID, double bary0, double bary1, double bary2) { 
            int ai = 3 * triangles[3 * tID], 
                bi = 3 * triangles[3 * tID + 1], 
                ci = 3 * triangles[3 * tID + 2];
            Vector3d n = new Vector3d(
                (bary0*normals[ai] + bary1*normals[bi] + bary2*normals[ci]),
                (bary0*normals[ai + 1] + bary1*normals[bi + 1] + bary2*normals[ci + 1]),
                (bary0*normals[ai + 2] + bary1*normals[bi + 2] + bary2*normals[ci + 2]));
            n.Normalize();
            return n;
        }

        /// <summary>
        /// efficiently compute centroid of triangle
        /// </summary>
        public Vector3d GetTriCentroid(int tID)
        {
            int ai = 3 * triangles[3 * tID], 
                bi = 3 * triangles[3 * tID + 1], 
                ci = 3 * triangles[3 * tID + 2];
            double f = (1.0 / 3.0);
            return new Vector3d(
                (vertices[ai] + vertices[bi] + vertices[ci]) * f,
                (vertices[ai + 1] + vertices[bi + 1] + vertices[ci + 1]) * f,
                (vertices[ai + 2] + vertices[bi + 2] + vertices[ci + 2]) * f );
        }


        /// <summary>
        /// Compute interpolated vertex attributes at point of triangle
        /// </summary>
        public void GetTriBaryPoint(int tID, double bary0, double bary1, double bary2, out NewVertexInfo vinfo)
        {
            vinfo = new NewVertexInfo();
            int ai = 3 * triangles[3 * tID],
                bi = 3 * triangles[3 * tID + 1],
                ci = 3 * triangles[3 * tID + 2];
            vinfo.v = new Vector3d(
                (bary0 * vertices[ai] + bary1 * vertices[bi] + bary2 * vertices[ci]),
                (bary0 * vertices[ai + 1] + bary1 * vertices[bi + 1] + bary2 * vertices[ci + 1]),
                (bary0 * vertices[ai + 2] + bary1 * vertices[bi + 2] + bary2 * vertices[ci + 2]));
            vinfo.bHaveN = HasVertexNormals;
            if (vinfo.bHaveN) {
                vinfo.n = new Vector3f(
                    (bary0 * normals[ai] + bary1 * normals[bi] + bary2 * normals[ci]),
                    (bary0 * normals[ai + 1] + bary1 * normals[bi + 1] + bary2 * normals[ci + 1]),
                    (bary0 * normals[ai + 2] + bary1 * normals[bi + 2] + bary2 * normals[ci + 2]));
                vinfo.n.Normalize();
            }
            vinfo.bHaveC = HasVertexColors;
            if (vinfo.bHaveC) {
                vinfo.c = new Vector3f(
                    (bary0 * colors[ai] + bary1 * colors[bi] + bary2 * colors[ci]),
                    (bary0 * colors[ai + 1] + bary1 * colors[bi + 1] + bary2 * colors[ci + 1]),
                    (bary0 * colors[ai + 2] + bary1 * colors[bi + 2] + bary2 * colors[ci + 2]));
            }
            vinfo.bHaveUV = HasVertexUVs;
            if (vinfo.bHaveUV) {
                ai = 2 * triangles[3 * tID];
                bi = 2 * triangles[3 * tID + 1];
                ci = 2 * triangles[3 * tID + 2];
                vinfo.uv = new Vector2f(
                    (bary0 * uv[ai] + bary1 * uv[bi] + bary2 * uv[ci]),
                    (bary0 * uv[ai + 1] + bary1 * uv[bi + 1] + bary2 * uv[ci + 1]));
            }
        }


        /// <summary>
        /// construct bounding box of triangle as efficiently as possible
        /// </summary>
        public AxisAlignedBox3d GetTriBounds(int tID)
        {
            int vi = 3 * triangles[3 * tID];
            double x = vertices[vi], y = vertices[vi + 1], z = vertices[vi + 2];
            double minx = x, maxx = x, miny = y, maxy = y, minz = z, maxz = z;
            for (int i = 1; i < 3; ++i) {
                vi = 3 * triangles[3 * tID + i];
                x = vertices[vi]; y = vertices[vi + 1]; z = vertices[vi + 2];
                if (x < minx) minx = x; else if (x > maxx) maxx = x;
                if (y < miny) miny = y; else if (y > maxy) maxy = y;
                if (z < minz) minz = z; else if (z > maxz) maxz = z;
            }
            return new AxisAlignedBox3d(minx, miny, minz, maxx, maxy, maxz);
        }


        /// <summary>
        /// Double-precision <see cref="GetVertexFrame"/>: origin and axes keep double precision. Requires vertex normals and a vertex
        /// with an edge that is not parallel to the normal.
        /// </summary>
        public Frame3d GetVertexFrameD(int vID, bool bFrameNormalY = false)
        {
            Debug.Assert(HasVertexNormals);

            int vi = 3 * vID;
            Vector3d v = new Vector3d(vertices[vi], vertices[vi + 1], vertices[vi + 2]);
            Vector3d normal = new Vector3d(normals[vi], normals[vi + 1], normals[vi + 2]);
            int eid = vertex_edges.First(vID);
            int ovi = 3 * edge_other_v(eid, vID);
            Vector3d ov = new Vector3d(vertices[ovi], vertices[ovi + 1], vertices[ovi + 2]);
            Vector3d edge = (ov - v);
            edge.Normalize();

            // orthonormal frame
            normal.Normalize();
            Vector3d other = normal.Cross(edge);
            other.Normalize();
            edge = other.Cross(normal);
            if (bFrameNormalY)
                return new Frame3d(v, edge, normal, -other);
            else
                return new Frame3d(v, edge, other, normal);
        }


        /// <summary>
        /// Double-precision <see cref="GetTriFrame"/>: the centroid origin and the axes keep double precision.
        /// Requires a non-degenerate triangle.
        /// </summary>
        public Frame3d GetTriFrameD(int tID, int nEdge = 0)
        {
            int ti = 3 * tID;
            int a = 3 * triangles[ti + (nEdge % 3)];
            int b = 3 * triangles[ti + ((nEdge + 1) % 3)];
            int c = 3 * triangles[ti + ((nEdge + 2) % 3)];
            Vector3d v1 = new Vector3d(vertices[a], vertices[a + 1], vertices[a + 2]);
            Vector3d v2 = new Vector3d(vertices[b], vertices[b + 1], vertices[b + 2]);
            Vector3d v3 = new Vector3d(vertices[c], vertices[c + 1], vertices[c + 2]);

            Vector3d edge1 = v2 - v1; edge1.Normalize();
            Vector3d edge2 = v3 - v2; edge2.Normalize();
            Vector3d normal = edge1.Cross(edge2); normal.Normalize();

            Vector3d other = normal.Cross(edge1);

            Vector3d center = (v1 + v2 + v3) / 3;
            return new Frame3d(center, edge1, other, normal);
        }


        /// <summary>
        /// Construct stable frame at triangle centroid, where frame.Z is face normal,
        /// and frame.X is aligned with edge nEdge of triangle.
        /// </summary>
        public Frame3f GetTriFrame(int tID, int nEdge = 0)
        {
            int ti = 3 * tID;
            int a = 3 * triangles[ti + (nEdge % 3)];
            int b = 3 * triangles[ti + ((nEdge+1) % 3)];
            int c = 3 * triangles[ti + ((nEdge+2) % 3)];
            Vector3d v1 = new Vector3d(vertices[a], vertices[a + 1], vertices[a + 2]);
            Vector3d v2 = new Vector3d(vertices[b], vertices[b + 1], vertices[b + 2]);
            Vector3d v3 = new Vector3d(vertices[c], vertices[c + 1], vertices[c + 2]);

            Vector3d edge1 = v2 - v1;  edge1.Normalize();
            Vector3d edge2 = v3 - v2;  edge2.Normalize();
            Vector3d normal = edge1.Cross(edge2); normal.Normalize();

            Vector3d other = normal.Cross(edge1);

            Vector3f center = (Vector3f)(v1 + v2 + v3) / 3;
            return new Frame3f(center, (Vector3f)edge1, (Vector3f)other, (Vector3f)normal);
        }



        /// <summary>
        /// compute solid angle of oriented triangle tID relative to point p - see WindingNumber()
        /// </summary>
        public double GetTriSolidAngle(int tID, ref Vector3d p)
        {
            // (the formula and its scaling for sizes outside [1e-30, 1e30] are in MathUtil.TriSolidAngle: the same arithmetic)
            int ti = 3 * tID;
            int ta = 3 * triangles[ti], tb = 3 * triangles[ti + 1], tc = 3 * triangles[ti + 2];
            return MathUtil.TriSolidAngle(new Vector3d(vertices[ta], vertices[ta + 1], vertices[ta + 2]),
                new Vector3d(vertices[tb], vertices[tb + 1], vertices[tb + 2]), new Vector3d(vertices[tc], vertices[tc + 1], vertices[tc + 2]), ref p);
        }



        /// <summary>
        /// compute internal angle at vertex i of triangle (where i is 0,1,2);
        /// TODO can be more efficient here, probably...
        /// </summary>
        public double GetTriInternalAngleR(int tID, int i)
        {
            int ti = 3 * tID;
            int ta = 3 * triangles[ti];
            Vector3d a = new Vector3d(vertices[ta], vertices[ta + 1], vertices[ta + 2]);
            int tb = 3 * triangles[ti + 1];
            Vector3d b = new Vector3d(vertices[tb], vertices[tb + 1], vertices[tb + 2]);
            int tc = 3 * triangles[ti + 2];
            Vector3d c = new Vector3d(vertices[tc], vertices[tc + 1], vertices[tc + 2]);
            if ( i == 0 )
                return (b-a).Normalized.AngleR((c-a).Normalized);
            else if ( i == 1 )
                return (a-b).Normalized.AngleR((c-b).Normalized);
            else
                return (a-c).Normalized.AngleR((b-c).Normalized);
        }



        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Index2i GetEdgeV(int eID) {
            debug_check_is_edge(eID);
#if NET5_0_OR_GREATER
            ref int e = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer), (nint)(4 * eID));
            return new Index2i(e, Unsafe.Add(ref e, 1));
#else
            int i = 4 * eID;
            return new Index2i(edges[i], edges[i + 1]);
#endif
        }
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool GetEdgeV(int eID, ref Vector3d a, ref Vector3d b) {
            debug_check_is_edge(eID);
#if NET5_0_OR_GREATER
            ref int e = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer), (nint)(4 * eID));
            ref double vr = ref MemoryMarshal.GetArrayDataReference(vertices.RawBuffer);
            ref double v0 = ref Unsafe.Add(ref vr, (nint)(3 * e));
            a.x = v0; a.y = Unsafe.Add(ref v0, 1); a.z = Unsafe.Add(ref v0, 2);
            ref double v1 = ref Unsafe.Add(ref vr, (nint)(3 * Unsafe.Add(ref e, 1)));
            b.x = v1; b.y = Unsafe.Add(ref v1, 1); b.z = Unsafe.Add(ref v1, 2);
#else
            int iv0 = 3 * edges[4 * eID];
            a.x = vertices[iv0]; a.y = vertices[iv0 + 1]; a.z = vertices[iv0 + 2];
            int iv1 = 3 * edges[4 * eID + 1];
            b.x = vertices[iv1]; b.y = vertices[iv1 + 1]; b.z = vertices[iv1 + 2];
#endif
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Index2i GetEdgeT(int eID) {
            debug_check_is_edge(eID);
#if NET5_0_OR_GREATER
            ref int e = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer), (nint)(4 * eID + 2));
            return new Index2i(e, Unsafe.Add(ref e, 1));
#else
            int i = 4 * eID;
            return new Index2i(edges[i + 2], edges[i + 3]);
#endif
        }

        /// <summary>
        /// return [v0,v1,t0,t1], or Index4i.Max if eid is invalid
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Index4i GetEdge(int eID)
        {
            if (IsEdge(eID) == false)
                return Index4i.Max;
#if NET5_0_OR_GREATER
            ref int e = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer), (nint)(4 * eID));
            return new Index4i(e, Unsafe.Add(ref e, 1), Unsafe.Add(ref e, 2), Unsafe.Add(ref e, 3));
#else
            int i = 4 * eID;
            return new Index4i(edges[i], edges[i + 1], edges[i + 2], edges[i + 3]);
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool GetEdge(int eID, ref int a, ref int b, ref int t0, ref int t1) {
            debug_check_is_edge(eID);
#if NET5_0_OR_GREATER
            ref int e = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(edges.RawBuffer), (nint)(4 * eID));
            a = e; b = Unsafe.Add(ref e, 1); t0 = Unsafe.Add(ref e, 2); t1 = Unsafe.Add(ref e, 3);
#else
			int i = eID*4;
			a = edges[i]; b = edges[i+1]; t0 = edges[i+2]; t1 = edges[i+3];
#endif
			return true;
		}

        // return same indices as GetEdgeV, but oriented based on attached triangle
        public Index2i GetOrientedBoundaryEdgeV(int eID)
        {
            if ( edges_refcount.isValid(eID) ) {
                int ei = 4 * eID;
                if ( edges[ei+3] == InvalidID) {
                    int a = edges[ei], b = edges[ei + 1];
                    int ti = 3 * edges[ei + 2];
                    Index3i tri = new Index3i(triangles[ti], triangles[ti + 1], triangles[ti + 2]);
                    int ai = IndexUtil.find_edge_index_in_tri(a, b, ref tri);
                    return new Index2i(tri[ai], tri[(ai + 1) % 3]);
                }
            }
            Util.gDevAssert(false);
            return InvalidEdge;
        }
			
        // average of 1 or 2 face normals
        public Vector3d GetEdgeNormal(int eID)
        {
            if (edges_refcount.isValid(eID)) {
                int ei = 4 * eID;
                Vector3d n = GetTriNormal(edges[ei + 2]);
                if (edges[ei + 3] != InvalidID) {
                    n += GetTriNormal(edges[ei + 3]);
                    n.Normalize();
                }
                return n;
            }
            Util.gDevAssert(false);
            return Vector3d.Zero;
        }

		public Vector3d GetEdgePoint(int eID, double t)
		{
			if (edges_refcount.isValid(eID)) {
				int ei = 4 * eID;
				int iv0 = 3 * edges[ei];
				int iv1 = 3 * edges[ei + 1];
				double mt = 1.0 - t;
				return new Vector3d(
					mt*vertices[iv0] + t*vertices[iv1],
					mt*vertices[iv0 + 1] + t*vertices[iv1 + 1],
					mt*vertices[iv0 + 2] + t*vertices[iv1 + 2]);
			}
            Util.gDevAssert(false);
			return Vector3d.Zero;
		}
    }
}

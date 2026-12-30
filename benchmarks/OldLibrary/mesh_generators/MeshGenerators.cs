using System;

#if G3_USING_UNITY
using UnityEngine;
#endif

namespace g3
{
    /// <summary>
    /// Base class of the parametric mesh generators (TrivialBox3Generator, GridBox3Generator,
    /// Sphere3Generator_NormalizedCube, CappedCylinderGenerator, ...). Usage: set the public parameters,
    /// call Generate() (which fills the vertices / normals / uv / triangles / groups arrays and returns this),
    /// then convert with MakeDMesh() (or MakeSimpleMesh() / MakeNTMesh()), eg
    /// <c>DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 2, EdgeVertices = 16 }.Generate().MakeDMesh();</c>
    /// By default triangles are counter-clockwise seen from outside, ie normals point outward and closed
    /// generated meshes have positive volume. With NoSharedVertices = true (where available) faces/seams get
    /// separate vertices, so the resulting mesh is not closed (it has boundary edges along the seams).
    /// </summary>
    abstract public class MeshGenerator
    {
        /// <summary> generated vertex positions (after Generate()) </summary>
        public VectorArray3d vertices;
        /// <summary> generated per-vertex UVs (after Generate()) </summary>
        public VectorArray2f uv;
        /// <summary> generated per-vertex normals (after Generate()) </summary>
        public VectorArray3f normals;
        /// <summary> generated triangles, as indices into vertices (after Generate()) </summary>
        public IndexArray3i triangles;
        /// <summary> generated per-triangle group IDs, or null if the generator does not produce groups </summary>
        public int[] groups;

        /// <summary> if false, UVs are not copied into the output mesh </summary>
        public bool WantUVs = true;
        /// <summary> if false, normals are not copied into the output mesh </summary>
        public bool WantNormals = true;
        /// <summary> if false, triangle groups are not copied into the output mesh </summary>
        public bool WantGroups = true;

        /// <summary>
        /// "Normal" meshes are counter-clockwise (normals point outward). Unity is CW though...
        /// Set to true to reverse the triangle orientation. Only the winding changes: the vertex normals still point outward, as a
        /// left-handed engine (eg Unity) needs them; taken counter-clockwise, they then oppose the faces.
        /// </summary>
        public bool Clockwise = false;



        /// <summary>
        /// Generate the mesh arrays from the current parameters. Returns this, so that a Make*() call can be chained.
        /// </summary>
        abstract public MeshGenerator Generate();


        /// <summary> Append the generated vertices, triangles and groups to m, which need not be empty. Generate() must have been called. </summary>
        public virtual void MakeMesh(SimpleMesh m)
        {
            int nFirst = m.VertexCount;
            m.AppendVertices(vertices, (WantNormals) ? normals : null, null, (WantUVs) ? uv : null);
            IndexArray3i appended = new IndexArray3i(triangles.Count);
            for (int i = 0; i < triangles.Count; ++i) {
                Index3i t = triangles[i];
                appended.Set(i, nFirst + t.a, nFirst + t.b, nFirst + t.c);
            }
            m.AppendTriangles(appended, (WantGroups && groups != null && groups.Length == triangles.Count) ? groups : null);
        }
        /// <summary> Create a new SimpleMesh from the generated arrays. Generate() must have been called. </summary>
        public virtual SimpleMesh MakeSimpleMesh()
        {
            SimpleMesh m = new SimpleMesh();
            MakeMesh(m);
            return m;
        }

        /// <summary>
        /// Append the generated mesh to m, which should be empty: vertex i of the generator becomes vertex ID i.
        /// Enables vertex normals / UVs / triangle groups on m if they were generated and wanted.
        /// Generate() must have been called. Triangles that DMesh3 rejects (eg non-manifold) are skipped, except at its limit of 32,766 triangles
        /// per vertex (the centre of a disc, cone or cylinder cap with more sides): that throws InvalidOperationException, m is then incomplete (#3819).
        /// </summary>
        public virtual void MakeMesh(DMesh3 m)
        {
            int nV = vertices.Count;
            int nT = triangles.Count;
            bool bWantNormals = WantNormals && normals != null && normals.Count == vertices.Count;
            if (bWantNormals)
                m.EnableVertexNormals(Vector3f.AxisY);
            bool bWantUVs = WantUVs && uv != null && uv.Count == vertices.Count;
            if (bWantUVs)
                m.EnableVertexUVs(Vector2f.Zero);
            bool bWantGroups = WantGroups && groups != null && groups.Length == nT;
            if (bWantGroups)
                m.EnableTriangleGroups();
            long totalV = (long)m.VertexCount + nV;
            long totalT = (long)m.TriangleCount + nT;
            if (totalV <= int.MaxValue && totalT <= int.MaxValue) {
                bool exact = m.VertexCount == 0 && m.TriangleCount == 0;
                m.ReserveCapacity((int)totalV, (int)totalT, exact: exact);
            }
            for (int i = 0; i < nV; ++i) {
				NewVertexInfo ni = new NewVertexInfo() { v = vertices[i] };
				if (bWantNormals) {
					ni.bHaveN = true; 
					ni.n = normals[i];
				}
				if (bWantUVs) {
					ni.bHaveUV = true;
					ni.uv = uv[i];
				}
                int vID = m.AppendVertex(ni);
                Util.gDevAssert(vID == i);
            }
            if (bWantGroups) {
                for (int i = 0; i < nT; ++i)
                    append_checked(m, triangles[i], groups[i]);
            } else {
                for (int i = 0; i < nT; ++i)
                    append_checked(m, triangles[i], -1);
            }
        }
        // a triangle left out at the vertex limit would open the solid without a word (#3819)
        static void append_checked(DMesh3 m, Index3i t, int gid)
        {
            if (m.AppendTriangle(t, gid) >= 0)
                return;
            for (int j = 0; j < 3; ++j) {
                if (m.IsVertex(t[j]) && m.vertex_refs_fit(t[j], 1) == false)
                    throw vertex_limit(t[j], "DMesh3");
            }
        }
        static void append_checked(NTMesh3 m, Index3i t, int gid)
        {
            if (m.AppendTriangle(t, gid) >= 0)
                return;
            for (int j = 0; j < 3; ++j) {
                if (m.IsVertex(t[j]) && m.vertex_refs_fit(t[j], 1) == false)
                    throw vertex_limit(t[j], "NTMesh3");
            }
        }
        static InvalidOperationException vertex_limit(int vid, string mesh)
        {
            return new InvalidOperationException("MeshGenerator.MakeMesh: vertex " + vid + " needs more than 32,766 triangles, which a " + mesh + " cannot hold; use fewer sides, or MakeSimpleMesh()");
        }
        /// <summary> Create a new DMesh3 from the generated arrays. Generate() must have been called. </summary>
        public virtual DMesh3 MakeDMesh()
        {
            // (without a normals array: MakeMesh enables it where the generator's normals are wanted, so that none are claimed otherwise, #4360)
            DMesh3 m = DMesh3.WithoutNormals();
            MakeMesh(m);
            return m;
        }






        /// <summary> Append the generated vertices, triangles and groups to the (empty) NTMesh3 m. Throws InvalidOperationException at the limit of 32,766 triangles per vertex, as MakeMesh(DMesh3) (#3819) </summary>
        public virtual void MakeMesh(NTMesh3 m)
        {
            int nV = vertices.Count;
            for (int i = 0; i < nV; ++i) {
                int vID = m.AppendVertex(vertices[i]);
                Util.gDevAssert(vID == i);
            }
            int nT = triangles.Count;
            if (WantGroups && groups != null && groups.Length == nT) {
                m.EnableTriangleGroups();
                for (int i = 0; i < nT; ++i)
                    append_checked(m, triangles[i], groups[i]);
            } else {
                for (int i = 0; i < nT; ++i)
                    append_checked(m, triangles[i], -1);
            }
        }
        /// <summary> Create a new NTMesh3 from the generated arrays. Generate() must have been called. </summary>
        public virtual NTMesh3 MakeNTMesh()
        {
            NTMesh3 m = new NTMesh3();
            MakeMesh(m);
            return m;
        }









        /// <summary> Circle of the given radius at height SectionY, used by VerticalGeneralizedCylinderGenerator </summary>
        public struct CircularSection
        {
            public float Radius;
            public float SectionY;
            public CircularSection(float r, float y)
            {
                Radius = r;
                SectionY = y;
            }
        }


        // normal of the side of a surface of revolution around Y, from radius r0 to radius r1 over the height h
        internal static Vector3f side_normal(double cosa, double sina, double r0, double r1, double h)
        {
            if (r0 == r1) {
                Vector3f radial = new Vector3f((float)cosa, 0, (float)sina);
                radial.Normalize();
                return radial;
            }
            Vector3d n = new Vector3d(h * cosa, r0 - r1, h * sina);
            n.Normalize();
            return (Vector3f)n;
        }

        // normal of the flat start or end face of a wedge around Y that goes from the start to the end angle
        internal static Vector3f wedge_normal(float angle, bool bEnd, bool bDescending)
        {
            double sign = (bEnd != bDescending) ? -1 : 1;
            return new Vector3f((float)(sign * Math.Sin(angle)), 0, (float)(-sign * Math.Cos(angle)));
        }

        protected void duplicate_vertex_span(int nStart, int nCount)
        {
            for (int i = 0; i < nCount; ++i) {
                vertices[(nStart + nCount) + i] = vertices[nStart + i];
                normals[(nStart + nCount) + i] = normals[nStart + i];
                uv[(nStart + nCount) + i] = uv[nStart + i];
            }
        }


        protected void append_disc(int Slices, int nCenterV, int nRingStart, bool bClosed, bool bCycle, ref int tri_counter, int groupid = -1)
        {
            int nLast = nRingStart + Slices;
            for (int k = nRingStart; k < nLast - 1; ++k) {
                if (groupid >= 0)
                    groups[tri_counter] = groupid;
                triangles.Set(tri_counter++, k, nCenterV, k + 1, bCycle);
            }
            if (bClosed) {     // close disc if we went all the way
                if (groupid >= 0)
                    groups[tri_counter] = groupid;
                triangles.Set(tri_counter++, nLast - 1, nCenterV, nRingStart, bCycle);
            }
        }

        // assumes order would be [v0,v1,v2,v3], ccw
        protected void append_rectangle(int v0, int v1, int v2, int v3, bool bCycle, ref int tri_counter, int groupid = -1)
        {
            if ( groupid >= 0 )
                groups[tri_counter] = groupid;
            triangles.Set(tri_counter++, v0, v1, v2, bCycle);
            if ( groupid >= 0 )
                groups[tri_counter] = groupid;
            triangles.Set(tri_counter++, v0, v2, v3, bCycle);
        }


        // append "disc" verts/tris between vEnd1 and vEnd2
        protected void append_2d_disc_segment(int iCenter, int iEnd1, int iEnd2, int nSteps,bool bCycle, ref int vtx_counter, ref int tri_counter, int groupid = -1, double force_r = 0)
        {
            Vector3d c = vertices[iCenter];
            Vector3d e0 = vertices[iEnd1];
            Vector3d e1 = vertices[iEnd2];
            Vector3d v0 = (e0 - c);
            double r0 = v0.Normalize();
            if (force_r > 0)
                r0 = force_r;
            double tStart = Math.Atan2(v0.z, v0.x);
            Vector3d v1 = (e1 - c);
            double r1 = v1.Normalize();
            if (force_r > 0)
                r1 = force_r;
            double tEnd = Math.Atan2(v1.z, v1.x);

            // fix angles to handle sign. **THIS ONLY WORKS IF WE ARE GOING CCW!!**
            if (tStart < 0)
                tStart += MathUtil.TwoPI;
            if (tEnd < 0)
                tEnd += MathUtil.TwoPI;
            if (tEnd < tStart)
                tEnd += MathUtil.TwoPI;

            int iPrev = iEnd1;
            for ( int i = 0; i < nSteps; ++i ) {
                double t = (double)(i+1) / (double)(nSteps + 1);
                double angle = (1 - t) * tStart + (t) * tEnd;
                Vector3d pos = c + new Vector3d(r0 * Math.Cos(angle), 0, r1 * Math.Sin(angle));
                vertices.Set(vtx_counter, pos.x, pos.y, pos.z);
                if (groupid >= 0)
                    groups[tri_counter] = groupid;
                triangles.Set(tri_counter++, iCenter, iPrev, vtx_counter, bCycle);
                iPrev = vtx_counter++;
            }
            if (groupid >= 0)
                groups[tri_counter] = groupid;
            triangles.Set(tri_counter++, iCenter, iPrev, iEnd2, bCycle);
        }

        protected Vector3f estimate_normal(int v0, int v1, int v2)
        {
            Vector3d a = vertices[v0];
            Vector3d b = vertices[v1];
            Vector3d c = vertices[v2];
            Vector3d e1 = (b - a).Normalized;
            Vector3d e2 = (c - a).Normalized;
            return new Vector3f(e1.Cross(e2));
        }


        protected Vector3d bilerp(ref Vector3d v00, ref Vector3d v10, ref Vector3d v11, ref Vector3d v01, double tx, double ty)
        {
            Vector3d a = Vector3d.Lerp(ref v00, ref v01, ty);
            Vector3d b = Vector3d.Lerp(ref v10, ref v11, ty);
            return Vector3d.Lerp(a, b, tx);
        }

        protected Vector2d bilerp(ref Vector2d v00, ref Vector2d v10, ref Vector2d v11, ref Vector2d v01, double tx, double ty)
        {
            Vector2d a = Vector2d.Lerp(ref v00, ref v01, ty);
            Vector2d b = Vector2d.Lerp(ref v10, ref v11, ty);
            return Vector2d.Lerp(a, b, tx);
        }
        protected Vector2f bilerp(ref Vector2f v00, ref Vector2f v10, ref Vector2f v11, ref Vector2f v01, float tx, float ty)
        {
            Vector2f a = Vector2f.Lerp(ref v00, ref v01, ty);
            Vector2f b = Vector2f.Lerp(ref v10, ref v11, ty);
            return Vector2f.Lerp(a, b, tx);
        }

        protected Vector3i bilerp(ref Vector3i v00, ref Vector3i v10, ref Vector3i v11, ref Vector3i v01, double tx, double ty)
        {
            Vector3d a = Vector3d.Lerp((Vector3d)v00, (Vector3d)v01, ty);
            Vector3d b = Vector3d.Lerp((Vector3d)v10, (Vector3d)v11, ty);
            Vector3d c = Vector3d.Lerp(a, b, tx);
            return new Vector3i(MathUtil.ToIntSaturating(Math.Round(c.x)), MathUtil.ToIntSaturating(Math.Round(c.y)), MathUtil.ToIntSaturating(Math.Round(c.z)));
        }

        protected Vector3i lerp(ref Vector3i a, ref Vector3i b, double t)
        {
            Vector3d c = Vector3d.Lerp((Vector3d)a, (Vector3d)b, t);
            return new Vector3i(MathUtil.ToIntSaturating(Math.Round(c.x)), MathUtil.ToIntSaturating(Math.Round(c.y)), MathUtil.ToIntSaturating(Math.Round(c.z)));
        }




#if G3_USING_UNITY
        // generate unity mesh. 
        // [TODO] The left/right flip here may not work...

        static Vector3[] ToUnityVector3(VectorArray3f a, bool bFlipLR = false) {
            Vector3[] v = new Vector3[a.Count];
            float fZSign = (bFlipLR) ? -1 : 1;
            for (int i = 0; i < a.Count; ++i) {
                v[i].x = a.array[3 * i];
                v[i].y = a.array[3 * i + 1];
                v[i].z = fZSign * a.array[3 * i + 2];
            }
            return v;
        }
        static Vector3[] ToUnityVector3(VectorArray3d a, bool bFlipLR = false) {
            Vector3[] v = new Vector3[a.Count];
            float fZSign = (bFlipLR) ? -1 : 1;
            for (int i = 0; i < a.Count; ++i) {
                v[i].x = (float)a.array[3 * i];
                v[i].y = (float)a.array[3 * i + 1];
                v[i].z = fZSign * (float)a.array[3 * i + 2];
            }
            return v;
        }
        static Vector2[] ToUnityVector2(VectorArray2f a) {
            Vector2[] v = new Vector2[a.Count];
            for (int i = 0; i < a.Count; ++i) {
                v[i].x = (float)a.array[2 * i];
                v[i].y = (float)a.array[2 * i + 1];
            }
            return v;
        }

        /// <summary>
        /// copy generated mesh data into a Unity Mesh object
        /// </summary>
        public void MakeMesh(Mesh m, bool bRecalcNormals = false, bool bFlipLR = false)
        {
            m.vertices = ToUnityVector3(vertices, bFlipLR);
            if (uv != null && WantUVs)
                m.uv = ToUnityVector2(uv);
            if (normals != null && WantNormals)
                m.normals = ToUnityVector3(normals, bFlipLR);
            if ( m.vertexCount > 64000 ||  triangles.Count > 64000 )
                m.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
            m.triangles = triangles.array;
            if (bRecalcNormals)
                m.RecalculateNormals();
        }
#endif
    }








}

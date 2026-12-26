using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Mesh change for vertex deformations. Currently minimal support for initializing buffers.
    /// AppendNewVertex() can be used to accumulate modified vertices and their initial positions.
    /// Every call saves the values the vertex has at that moment. Revert() sets them back last first, so a vertex appended
    /// twice gets those of the first call.
    /// </summary>
    public class ModifyVerticesMeshChange
    {
        public DVector<int> ModifiedV;
        public DVector<Vector3d> OldPositions, NewPositions;
        public DVector<Vector3f> OldNormals, NewNormals;
        public DVector<Vector3f> OldColors, NewColors;
        public DVector<Vector2f> OldUVs, NewUVs;

        public Action<ModifyVerticesMeshChange> OnApplyF;
        public Action<ModifyVerticesMeshChange> OnRevertF;

        public ModifyVerticesMeshChange(DMesh3 mesh, MeshComponents wantComponents = MeshComponents.All)
        {
            initialize_buffers(mesh, wantComponents);
        }


        public int AppendNewVertex(DMesh3 mesh, int vid)
        {
            int idx = ModifiedV.Length;
            ModifiedV.Add(vid);
            OldPositions.Add(mesh.GetVertex(vid));
            NewPositions.Add(OldPositions[idx]);
            if (NewNormals != null) {
                OldNormals.Add(mesh.GetVertexNormal(vid));
                NewNormals.Add(OldNormals[idx]);
            }
            if (NewColors != null) {
                OldColors.Add(mesh.GetVertexColor(vid));
                NewColors.Add(OldColors[idx]);
            }
            if (NewUVs != null) {
                OldUVs.Add(mesh.GetVertexUV(vid));
                NewUVs.Add(OldUVs[idx]);
            }
            return idx;
        }

        public void Apply(DMesh3 mesh)
        {
            int N = ModifiedV.size;
            for (int i = 0; i < N; ++i) {
                int vid = ModifiedV[i];
                mesh.SetVertex(vid, NewPositions[i]);
                if (NewNormals != null)
                    mesh.SetVertexNormal(vid, NewNormals[i]);
                if (NewColors != null)
                    mesh.SetVertexColor(vid, NewColors[i]);
                if (NewUVs != null)
                    mesh.SetVertexUV(vid, NewUVs[i]);
            }
            if (OnApplyF != null)
                OnApplyF(this);
        }


        /// <summary>
        /// Set the old positions and attributes, the last entry first: of a vertex that was appended again after an Apply() the first
        /// (initial) values remain.
        /// </summary>
        public void Revert(DMesh3 mesh)
        {
            int N = ModifiedV.size;
            for (int i = N-1; i >= 0; --i) {
                int vid = ModifiedV[i];
                mesh.SetVertex(vid, OldPositions[i]);
                if (NewNormals != null)
                    mesh.SetVertexNormal(vid, OldNormals[i]);
                if (NewColors != null)
                    mesh.SetVertexColor(vid, OldColors[i]);
                if (NewUVs != null)
                    mesh.SetVertexUV(vid, OldUVs[i]);
            }
            if (OnRevertF != null)
                OnRevertF(this);
        }


        void initialize_buffers(DMesh3 mesh, MeshComponents components)
        {
            ModifiedV = new DVector<int>();
            NewPositions = new DVector<Vector3d>();
            OldPositions = new DVector<Vector3d>();
            if (mesh.HasVertexNormals && (components & MeshComponents.VertexNormals) != 0) {
                NewNormals = new DVector<Vector3f>();
                OldNormals = new DVector<Vector3f>();
            }
            if (mesh.HasVertexColors && (components & MeshComponents.VertexColors) != 0) {
                NewColors = new DVector<Vector3f>();
                OldColors = new DVector<Vector3f>();
            }
            if (mesh.HasVertexUVs && (components & MeshComponents.VertexUVs) != 0) {
                NewUVs = new DVector<Vector2f>();
                OldUVs = new DVector<Vector2f>();
            }
        }

    }








    /// <summary>
    /// Mesh change for full-mesh vertex deformations - more efficient than ModifyVerticesMeshChange.
    /// Note that this does not enforce that vertex count does not change!
    /// </summary>
    public class SetVerticesMeshChange
    {
        public DVector<double> OldPositions, NewPositions;
        public DVector<float> OldNormals, NewNormals;
        public DVector<float> OldColors, NewColors;
        public DVector<float> OldUVs, NewUVs;

        public Action<SetVerticesMeshChange> OnApplyF;
        public Action<SetVerticesMeshChange> OnRevertF;

        public SetVerticesMeshChange()
        {
        }

        public void Apply(DMesh3 mesh)
        {
            if ( NewPositions != null )
                mesh.VerticesBuffer.copy(NewPositions);
            if (mesh.HasVertexNormals && NewNormals != null)
                mesh.NormalsBuffer.copy(NewNormals);
            if (mesh.HasVertexColors&& NewColors != null)
                mesh.ColorsBuffer.copy(NewColors);
            if (mesh.HasVertexUVs && NewUVs != null)
                mesh.UVBuffer.copy(NewUVs);
            stamp(mesh, NewPositions, NewNormals, NewColors, NewUVs);
            if (OnApplyF != null)
                OnApplyF(this);
        }


        public void Revert(DMesh3 mesh)
        {
            if ( OldPositions != null )
                mesh.VerticesBuffer.copy(OldPositions);
            if (mesh.HasVertexNormals && OldNormals != null)
                mesh.NormalsBuffer.copy(OldNormals);
            if (mesh.HasVertexColors && OldColors != null)
                mesh.ColorsBuffer.copy(OldColors);
            if (mesh.HasVertexUVs && OldUVs != null)
                mesh.UVBuffer.copy(OldUVs);
            stamp(mesh, OldPositions, OldNormals, OldColors, OldUVs);
            if (OnRevertF != null)
                OnRevertF(this);
        }


        // the buffers were written past the mesh's setters: count the change, so that eg a spatial tree sees it is outdated
        static void stamp(DMesh3 mesh, DVector<double> positions, DVector<float> normals, DVector<float> colors, DVector<float> uvs)
        {
            if (positions != null || (mesh.HasVertexNormals && normals != null) || (mesh.HasVertexColors && colors != null)
                    || (mesh.HasVertexUVs && uvs != null))
                mesh.BuffersChanged(positions != null);
        }
    }












    /// <summary>
    /// Remove triangles from mesh and store necessary data to be able to reverse the change.
    /// Vertex and Triangle IDs will be restored on Revert()
    /// Currently does *not* restore the same EdgeIDs
    /// A triangle that is listed twice counts once.
    /// </summary>
    public class RemoveTrianglesMeshChange
    {
        protected DVector<int> RemovedV;
        protected DVector<Vector3d> Positions;
        protected DVector<Vector3f> Normals;
        protected DVector<Vector3f> Colors;
        protected DVector<Vector2f> UVs;

        protected DVector<int> RemovedT;
        protected DVector<Index4i> Triangles;

        public Action<IEnumerable<int>,IEnumerable<int>> OnApplyF;
        public Action<IEnumerable<int>, IEnumerable<int>> OnRevertF;

        public RemoveTrianglesMeshChange()
        {
        }


        /// <summary>
        /// Remove the triangles from mesh and record them. Ids that are no triangle, and repeated ids, are skipped. The ids are read
        /// before the first removal, so an iterator of the mesh (eg VtxTrianglesItr) can be passed.
        /// </summary>
        public void InitializeFromApply(DMesh3 mesh, IEnumerable<int> triangles)
        {
            initialize_buffers(mesh);
            bool has_groups = mesh.HasTriangleGroups;

            foreach ( int tid in new List<int>(triangles) ) { 
                if (!mesh.IsTriangle(tid))
                    continue;

                Index3i tv = mesh.GetTriangle(tid);
                bool va = save_vertex(mesh, tv.a);
                bool vb = save_vertex(mesh, tv.b);
                bool vc = save_vertex(mesh, tv.c);

                Index4i tri = new Index4i(tv.a, tv.b, tv.c,
                    has_groups ? mesh.GetTriangleGroup(tid) : DMesh3.InvalidID);
                RemovedT.Add(tid);
                Triangles.Add(tri);

                MeshResult result = mesh.RemoveTriangle(tid, true, false);
                if (result != MeshResult.Ok)
                    throw new Exception("RemoveTrianglesMeshChange.Initialize: exception in RemoveTriangle(" + tid.ToString() + "): " + result.ToString());
                Util.gDevAssert(mesh.IsVertex(tv.a) == va && mesh.IsVertex(tv.b) == vb && mesh.IsVertex(tv.c) == vc);
            }
        }



        /// <summary>
        /// Record the triangles remove_t of mesh (a repeated id once) without removing them; Apply() removes them.
        /// </summary>
        public void InitializeFromExisting(DMesh3 mesh, IEnumerable<int> remove_t)
        {
            initialize_buffers(mesh);
            bool has_groups = mesh.HasTriangleGroups;

            HashSet<int> triangles = new HashSet<int>();
            List<int> tris = new List<int>();       // in input order, each id once
            foreach (int tid in remove_t) {
                if (triangles.Add(tid))
                    tris.Add(tid);
            }
            HashSet<int> vertices = new HashSet<int>();
            IndexUtil.TrianglesToVertices(mesh, tris, vertices);
            List<int> save_v = new List<int>();
            foreach ( int vid in vertices ) {
                bool all_contained = true;
                foreach ( int tid in mesh.VtxTrianglesItr(vid) ) {
                    if (triangles.Contains(tid) == false) {
                        all_contained = false;
                        break;
                    }
                }
                if (all_contained)
                    save_v.Add(vid);
            }

            foreach (int vid in save_v) {
                save_vertex(mesh, vid, true);
            }

            foreach (int tid in tris) {
                Util.gDevAssert(mesh.IsTriangle(tid));
                Index3i tv = mesh.GetTriangle(tid);
                Index4i tri = new Index4i(tv.a, tv.b, tv.c,
                    has_groups ? mesh.GetTriangleGroup(tid) : DMesh3.InvalidID);
                RemovedT.Add(tid);
                Triangles.Add(tri);
            }
        }



        public void Apply(DMesh3 mesh)
        {
            int N = RemovedT.size;
            for ( int i = 0; i< N; ++i) {
                int tid = RemovedT[i];
                MeshResult result = mesh.RemoveTriangle(RemovedT[i], true, false);
                if (result != MeshResult.Ok)
                    throw new Exception("RemoveTrianglesMeshChange.Apply: error in RemoveTriangle(" + tid.ToString() + "): " + result.ToString());
            }

            if ( OnApplyF != null )
                OnApplyF(RemovedV, RemovedT);
        }


        public void Revert(DMesh3 mesh)
        {
            int NV = RemovedV.size;
            if (NV > 0) {
                NewVertexInfo vinfo = new NewVertexInfo(Positions[0]);
                mesh.BeginUnsafeVerticesInsert();
                for (int i = 0; i < NV; ++i) {
                    int vid = RemovedV[i];
                    vinfo.v = Positions[i];
                    if (Normals != null) { vinfo.bHaveN = true; vinfo.n = Normals[i]; }
                    if (Colors != null) { vinfo.bHaveC = true; vinfo.c = Colors[i]; }
                    if (UVs != null) { vinfo.bHaveUV = true; vinfo.uv = UVs[i]; }
                    MeshResult result = mesh.InsertVertex(vid, ref vinfo, true);
                    if (result != MeshResult.Ok)
                        throw new Exception("RemoveTrianglesMeshChange.Revert: error in InsertVertex(" + vid.ToString() + "): " + result.ToString());
                }
                mesh.EndUnsafeVerticesInsert();
            }

            int NT = RemovedT.size;
            if (NT > 0) {
                mesh.BeginUnsafeTrianglesInsert();
                for (int i = 0; i < NT; ++i) {
                    int tid = RemovedT[i];
                    Index4i tdata = Triangles[i];
                    Index3i tri = new Index3i(tdata.a, tdata.b, tdata.c);
                    MeshResult result = mesh.InsertTriangle(tid, tri, tdata.d, true);
                    if (result != MeshResult.Ok)
                        throw new Exception("RemoveTrianglesMeshChange.Revert: error in InsertTriangle(" + tid.ToString() + "): " + result.ToString());
                }
                mesh.EndUnsafeTrianglesInsert();
            }

            if (OnRevertF != null)
                OnRevertF(RemovedV, RemovedT);
        }




        bool save_vertex(DMesh3 mesh, int vid, bool force = false)
        {
            if ( force || mesh.VerticesRefCounts.refCount(vid) == 2 ) {
                RemovedV.Add(vid);
                Positions.Add(mesh.GetVertex(vid));
                if (Normals != null)
                    Normals.Add(mesh.GetVertexNormal(vid));
                if (Colors != null)
                    Colors.Add(mesh.GetVertexColor(vid));
                if (UVs != null)
                    UVs.Add(mesh.GetVertexUV(vid));
                return false;
            }
            return true;
        }


        void initialize_buffers(DMesh3 mesh)
        {
            RemovedV = new DVector<int>();
            Positions = new DVector<Vector3d>();
            Normals = null; Colors = null; UVs = null;      // (from an earlier use on another mesh)
            if (mesh.HasVertexNormals)
                Normals = new DVector<Vector3f>();
            if (mesh.HasVertexColors)
                Colors = new DVector<Vector3f>();
            if (mesh.HasVertexUVs)
                UVs = new DVector<Vector2f>();

            RemovedT = new DVector<int>();
            Triangles = new DVector<Index4i>();
        }

    }








    /// <summary>
    /// Add triangles from mesh and store necessary data to be able to reverse the change.
    /// Vertex and Triangle IDs will be restored on Revert()
    /// Currently does *not* restore the same EdgeIDs
    /// Revert() removes the listed triangles and the listed vertices, and no other vertex. A listed vertex that another
    /// triangle still uses stays.
    /// </summary>
    public class AddTrianglesMeshChange
    {
        protected DVector<int> AddedV;
        protected DVector<Vector3d> Positions;
        protected DVector<Vector3f> Normals;
        protected DVector<Vector3f> Colors;
        protected DVector<Vector2f> UVs;

        protected DVector<int> AddedT;
        protected DVector<Index4i> Triangles;

        public Action<IEnumerable<int>, IEnumerable<int>> OnApplyF;
        public Action<IEnumerable<int>, IEnumerable<int>> OnRevertF;


        public AddTrianglesMeshChange()
        {
        }


        /// <summary>
        /// Record the vertices added_v and the triangles added_t, which have just been added to mesh (a repeated id once). added_v must name
        /// every added vertex: Revert() removes exactly these, and keeps a vertex that is not in the list (null: no vertex was added).
        /// </summary>
        public void InitializeFromExisting(DMesh3 mesh, IEnumerable<int> added_v, IEnumerable<int> added_t)
        {
            initialize_buffers(mesh);
            bool has_groups = mesh.HasTriangleGroups;

            if (added_v != null) {
                HashSet<int> seen_v = new HashSet<int>();
                foreach (int vid in added_v) {
                    if (seen_v.Add(vid) == false)
                        continue;
                    Util.gDevAssert(mesh.IsVertex(vid));
                    append_vertex(mesh, vid);
                }
            }

            HashSet<int> seen_t = new HashSet<int>();
            foreach (int tid in added_t) {
                if (seen_t.Add(tid) == false)
                    continue;
                Util.gDevAssert(mesh.IsTriangle(tid));

                Index3i tv = mesh.GetTriangle(tid);
                Index4i tri = new Index4i(tv.a, tv.b, tv.c,
                    has_groups ? mesh.GetTriangleGroup(tid) : DMesh3.InvalidID);
                AddedT.Add(tid);
                Triangles.Add(tri);
            }
        }


        public void Apply(DMesh3 mesh)
        {
            int NV = AddedV.size;
            if (NV > 0) {
                NewVertexInfo vinfo = new NewVertexInfo(Positions[0]);
                mesh.BeginUnsafeVerticesInsert();
                for (int i = 0; i < NV; ++i) {
                    int vid = AddedV[i];
                    vinfo.v = Positions[i];
                    if (Normals != null) { vinfo.bHaveN = true; vinfo.n = Normals[i]; }
                    if (Colors != null) { vinfo.bHaveC = true; vinfo.c = Colors[i]; }
                    if (UVs != null) { vinfo.bHaveUV = true; vinfo.uv = UVs[i]; }
                    MeshResult result = mesh.InsertVertex(vid, ref vinfo, true);
                    if (result != MeshResult.Ok)
                        throw new Exception("AddTrianglesMeshChange.Apply: error in InsertVertex(" + vid.ToString() + "): " + result.ToString());
                }
                mesh.EndUnsafeVerticesInsert();
            }

            int NT = AddedT.size;
            if (NT > 0) {
                mesh.BeginUnsafeTrianglesInsert();
                for (int i = 0; i < NT; ++i) {
                    int tid = AddedT[i];
                    Index4i tdata = Triangles[i];
                    Index3i tri = new Index3i(tdata.a, tdata.b, tdata.c);
                    MeshResult result = mesh.InsertTriangle(tid, tri, tdata.d, true);
                    if (result != MeshResult.Ok)
                        throw new Exception("AddTrianglesMeshChange.Apply: error in InsertTriangle(" + tid.ToString() + "): " + result.ToString());
                }
                mesh.EndUnsafeTrianglesInsert();
            }

            if (OnApplyF != null)
                OnApplyF(AddedV, AddedT);
        }


        /// <summary>
        /// Remove the added triangles, then the added vertices. Other vertices stay, also if no triangle is left at them. An added vertex
        /// that another triangle uses (one added later and not recorded here) stays, too. The record knows ids only: if an added vertex was
        /// removed and its id given to a new vertex since then, that one is removed.
        /// </summary>
        public void Revert(DMesh3 mesh)
        {
            HashSet<int> added = new HashSet<int>(AddedV);
            int N = AddedT.size;
            for (int i = 0; i < N; ++i) {
                int tid = AddedT[i];
                Index3i tv = mesh.IsTriangle(tid) ? mesh.GetTriangle(tid) : Index3i.Max;
                MeshResult result = mesh.RemoveTriangle(tid, false, false);
                if (result != MeshResult.Ok)
                    throw new Exception("AddTrianglesMeshChange.Revert: error in RemoveTriangle(" + tid.ToString() + "): " + result.ToString());
                // (each vertex right after its last triangle: the order in which the ids are freed is the order in which the mesh uses them again)
                for (int j = 0; j < 3; ++j) {
                    if (added.Contains(tv[j]))
                        remove_unused_vertex(mesh, tv[j]);
                }
            }
            foreach (int vid in AddedV)
                remove_unused_vertex(mesh, vid);

            if ( OnRevertF != null )
                OnRevertF(AddedV, AddedT);
        }


        // (a vertex that is already gone, eg with a later triangle that was removed again, stays gone)
        static void remove_unused_vertex(DMesh3 mesh, int vid)
        {
            if (mesh.IsVertex(vid) == false || mesh.VerticesRefCounts.refCount(vid) > 1)
                return;
            MeshResult result = mesh.RemoveVertex(vid, false, false);
            if (result != MeshResult.Ok)
                throw new Exception("AddTrianglesMeshChange.Revert: error in RemoveVertex(" + vid.ToString() + "): " + result.ToString());
        }


        void append_vertex(DMesh3 mesh, int vid)
        {
            AddedV.Add(vid);
            Positions.Add(mesh.GetVertex(vid));
            if (Normals != null)
                Normals.Add(mesh.GetVertexNormal(vid));
            if (Colors != null)
                Colors.Add(mesh.GetVertexColor(vid));
            if (UVs != null)
                UVs.Add(mesh.GetVertexUV(vid));
        }


        void initialize_buffers(DMesh3 mesh)
        {
            AddedV = new DVector<int>();
            Positions = new DVector<Vector3d>();
            Normals = null; Colors = null; UVs = null;      // (from an earlier use on another mesh)
            if (mesh.HasVertexNormals)
                Normals = new DVector<Vector3f>();
            if (mesh.HasVertexColors)
                Colors = new DVector<Vector3f>();
            if (mesh.HasVertexUVs)
                UVs = new DVector<Vector2f>();

            AddedT = new DVector<int>();
            Triangles = new DVector<Index4i>();
        }

    }




}

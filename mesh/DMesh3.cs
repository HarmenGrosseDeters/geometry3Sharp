using System;
using System.Collections;
using System.Collections.ObjectModel;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;

// DMesh3: this file holds the fields, constructors, copying, counts and the building of a mesh (appending and inserting). Further parts:
//   DMesh3_access.cs: reading and writing vertices, triangles and edges, and the geometry of a triangle
//   DMesh3_queries.cs: iterators, finding edges and triangles, and the one-ring of a vertex
//   DMesh3_properties.cs: boundary and group tests, bowties, bounds, closedness, winding number, metadata and the raw buffers
//   DMesh3_compact.cs: compact copies, compacting in place and rebuilding the topology
namespace g3
{
    public enum MeshResult
    {
        Ok = 0,
        Failed_NotAVertex = 1,
        Failed_NotATriangle = 2,
        Failed_NotAnEdge = 3,

        Failed_BrokenTopology = 10,
        Failed_HitValenceLimit = 11,

        Failed_IsBoundaryEdge = 20,
        Failed_FlippedEdgeExists = 21,
        Failed_IsBowtieVertex = 22,
        Failed_InvalidNeighbourhood = 23,       // these are all failures for CollapseEdge
        Failed_FoundDuplicateTriangle = 24,
        Failed_CollapseTetrahedron = 25,
        Failed_CollapseTriangle = 26,
		Failed_NotABoundaryEdge = 27,
		Failed_SameOrientation = 28,

        Failed_WouldCreateBowtie = 30,
        Failed_VertexAlreadyExists = 31,
        Failed_CannotAllocateVertex = 32,

        Failed_WouldCreateNonmanifoldEdge = 50,
        Failed_TriangleAlreadyExists = 51,
        Failed_CannotAllocateTriangle = 52

    };


    [Flags]
    public enum MeshComponents
    {
        None = 0,
        VertexNormals = 1,
        VertexColors = 2,
        VertexUVs = 4,
        FaceGroups = 8,
        All = VertexNormals | VertexColors | VertexUVs | FaceGroups
    }

    [Flags]
    public enum MeshHints
    {
        None = 0,
        IsCompact = 1
    }


	//
	// DMesh3 is a dynamic triangle mesh class. The mesh has has connectivity, 
	//  is an indexed mesh, and allows for gaps in the index space.
	//
	// internally, all data is stored in POD-type buffers, except for the vertex->edge
	// links, which are stored as List<int>'s. The arrays of POD data are stored in
	// DVector's, so they grow in chunks, which is relatively efficient. The actual
	// blocks are arrays, so they can be efficiently mem-copied into larger buffers
	// if necessary.
	//
	// Reference counts for verts/tris/edges are stored as separate RefCountVector
	// instances. 
	//
	// Vertices are stored as doubles, although this should be easily changed
	// if necessary, as the internal data structure is not exposed
	//
	// Per-vertex Vertex Normals, Colors, and UVs are optional and stored as floats.
	//
	// For each vertex, vertex_edges[i] is the unordered list of connected edges. The
	// elements of the list are indices into the edges list.
	// This list is unsorted but can be traversed in-order (ie cw/ccw) at some additional cost. 
	//
	// Triangles are stored as 3 ints, with optionally a per-triangle integer group id.
	//
	// The edges of a triangle are similarly stored as 3 ints, in triangle_edes. If the 
	// triangle is [v1,v2,v3], then the triangle edges [e1,e2,e3] are 
	// e1=edge(v1,v2), e2=edge(v2,v3), e3=edge(v3,v1), where the e# are indexes into edges.
	//
	// Edges are stored as tuples of 4 ints. If the edge is between v1 and v2, with neighbour
	// tris t1 and t2, then the edge is [min(v1,v2), max(v1,v2), t1, t2]. For a boundary
	// edge, t2 is InvalidID. t1 is never InvalidID.
	//
	// Most of the class assumes that the mesh is manifold. Many functions will
	// work if the topology is non-manifold, but behavior of operators like Split/Flip/Collapse
	// edge is untested. 
	//
	// The function CheckValidity() does extensive sanity checking on the mesh data structure.
	// Use this to test your code, both for mesh construction and editing!!
	// 
    //
    // TODO:
    //  - DVector w/ 'stride' option, so that we can guarantee that tuples are in single block.
    //    The can have custom accessor that looks up entire tuple
    /// <summary>
    /// Dynamic indexed triangle mesh with full connectivity (vertices, edges, triangles and their adjacency),
    /// the main mesh type of geometry3Sharp. Supports optional per-vertex normals, colors and UVs and
    /// per-triangle group IDs, and local editing (SplitEdge, CollapseEdge, FlipEdge, RemoveTriangle, ...).
    ///
    /// IDs are stable: removing elements leaves gaps, so always iterate with VertexIndices() / TriangleIndices()
    /// (or Vertices() / Triangles()), and use MaxVertexID / MaxTriangleID only to size arrays; VertexCount and
    /// TriangleCount are the numbers of live elements. Check IsCompact, or copy with new DMesh3(mesh, true) to
    /// remove the gaps.
    ///
    /// Topology is kept manifold at edges: AppendTriangle refuses a triangle that would give an edge more than two
    /// triangles (returns NonManifoldID); bowtie vertices are allowed. Triangles are [a,b,c] counter-clockwise seen from
    /// the side the normal points to. Timestamp / ShapeTimestamp change on every edit and are used by caches such as
    /// DMeshAABBTree3. Not thread-safe for concurrent modification.
    /// Use CheckValidity() to test the internal consistency after construction or editing.
    /// </summary>
    public partial class DMesh3 : IDeformableMesh
    {
        public const int InvalidID = -1;
        public const int NonManifoldID = -2;


        public static readonly Vector3d InvalidVertex = new Vector3d(Double.MaxValue, 0, 0);
        public static readonly Index3i InvalidTriangle = new Index3i(InvalidID, InvalidID, InvalidID);
        public static readonly Index2i InvalidEdge = new Index2i(InvalidID, InvalidID);


        RefCountVector vertices_refcount;
        DVector<double> vertices;
		DVector<float> normals;
		DVector<float> colors;
		DVector<float> uv;

        // [TODO] this is optional if we only want to use this class as an iterable mesh-with-nbrs
        //   make it optional with a flag? (however find_edge depends on it...)
        SmallListSet vertex_edges;

        RefCountVector triangles_refcount;
        DVector<int> triangles;
        DVector<int> triangle_edges;
		DVector<int> triangle_groups;

        RefCountVector edges_refcount;
        DVector<int> edges;

        int timestamp = 0;
        int shape_timestamp = 0;

        int max_group_id = 0;


        /// <summary>
        /// Support attaching arbitrary data to mesh. 
        /// Note that metadata is currently **NOT** copied when copying a mesh.
        /// </summary>
        Dictionary<string, object> Metadata = null;


        /// <summary>
        /// Create an empty mesh. Note that per-vertex normals are enabled by default (initialized to +Y for new vertices
        /// unless given); colors, UVs and triangle groups are off by default.
        /// </summary>
        public DMesh3(bool bWantNormals = true, bool bWantColors = false, bool bWantUVs = false, bool bWantTriGroups = false)
        {
            vertices = new DVector<double>();
			if ( bWantNormals)
				normals = new DVector<float>();
			if ( bWantColors )
				colors = new DVector<float>();
			if ( bWantUVs )
				uv = new DVector<float>();

            vertex_edges = new SmallListSet();

            vertices_refcount = new RefCountVector();

            triangles = new DVector<int>();
            triangle_edges = new DVector<int>();
            triangles_refcount = new RefCountVector();
			if ( bWantTriGroups )
				triangle_groups = new DVector<int>();
            max_group_id = 0;

            edges = new DVector<int>();
            edges_refcount = new RefCountVector();
        }
        public DMesh3(MeshComponents flags) : 
            this( (flags & MeshComponents.VertexNormals) != 0,  (flags & MeshComponents.VertexColors) != 0,
                  (flags & MeshComponents.VertexUVs) != 0,      (flags & MeshComponents.FaceGroups) != 0 )
        {
        }

        /// <summary>
        /// Create a copy of mesh copy. If bCompact is true the copy has no gaps in its vertex/triangle IDs
        /// (IDs may change, see CompactCopy); otherwise IDs are preserved.
        /// Normals/colors/uvs will only be copied if they exist (and are wanted). Metadata is not copied.
        /// Triangle groups are always copied if they exist, also by the constructors with MeshComponents flags without FaceGroups
        /// (DiscardTriangleGroups removes them).
        /// </summary>
        public DMesh3(DMesh3 copy, bool bCompact = false, bool bWantNormals = true, bool bWantColors = true, bool bWantUVs = true)
        {
            if (bCompact)
                CompactCopy(copy, bWantNormals, bWantColors, bWantUVs);
            else
                Copy(copy, bWantNormals, bWantColors, bWantUVs);
        }
        public DMesh3(DMesh3 copy, bool bCompact, MeshComponents flags) : 
            this(copy, bCompact, (flags & MeshComponents.VertexNormals) != 0,  (flags & MeshComponents.VertexColors) != 0,
                  (flags & MeshComponents.VertexUVs) != 0 )
        {
        }


        public DMesh3(IMesh copy, MeshHints hints, bool bWantNormals = true, bool bWantColors = true, bool bWantUVs = true)
        {
            Copy(copy, hints, bWantNormals, bWantColors, bWantUVs);
        }
        public DMesh3(IMesh copy, MeshHints hints, MeshComponents flags) : 
            this(copy, hints, (flags & MeshComponents.VertexNormals) != 0,  (flags & MeshComponents.VertexColors) != 0,
                  (flags & MeshComponents.VertexUVs) != 0 )
        {
        }


        public void Copy(DMesh3 copy, bool bNormals = true, bool bColors = true, bool bUVs = true)
        {
            vertices = new DVector<double>(copy.vertices);

            normals = (bNormals && copy.normals != null) ? new DVector<float>(copy.normals) : null;
            NormalsLeftOut = bNormals && copy.NormalsLeftOut;
            colors = (bColors && copy.colors != null) ? new DVector<float>(copy.colors) : null;
            uv = (bUVs && copy.uv != null) ? new DVector<float>(copy.uv) : null;

            vertices_refcount = new RefCountVector(copy.vertices_refcount);

            vertex_edges = new SmallListSet(copy.vertex_edges);

            triangles = new DVector<int>(copy.triangles);
            triangle_edges = new DVector<int>(copy.triangle_edges);
            triangles_refcount = new RefCountVector(copy.triangles_refcount);
            triangle_groups = (copy.triangle_groups != null) ? new DVector<int>(copy.triangle_groups) : null;
            max_group_id = copy.max_group_id;

            edges = new DVector<int>(copy.edges);
            edges_refcount = new RefCountVector(copy.edges_refcount);

            updateTimeStamp(true);      // cached bounds etc. belong to the old contents
        }


        internal void ReserveCapacity(int vertexCap, int triangleCap, int edgeCap = -1, bool exact = true)
        {
            if (edgeCap < 0 && triangleCap > 0) {
                long est = ((long)triangleCap * 3 + 1) / 2 + 16;
                edgeCap = (int)Math.Min(DVector<int>.MaxArrayLength / 4, est);
            }
            bool expectEdges = triangleCap > 0 || edgeCap > 0;

            if (vertexCap > 0) {
                long v3 = (long)vertexCap * 3;
                if (v3 <= DVector<double>.MaxArrayLength) {
                    if (exact) {
                        vertices.Reserve((int)v3);
                        if (normals != null) normals.Reserve((int)v3);
                        if (colors != null) colors.Reserve((int)v3);
                        if (uv != null) uv.Reserve(vertexCap * 2);
                        vertices_refcount.Reserve(vertexCap);
                        vertex_edges.Reserve(vertexCap, reserveBlocks: expectEdges);
                    } else {
                        vertices.EnsureCapacity((int)v3);
                        if (normals != null) normals.EnsureCapacity((int)v3);
                        if (colors != null) colors.EnsureCapacity((int)v3);
                        if (uv != null) uv.EnsureCapacity(vertexCap * 2);
                        vertices_refcount.EnsureCapacity(vertexCap);
                        vertex_edges.EnsureCapacity(vertexCap, reserveBlocks: expectEdges);
                    }
                }
            }
            if (triangleCap > 0) {
                long t3 = (long)triangleCap * 3;
                if (t3 <= DVector<int>.MaxArrayLength) {
                    if (exact) {
                        triangles.Reserve((int)t3);
                        triangle_edges.Reserve((int)t3);
                        triangles_refcount.Reserve(triangleCap);
                        if (triangle_groups != null) triangle_groups.Reserve(triangleCap);
                    } else {
                        triangles.EnsureCapacity((int)t3);
                        triangle_edges.EnsureCapacity((int)t3);
                        triangles_refcount.EnsureCapacity(triangleCap);
                        if (triangle_groups != null) triangle_groups.EnsureCapacity(triangleCap);
                    }
                }
            }
            if (edgeCap > 0) {
                long e4 = (long)edgeCap * 4;
                if (e4 <= DVector<int>.MaxArrayLength) {
                    if (exact) {
                        edges.Reserve((int)e4);
                        edges_refcount.Reserve(edgeCap);
                    } else {
                        edges.EnsureCapacity((int)e4);
                        edges_refcount.EnsureCapacity(edgeCap);
                    }
                }
            }
        }

        /// <summary>
        /// Copy IMesh into this mesh. Currently always compacts.
        /// [TODO] if we get dense hint, we could be smarter w/ vertex map, etc
        /// A triangle that would give a vertex more than 32,766 triangles (its count is a short) is not appended: AppendTriangle refuses it, and this copy,
        /// like the other loops that append triangles one by one, does not report that (the result then has fewer triangles than the source).
        /// </summary>
        public CompactInfo Copy(IMesh copy, MeshHints hints, bool bNormals = true, bool bColors = true, bool bUVs = true)
        {
            if (copy == this)
                copy = new DMesh3(this);        // the arrays are replaced below, before they are read

            vertices = new DVector<double>();
            vertex_edges = new SmallListSet();
            vertices_refcount = new RefCountVector();
            triangles = new DVector<int>();
            triangle_edges = new DVector<int>();
            triangles_refcount = new RefCountVector();
            edges = new DVector<int>();
            edges_refcount = new RefCountVector();
            max_group_id = 0;

            normals = (bNormals && copy.HasVertexNormals) ? new DVector<float>() : null;
            NormalsLeftOut = bNormals && copy is DMesh3 source && source.NormalsLeftOut;
            colors = (bColors && copy.HasVertexColors) ? new DVector<float>() : null;
            uv = (bUVs && copy.HasVertexUVs) ? new DVector<float>() : null;
            triangle_groups = (copy.HasTriangleGroups) ? new DVector<int>() : null;

            ReserveCapacity(copy.VertexCount, copy.TriangleCount, copy is DMesh3 dm ? dm.EdgeCount : -1);

            // [TODO] if we knew some of these were dense we could copy directly...

            NewVertexInfo vinfo = new NewVertexInfo();
            int[] mapV = new_vertex_map(copy.MaxVertexID);
            foreach (int vid in copy.VertexIndices()) {
                vinfo = copy.GetVertexAll(vid);
                mapV[vid] = AppendVertex(vinfo);
            }

            // [TODO] would be much faster to explicitly copy triangle & edge data structures!!

            foreach (int tid in copy.TriangleIndices()) {
                Index3i t = copy.GetTriangle(tid);
                t.a = mapV[t.a]; t.b = mapV[t.b]; t.c = mapV[t.c];
                int g = (copy.HasTriangleGroups) ? copy.GetTriangleGroup(tid) : InvalidID;
                AppendTriangle(t, g);
                max_group_id = Math.Max(max_group_id, g + 1);
            }

            updateTimeStamp(true);      // (the appends count, but a source without vertices has none)

            return new CompactInfo() {
                MapV = new IndexMap(mapV, mapV.Length)
            };
        }




        // for code that writes into the vertex buffers itself
        internal void BuffersChanged(bool bShapeChange) {
            updateTimeStamp(bShapeChange);
        }

		void updateTimeStamp(bool bShapeChange) {
            timestamp++;
            if (bShapeChange)
                shape_timestamp++;
		}

        /// <summary>
        /// Timestamp is incremented any time any change is made to the mesh
        /// </summary>
        public int Timestamp {
            get { return timestamp; }
        }

        /// <summary>
        /// ShapeTimestamp is incremented any time any vertex position is changed or the mesh topology is modified
        /// </summary>
        public int ShapeTimestamp {
            get { return shape_timestamp; }
        }


        // IMesh impl

        public int VertexCount {
            get { return vertices_refcount.count; }
        }
        public int TriangleCount {
            get { return triangles_refcount.count; }
        }
		public int EdgeCount {
			get { return edges_refcount.count; }
		}

        // these values are (max_used+1), ie so an iteration should be < MaxTriangleID, not <=
		public int MaxVertexID {
			get { return vertices_refcount.max_index; }
		}
		public int MaxTriangleID {
			get { return triangles_refcount.max_index; }
		}
		public int MaxEdgeID {
			get { return edges_refcount.max_index; }
		}
        public int MaxGroupID {
            get { return max_group_id; }
        }

        public bool HasVertexColors { get { return colors != null; } }
        public bool HasVertexNormals { get { return normals != null; } }
        public bool HasVertexUVs { get { return uv != null; } }
		public bool HasTriangleGroups { get { return triangle_groups != null; } }

        public MeshComponents Components {
            get {
                MeshComponents c = 0;
                if (normals != null) c |= MeshComponents.VertexNormals;
                if (colors != null) c |= MeshComponents.VertexColors;
                if (uv != null) c |= MeshComponents.VertexUVs;
                if (triangle_groups != null) c |= MeshComponents.FaceGroups;
                return c;
            }
        }


        // mesh-building


        /// <summary>
        /// Append new vertex at position, returns new vid. The vertex is isolated until a triangle uses it.
        /// If the mesh has normals/colors/UVs, they are set to defaults (normal +Y, color white, uv zero).
        /// </summary>
        public int AppendVertex(Vector3d v) {
            return AppendVertex(new NewVertexInfo() {
                v = v, bHaveC = false, bHaveUV = false, bHaveN = false
            });
        }

        /// <summary>
        /// Append new vertex at position and other fields, returns new vid
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public int AppendVertex(ref NewVertexInfo info)
        {
            int vid = vertices_refcount.allocate();
			int i = 3*vid;
            vertices.insert(info.v[2], i + 2);
            vertices.insert(info.v[1], i + 1);
            vertices.insert(info.v[0], i);

			if ( normals != null ) {
				Vector3f n = (info.bHaveN) ? info.n : Vector3f.AxisY;
				normals.insert(n[2], i + 2);
				normals.insert(n[1], i + 1);
				normals.insert(n[0], i);
			}

			if ( colors != null ) {
				Vector3f c = (info.bHaveC) ? info.c : Vector3f.One;
				colors.insert(c[2], i + 2);
				colors.insert(c[1], i + 1);
				colors.insert(c[0], i);
			}

			if ( uv != null ) {
				Vector2f u = (info.bHaveUV) ? info.uv : Vector2f.Zero;
				int j = 2*vid;
				uv.insert(u[1], j + 1);
				uv.insert(u[0], j);
			}

            allocate_edges_list(vid);

            updateTimeStamp(true);
            return vid;
        }
        public int AppendVertex(NewVertexInfo info) {
            return AppendVertex(ref info);
        }

        /// <summary>
        /// copy vertex fromVID from existing source mesh, returns new vid
        /// </summary>
        public int AppendVertex(DMesh3 from, int fromVID)
        {
            int bi = 3 * fromVID;

            int vid = vertices_refcount.allocate();
			int i = 3*vid;
            vertices.insert(from.vertices[bi+2], i + 2);
            vertices.insert(from.vertices[bi+1], i + 1);
            vertices.insert(from.vertices[bi], i);
			if ( normals != null ) {
                if (from.normals != null) {
                    normals.insert(from.normals[bi + 2], i + 2);
                    normals.insert(from.normals[bi + 1], i + 1);
                    normals.insert(from.normals[bi], i);
                } else {
                    normals.insert(0, i + 2);
                    normals.insert(1, i + 1);       // y-up
                    normals.insert(0, i);
                }
			}

			if ( colors != null ) {
                if (from.colors != null) {
                    colors.insert(from.colors[bi + 2], i + 2);
                    colors.insert(from.colors[bi + 1], i + 1);
                    colors.insert(from.colors[bi], i);
                } else {
                    colors.insert(1, i + 2);
                    colors.insert(1, i + 1);       // white
                    colors.insert(1, i);
                }
			}

			if ( uv != null ) {
				int j = 2*vid;
                if (from.uv != null) {
                    int bj = 2 * fromVID;
                    uv.insert(from.uv[bj + 1], j + 1);
                    uv.insert(from.uv[bj], j);
                } else {
                    uv.insert(0, j + 1);
                    uv.insert(0, j);
                }
			}

            allocate_edges_list(vid);

            updateTimeStamp(true);
            return vid;
        }



        /// <summary>
        /// insert vertex at given index, assuming it is unused
        /// If bUnsafe, we use fast id allocation that does not update free list.
        /// You should only be using this between BeginUnsafeVerticesInsert() / EndUnsafeVerticesInsert() calls
        /// </summary>
        public MeshResult InsertVertex(int vid, ref NewVertexInfo info, bool bUnsafe = false)
        {
            if (vertices_refcount.isValid(vid))
                return MeshResult.Failed_VertexAlreadyExists;

            bool bOK = (bUnsafe) ? vertices_refcount.allocate_at_unsafe(vid) :
                                   vertices_refcount.allocate_at(vid);
            if (bOK == false)
                return MeshResult.Failed_CannotAllocateVertex;

            int i = 3 * vid;
            vertices.insert(info.v[2], i + 2);
            vertices.insert(info.v[1], i + 1);
            vertices.insert(info.v[0], i);

            if (normals != null) {
                Vector3f n = (info.bHaveN) ? info.n : Vector3f.AxisY;
                normals.insert(n[2], i + 2);
                normals.insert(n[1], i + 1);
                normals.insert(n[0], i);
            }

            if (colors != null) {
                Vector3f c = (info.bHaveC) ? info.c : Vector3f.One;
                colors.insert(c[2], i + 2);
                colors.insert(c[1], i + 1);
                colors.insert(c[0], i);
            }

            if (uv != null) {
                Vector2f u = (info.bHaveUV) ? info.uv : Vector2f.Zero;
                int j = 2 * vid;
                uv.insert(u[1], j + 1);
                uv.insert(u[0], j);
            }

            allocate_edges_list(vid);

            updateTimeStamp(true);
            return MeshResult.Ok;
        }
        public MeshResult InsertVertex(int vid, NewVertexInfo info) {
            return InsertVertex(vid, ref info);
        }


        /// <summary>
        /// A vertex count is a short (the count of RefCountVector, part of the 1.0.324 API: 1 for the vertex and 1 for each triangle at it), so a vertex has
        /// at most 32,766 triangles. True if the count of vertex vid can take <paramref name="add"/> more without passing short.MaxValue (it would wrap, and the vertex
        /// would no longer be one). The operations that add triangles to a vertex check it before they change anything and refuse (MeshResult
        /// Failed_HitValenceLimit, InvalidID from AppendTriangle).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal bool vertex_refs_fit(int vid, int add)
        {
            return vertices_refcount.rawRefCount(vid) + add <= short.MaxValue;
        }

        public virtual void BeginUnsafeVerticesInsert() {
            // do nothing...
        }
        public virtual void EndUnsafeVerticesInsert() {
            vertices_refcount.rebuild_free_list();
        }



        /// <summary>
        /// Append triangle (v0,v1,v2) with optional group ID, see AppendTriangle(Index3i, int).
        /// </summary>
        public int AppendTriangle(int v0, int v1, int v2, int gid = -1) {
            return AppendTriangle(new Index3i(v0, v1, v2), gid);
        }
        /// <summary>
        /// Append triangle tv (vertex IDs, counter-clockwise when seen from the front) with optional group ID gid
        /// (stored only if triangle groups are enabled). Returns the new triangle ID, or an error code instead of
        /// throwing: InvalidID if a vertex does not exist, two vertices are equal or a vertex already has 32,766 triangles (a vertex count is a short), NonManifoldID if an edge
        /// of the triangle already has two triangles. Check the result (tid &gt;= 0).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public int AppendTriangle(Index3i tv, int gid = -1) {
            if (IsVertex(tv[0]) == false || IsVertex(tv[1]) == false || IsVertex(tv[2]) == false) {
                Util.gDevAssert(false);
                return InvalidID;
            }
            if (tv[0] == tv[1] || tv[0] == tv[2] || tv[1] == tv[2]) {
                Util.gDevAssert(false);
                return InvalidID;
            }

            // a vertex count is a short: refuse a triangle that would take a vertex past its limit, with the mesh as it is
            if (vertex_refs_fit(tv[0], 1) == false || vertex_refs_fit(tv[1], 1) == false || vertex_refs_fit(tv[2], 1) == false)
                return InvalidID;

            // look up edges. if any already have two triangles, this would 
            // create non-manifold geometry and so we do not allow it
            int e0 = find_edge(tv[0], tv[1]);
            int e1 = find_edge(tv[1], tv[2]);
            int e2 = find_edge(tv[2], tv[0]);
            if ((e0 != InvalidID && IsBoundaryEdge(e0) == false)
                 || (e1 != InvalidID && IsBoundaryEdge(e1) == false)
                 || (e2 != InvalidID && IsBoundaryEdge(e2) == false)) {
                return NonManifoldID;
            }

            // now safe to insert triangle
            int tid = triangles_refcount.allocate();
			int i = 3*tid;
            triangles.insert(tv[2], i + 2);
            triangles.insert(tv[1], i + 1);
            triangles.insert(tv[0], i);
            if (triangle_groups != null) {
                triangle_groups.insert(gid, tid);
                max_group_id = Math.Max(max_group_id, gid+1);
            }

            // increment ref counts and update/create edges
            vertices_refcount.increment(tv[0]);
            vertices_refcount.increment(tv[1]);
            vertices_refcount.increment(tv[2]);

            add_tri_edge(tid, tv[0], tv[1], 0, e0);
            add_tri_edge(tid, tv[1], tv[2], 1, e1);
            add_tri_edge(tid, tv[2], tv[0], 2, e2);

            updateTimeStamp(true);
            return tid;
        }
        // helper fn for above, just makes code cleaner
        void add_tri_edge(int tid, int v0, int v1, int j, int eid)
        {
            if (eid != InvalidID) {
                edges[4 * eid + 3] = tid;
                triangle_edges.insert(eid, 3 * tid + j);
            } else
                triangle_edges.insert(add_edge(v0, v1, tid), 3 * tid + j);
        }





        /// <summary>
        /// Insert triangle at given index, assuming it is unused. Returns Failed_HitValenceLimit if a vertex would get more than 32,766 triangles (its count is a short): the mesh is then unchanged.
        ///
        /// If bUnsafe, we use fast id allocation that does not update free list.
        /// You should only be using this between BeginUnsafeTrianglesInsert() / EndUnsafeTrianglesInsert() calls
        /// </summary>
        public MeshResult InsertTriangle(int tid, Index3i tv, int gid = -1, bool bUnsafe = false)
        {
            if (triangles_refcount.isValid(tid))
                return MeshResult.Failed_TriangleAlreadyExists;

            if (IsVertex(tv[0]) == false || IsVertex(tv[1]) == false || IsVertex(tv[2]) == false) {
                Util.gDevAssert(false);
                return MeshResult.Failed_NotAVertex;
            }
            if (tv[0] == tv[1] || tv[0] == tv[2] || tv[1] == tv[2]) {
                Util.gDevAssert(false);
                return MeshResult.Failed_InvalidNeighbourhood;
            }

            // a vertex count is a short: refuse a triangle that would take a vertex past its limit, with the mesh as it is
            if (vertex_refs_fit(tv[0], 1) == false || vertex_refs_fit(tv[1], 1) == false || vertex_refs_fit(tv[2], 1) == false)
                return MeshResult.Failed_HitValenceLimit;

            // look up edges. if any already have two triangles, this would 
            // create non-manifold geometry and so we do not allow it
            int e0 = find_edge(tv[0], tv[1]);
            int e1 = find_edge(tv[1], tv[2]);
            int e2 = find_edge(tv[2], tv[0]);
            if ((e0 != InvalidID && IsBoundaryEdge(e0) == false)
                 || (e1 != InvalidID && IsBoundaryEdge(e1) == false)
                 || (e2 != InvalidID && IsBoundaryEdge(e2) == false)) {
                return MeshResult.Failed_WouldCreateNonmanifoldEdge;
            }

            bool bOK = (bUnsafe) ? triangles_refcount.allocate_at_unsafe(tid) :
                                   triangles_refcount.allocate_at(tid);
            if (bOK == false)
                return MeshResult.Failed_CannotAllocateTriangle;

            // now safe to insert triangle
            int i = 3 * tid;
            triangles.insert(tv[2], i + 2);
            triangles.insert(tv[1], i + 1);
            triangles.insert(tv[0], i);
            if (triangle_groups != null) {
                triangle_groups.insert(gid, tid);
                max_group_id = Math.Max(max_group_id, gid + 1);
            }

            // increment ref counts and update/create edges
            vertices_refcount.increment(tv[0]);
            vertices_refcount.increment(tv[1]);
            vertices_refcount.increment(tv[2]);

            add_tri_edge(tid, tv[0], tv[1], 0, e0);
            add_tri_edge(tid, tv[1], tv[2], 1, e1);
            add_tri_edge(tid, tv[2], tv[0], 2, e2);

            updateTimeStamp(true);
            return MeshResult.Ok;
        }


        public virtual void BeginUnsafeTrianglesInsert() {
            // do nothing...
        }
        public virtual void EndUnsafeTrianglesInsert() {
            triangles_refcount.rebuild_free_list();
        }





        // set for a mesh that an operation built without vertex normals because it has no real ones to give (#4360): the mesh
        // deformers compute the normals of such a mesh, but not of one whose caller made it without or discarded them. Copies
        // and submeshes keep it; serialization does not
        internal bool NormalsLeftOut;

        internal static DMesh3 WithoutNormals()
        {
            return new DMesh3(false) { NormalsLeftOut = true };
        }

        public void EnableVertexNormals(Vector3f initial_normal)
        {
            if (HasVertexNormals)
                return;
            normals = new DVector<float>();
            int NV = MaxVertexID;
            normals.resize(3*NV);
            for (int i = 0; i < NV; ++i) {
                int vi = 3 * i;
                normals[vi] = initial_normal.x;
                normals[vi + 1] = initial_normal.y;
                normals[vi + 2] = initial_normal.z;
            }
            updateTimeStamp(false);
        }
        public void DiscardVertexNormals() {
            NormalsLeftOut = false;
            if (HasVertexNormals == false)
                return;
            normals = null;
            updateTimeStamp(false);
        }

        public void EnableVertexColors(Vector3f initial_color)
        {
            if (HasVertexColors)
                return;
            colors = new DVector<float>();
            int NV = MaxVertexID;
            colors.resize(3*NV);
            for (int i = 0; i < NV; ++i) {
                int vi = 3 * i;
                colors[vi] = initial_color.x;
                colors[vi + 1] = initial_color.y;
                colors[vi + 2] = initial_color.z;
            }
            updateTimeStamp(false);
        }
        public void DiscardVertexColors() {
            if (HasVertexColors == false)
                return;
            colors= null;
            updateTimeStamp(false);
        }

        public void EnableVertexUVs(Vector2f initial_uv)
        {
            if (HasVertexUVs)
                return;
            uv = new DVector<float>();
            int NV = MaxVertexID;
            uv.resize(2*NV);
            for (int i = 0; i < NV; ++i) {
                int vi = 2 * i;
                uv[vi] = initial_uv.x;
                uv[vi + 1] = initial_uv.y;
            }
            updateTimeStamp(false);
        }
        public void DiscardVertexUVs() {
            if (HasVertexUVs == false)
                return;
            uv = null;
            updateTimeStamp(false);
        }

        public void EnableTriangleGroups(int initial_group = 0)
        {
            if (HasTriangleGroups)
                return;
            triangle_groups = new DVector<int>();
            int NT = MaxTriangleID;
            triangle_groups.resize(NT);
            for (int i = 0; i < NT; ++i)
                triangle_groups[i] = initial_group;
            max_group_id = (NT > 0) ? Math.Max(0, initial_group + 1) : 0;
            updateTimeStamp(false);
        }
        public void DiscardTriangleGroups() {
            if (HasTriangleGroups == false)
                return;
            triangle_groups = null;
            max_group_id = 0;
            updateTimeStamp(false);
        }
        int cached_bounds_timestamp = -1;




        bool cached_is_closed = false;
        int cached_is_closed_timestamp = -1;

    }
}


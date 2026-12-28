// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// Inserts a polygon into a mesh using a planar projection. You provide a
    /// projection frame and either the polygon in the frame's XY-coordinate system,
    /// or a DCurve3 space curve that will be projected. 
    /// 
    /// Currently you must also provide a seed triangle, that intersects the curve.
    /// From it we collect the triangles that the polygon touches and that face the same way in the projection,
    /// and hence the set of faces that are modified. They are retriangulated with <see cref="MeshInsertPolygon"/>.
    /// Surface inside the polygon that hangs on these, eg a block standing there, counts as inside too.
    /// Insert() returns false, and leaves the mesh as it is, where that fails: eg the polygon leaves the mesh or reaches
    /// the edge of a face of a solid, or the surface under it folds over in the projection.
    /// 
    /// The insertion operation splits the existing mesh edges, so the inserted polygon
    /// will have more segments than the input polygon, in general. If you set
    /// SimplifyInsertion = true, then we collapse these extra edges, so you (should)
    /// get back an edge loop with the same number of vertices. However, on a non-planar
    /// mesh this means the edges will no longer lie on the input surface: vertices of the
    /// mesh on a side of the polygon go away, which straightens a curved surface there. Vertices stay where
    /// the border of the mesh or of a triangle group has a corner on a side of the polygon or crosses it.
    /// 
    /// If RemovePolygonInterior = true, the faces inside the polygon are deleted
    /// 
    /// returns:
    ///   ModifiedRegion: this is the RegionOperator created to subset the mesh for editing.
    ///       You can use this to access the modified mesh
    ///       
    ///   InsertedPolygonVerts: the output vertex ID for Polygon[i]. This *does not* 
    ///   include the intermediate vertices, it's a 1-1 correspondence. With RemovePolygonInterior
    ///   a corner that only the inside used (on the border of the mesh) is gone with it, and left out.
    ///       
    ///   InsertedLoop: inserted edge loop on output mesh. Null if it does not close, or, with
    ///     RemovePolygonInterior, if an edge of it has only triangles inside the polygon among those the
    ///     polygon was cut into (a side on the border of the mesh, or on the edges of a face of a box).
    ///       
    ///   InteriorTriangles: the triangles inside the polygon, null if RemovePolygonInterior=true
    ///   
    /// 
    /// If you would like to change the behavior after the insertion is computed, you can 
    /// subclass and override BackPropagate().
    /// 
    /// 
    /// </summary>
    public class MeshInsertProjectedPolygon
    {
        public DMesh3 Mesh;
        public int SeedTriangle = -1;   // you must provide this so that we can efficiently
                                        // find region of mesh to insert into
        public Frame3f ProjectFrame;    // assumption is that Z is plane normal

        // if true, we call Simply() on the inserted UV-curve, which means the
        // resulting insertion should have as many vertices as Polygon, and
        // the InsertedPolygonVerts list should be verts of a valid edge-loop
        public bool SimplifyInsertion = true;

        // if true, we delete triangles on polygon interior
        public bool RemovePolygonInterior = true;


        // internally a RegionOperator is constructed and the insertion is done
        // on a submesh. This is that submesh, provided for your convenience
        public RegionOperator ModifiedRegion;

        // vertex IDs of inserted polygon vertices in output mesh. 
        public int[] InsertedPolygonVerts;

        // inserted edge loop
        public EdgeLoop InsertedLoop;

        // set of triangles inside polygon, ids in the output mesh. null if RemovePolgonInterior = true
        public int[] InteriorTriangles;

        // inserted polygon, in case you did not save a reference
        public Polygon2d Polygon;



        /// <summary>
        /// insert polygon in given frame
        /// </summary>
        public MeshInsertProjectedPolygon(DMesh3 mesh, Polygon2d poly, Frame3f frame, int seedTri)
        {
            Mesh = mesh;
            Polygon = new Polygon2d(poly);
            ProjectFrame = frame;
            SeedTriangle = seedTri;
        }

        /// <summary>
        /// create Polygon by projecting polygon3 into frame
        /// </summary>
        public MeshInsertProjectedPolygon(DMesh3 mesh, DCurve3 polygon3, Frame3f frame, int seedTri )
        {
            if (polygon3.Closed == false)
                throw new Exception("MeshInsertPolyCurve(): only closed polygon3 supported for now");

            Mesh = mesh;
            ProjectFrame = frame;
            SeedTriangle = seedTri;

            Polygon = new Polygon2d();
            foreach (Vector3d v3 in polygon3.Vertices) {
                Polygon.AppendVertex(to_plane_uv(frame, v3));
            }
        }


        public virtual ValidationStatus Validate()
        {
            if (Mesh.IsTriangle(SeedTriangle) == false)
                return ValidationStatus.NotATriangle;

            return ValidationStatus.Ok;
        }


        public bool Insert()
        {
            // (the results of an earlier call)
            ModifiedRegion = null;
            InsertedPolygonVerts = null;
            InsertedLoop = null;
            InteriorTriangles = null;

            // the triangles under the polygon, that face the same way as the seed triangle
            MeshFaceSelection faceROI = find_region();
            if (faceROI == null)
                return false;

            // construct submesh
            RegionOperator regionOp = new RegionOperator(Mesh, faceROI);
            DMesh3 roiMesh = regionOp.Region.SubMesh;

            // save 3D positions of unmodified mesh
            Vector3d[] initialPositions = new Vector3d[roiMesh.MaxVertexID];

            var initialUV = new Vector2d[roiMesh.MaxVertexID];

            // map roi mesh to plane
            MeshTransforms.PerVertexTransform(roiMesh, roiMesh.VertexIndices(), (v, vid) => {
                Vector2d uv = to_plane_uv(ProjectFrame, v);
                initialPositions[vid] = v;
                initialUV[vid] = uv;
                return new Vector3d(uv.x, uv.y, 0);
            });

            // the 2D triangles, to map the new vertices back to 3D
            var triangles = new List<Index3i>(roiMesh.TriangleCount);
            foreach (int tid in roiMesh.TriangleIndices())
                triangles.Add(roiMesh.GetTriangle(tid));
            var corners = new Vector2d[triangles.Count, 3];
            AxisAlignedBox2d bounds = AxisAlignedBox2d.Empty;
            for (int i = 0; i < triangles.Count; ++i) {
                for (int k = 0; k < 3; ++k) {
                    corners[i, k] = roiMesh.GetVertex(triangles[i][k]).xy;
                    bounds.Contain(corners[i, k]);
                }
            }

            // the edges from the region to the rest of the mesh
            var rim = new List<Index2i>();
            foreach (int eid in roiMesh.BoundaryEdgeIndices()) {
                Index2i ev = roiMesh.GetEdgeV(eid);
                int base_eid = Mesh.FindEdge(regionOp.Region.MapVertexToBaseMesh(ev.a), regionOp.Region.MapVertexToBaseMesh(ev.b));
                if (Mesh.IsBoundaryEdge(base_eid) == false)
                    rim.Add(ev);
            }

            var insert = new MeshInsertPolygon { Mesh = roiMesh, Polygon = new GeneralPolygon2d(new Polygon2d(Polygon)),
                SimplifyInsertion = SimplifyInsertion };
            if (insert.Insert() == false)
                return false;

            int[] insertedPolyVerts = (int[])insert.OuterInsert.CurveVertices.Clone();
            EdgeLoop insertedLoop = insert.OuterInsert.Loops.Count == 1 ? insert.OuterInsert.Loops[0] : null;

            // The mesh outside of the region still has the whole of each of these edges: one that was cut or moved would
            // open a crack. Where the inside of the polygon lies on one, the surface goes on behind it.
            var inner = new HashSet<int>(insert.InteriorTriangles);
            var onward = new List<int>();
            foreach (Index2i ev in rim) {
                int eid = roiMesh.IsVertex(ev.a) && roiMesh.IsVertex(ev.b) ? roiMesh.FindEdge(ev.a, ev.b) : DMesh3.InvalidID;
                if (eid == DMesh3.InvalidID || roiMesh.GetVertex(ev.a).xy != initialUV[ev.a] || roiMesh.GetVertex(ev.b).xy != initialUV[ev.b])
                    return false;
                if (inner.Contains(roiMesh.GetEdgeT(eid).a) && insert.InsertedPolygonEdges.Contains(eid) == false)
                    onward.Add(Mesh.FindEdge(regionOp.Region.MapVertexToBaseMesh(ev.a), regionOp.Region.MapVertexToBaseMesh(ev.b)));
            }
            List<int> beyond = find_beyond(onward, new HashSet<int>(regionOp.CurrentBaseTriangles));
            if (beyond == null)
                return false;

            // find interior triangles
            var interiorT = new List<int>(insert.InteriorTriangles);
            interiorT.Sort();
            if (RemovePolygonInterior) {
                MeshEditor editor = new MeshEditor(roiMesh);
                editor.RemoveTriangles(interiorT, true);
                // a side on the border or on a fold has no other triangle here: its edges went with the inside
                insertedPolyVerts = Array.FindAll(insertedPolyVerts, roiMesh.IsVertex);
                if (insertedLoop != null && Array.TrueForAll(insertedLoop.Edges, roiMesh.IsEdge) == false)
                    insertedLoop = null;
            }
            InteriorTriangles = null;

            // map back to 3d: a vertex that has not moved to where it was, any other by the old triangle it lies in
            var bins = new TriangleBinsGrid2d(bounds, Math.Max(8, Math.Min(256, (int)Math.Sqrt(triangles.Count))));
            for (int i = 0; i < triangles.Count; ++i)
                bins.InsertTriangleUnsafe(i, ref corners[i, 0], ref corners[i, 1], ref corners[i, 2]);
            foreach (int vid in roiMesh.VertexIndices()) {
                Vector2d p = roiMesh.GetVertex(vid).xy;
                if (vid < initialPositions.Length && p == initialUV[vid]) {
                    roiMesh.SetVertex(vid, initialPositions[vid]);
                    continue;
                }
                int i = MeshInsertPolygon.containing(bins, corners, triangles.Count, p);
                Vector3d bary = MathUtil.BarycentricCoords(p, corners[i, 0], corners[i, 1], corners[i, 2]);
                Index3i tri = triangles[i];
                // (from the first corner: a coordinate that the three share comes out unchanged)
                Vector3d pos = initialPositions[tri.a] + bary.y * (initialPositions[tri.b] - initialPositions[tri.a])
                    + bary.z * (initialPositions[tri.c] - initialPositions[tri.a]);
                if (pos.IsFinite == false)
                    return false;
                roiMesh.SetVertex(vid, pos);
            }

            if (BackPropagate(regionOp, insertedPolyVerts, insertedLoop) == false)
                return false;
            if (RemovePolygonInterior) {
                new MeshEditor(Mesh).RemoveTriangles(beyond, true);
            } else {
                // (an override of BackPropagate need not write the submesh back: then the ids stay those of the submesh)
                InteriorTriangles = interiorT.ToArray();
                if (regionOp.ReinsertSubToBaseMapT != null)
                    IndexUtil.Apply(InteriorTriangles, regionOp.ReinsertSubToBaseMapT);
                InteriorTriangles = InteriorTriangles.Concat(beyond).ToArray();
            }
            return true;
        }


        // The triangles behind those edges, outside of the region: eg the walls, seen edge-on, and the top of a block that
        // stands inside the polygon. They belong to the inside. Null where that surface comes to the polygon or leaves it.
        List<int> find_beyond(List<int> edges, HashSet<int> region)
        {
            var found = new List<int>();
            var seen = new HashSet<int>(region);
            foreach (int eid in edges) {
                Index2i et = Mesh.GetEdgeT(eid);
                for (int k = 0; k < 2; ++k) {
                    if (seen.Add(et[k]))
                        found.Add(et[k]);
                }
            }
            if (found.Count == 0)
                return found;
            var segments = polygon_segments();
            for (int i = 0; i < found.Count; ++i) {
                Index3i t = Mesh.GetTriangle(found[i]);
                Vector2d a = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.a)), b = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.b)),
                    c = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.c));
                if (Polygon.Contains((a + b + c) / 3) == false || comes_to(a, b, c, segments))
                    return null;
                Index3i neighbors = Mesh.GetTriNeighbourTris(found[i]);
                for (int k = 0; k < 3; ++k) {
                    if (neighbors[k] != DMesh3.InvalidID && seen.Add(neighbors[k]))
                        found.Add(neighbors[k]);
                }
            }
            return found;
        }


        MeshInsertPolygon.Segment2dEnds[] polygon_segments()
        {
            var segments = new MeshInsertPolygon.Segment2dEnds[Polygon.VertexCount];
            for (int i = 0; i < segments.Length; ++i)
                segments[i] = new MeshInsertPolygon.Segment2dEnds { A = Polygon[i], B = Polygon[(i + 1) % Polygon.VertexCount] };
            return segments;
        }


        static bool comes_to(Vector2d a, Vector2d b, Vector2d c, MeshInsertPolygon.Segment2dEnds[] segments)
        {
            var box = new AxisAlignedBox2d(a);
            box.Contain(b);
            box.Contain(c);
            foreach (MeshInsertPolygon.Segment2dEnds segment in segments) {
                var near = new AxisAlignedBox2d(segment.A);
                near.Contain(segment.B);
                if (box.Intersects(near) && MeshInsertPolygon.reaches(a, b, c, segment))
                    return true;
            }
            return false;
        }


        // The triangles that the polygon touches and that face as the seed triangle does, connected to it, with the ring
        // of triangles around them. Null where the seed triangle is seen edge-on.
        MeshFaceSelection find_region()
        {
            int turn = facing(SeedTriangle);
            if (turn == 0)
                return null;
            Func<int, bool> faces = (tid) => {
                int t = facing(tid);
                if (t != 0)
                    return t == turn;
                // (a triangle without area is in no one's way: seen edge-on it is one with area in 3D)
                Vector3d a = Vector3d.Zero, b = a, c = a;
                Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                double longest2 = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
                return (b - a).Cross(c - a).LengthSquared <= 1e-20 * longest2 * longest2;
            };

            var segments = polygon_segments();
            AxisAlignedBox2d bounds = Polygon.Bounds;
            Func<int, bool> touches = (tid) => {
                Index3i t = Mesh.GetTriangle(tid);
                Vector2d a = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.a)), b = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.b)),
                    c = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.c));
                var box = new AxisAlignedBox2d(a);
                box.Contain(b);
                box.Contain(c);
                if (box.Intersects(bounds) == false)
                    return false;
                return Polygon.Contains(a) || Polygon.Contains(b) || Polygon.Contains(c) || Polygon.Contains((a + b + c) / 3)
                    || comes_to(a, b, c, segments);
            };

            var region = new HashSet<int> { SeedTriangle };
            var order = new List<int> { SeedTriangle };
            for (int i = 0; i < order.Count; ++i) {
                Index3i neighbors = Mesh.GetTriNeighbourTris(order[i]);
                for (int k = 0; k < 3; ++k) {
                    int n = neighbors[k];
                    if (n != DMesh3.InvalidID && region.Contains(n) == false && faces(n) && touches(n)) {
                        region.Add(n);
                        order.Add(n);
                    }
                }
            }

            var faceROI = new MeshFaceSelection(Mesh);
            faceROI.Select(order.ToArray());
            faceROI.ExpandToOneRingNeighbours(faces);
            faceROI.FillEars(true);
            foreach (int tid in new List<int>(faceROI)) {
                if (faces(tid) == false)
                    faceROI.Deselect(tid);
            }
            return faceROI;
        }


        // which way the triangle turns seen in the frame's plane: 1, -1, or 0 edge-on
        int facing(int tid)
        {
            Index3i t = Mesh.GetTriangle(tid);
            Vector2d a = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.a)), b = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.b)),
                c = to_plane_uv(ProjectFrame, Mesh.GetVertex(t.c));
            double cross = (b - a).Cross(c - a);
            double longest2 = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
            if (Math.Abs(cross) <= 1e-10 * longest2)
                return 0;
            return cross > 0 ? 1 : -1;
        }



        protected virtual bool BackPropagate(RegionOperator regionOp, int[] insertedPolyVerts, EdgeLoop insertedLoop)
        {
            bool bOK = regionOp.BackPropropagate();
            if (bOK) {
                ModifiedRegion = regionOp;

                IndexUtil.Apply(insertedPolyVerts, regionOp.ReinsertSubToBaseMapV);
                InsertedPolygonVerts = insertedPolyVerts;

                if (insertedLoop != null) {
                    InsertedLoop = MeshIndexUtil.MapLoopViaVertexMap(regionOp.ReinsertSubToBaseMapV,
                        regionOp.Region.SubMesh, regionOp.Region.BaseMesh, insertedLoop);
                    if (RemovePolygonInterior)
                        InsertedLoop.CorrectOrientation();
                }
            }
            return bOK;
        }


 

        // coordinates in the frame's XY plane, in double: upstream cast the positions to float first, which jittered
        // the polygon and the projected region by up to 0.25 at UTM coordinates (docs/ROBUSTNESS_SWEEP.md S3)
        static Vector2d to_plane_uv(Frame3f frame, Vector3d v)
        {
            Vector3d local = frame.ToFrameP(v);
            return new Vector2d(local.x, local.y);
        }
    }
}

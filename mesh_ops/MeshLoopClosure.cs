using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    public class MeshLoopClosure
    {
        public DMesh3 Mesh;
        public EdgeLoop InitialBorderLoop;

        // [TODO] auto-mode for this option
        public Frame3f FlatClosePlane;

        public double TargetEdgeLen = 0;

        public int ExtrudeGroup = -1;
        public int FillGroup = -1;

        public MeshLoopClosure(DMesh3 mesh, EdgeLoop border_loop)
        {
            Mesh = mesh;
            InitialBorderLoop = border_loop;
        }


        public virtual ValidationStatus Validate()
        {
            ValidationStatus loopStatus = MeshValidation.IsBoundaryLoop(Mesh, InitialBorderLoop);
            if ( loopStatus != ValidationStatus.Ok)
                return loopStatus;
            ValidationStatus meshStatus = MeshValidation.HasDuplicateTriangles(Mesh);
            if (meshStatus != ValidationStatus.Ok)
                return meshStatus;
            return ValidationStatus.Ok;
        }


        public virtual bool Close()
        {
            Close_Flat();
            return true;
        }


        public void Close_Flat()
        {
            double minlen, maxlen, avglen;
            MeshQueries.EdgeLengthStats(Mesh, out minlen, out maxlen, out avglen, 1000);
            double target_edge_len = (TargetEdgeLen <= 0) ? avglen : TargetEdgeLen;

            // massage around boundary loop
            List<int> refinedBorderEdges;
            DMesh3 before = new DMesh3(Mesh);
            cleanup_boundary(Mesh, InitialBorderLoop, avglen, out refinedBorderEdges, 3);

            // on a coarse mesh the remesh above can replace every edge of the loop, which used to throw here. Then
            // close the given loop on the unchanged mesh without remeshing or smoothing; if that does not give a clean
            // result, the mesh stays as it was and this throws as before
            if (refinedBorderEdges.Count == 0) {
                Mesh.Copy(before);
                if (CloseStraight())
                    return;
            }

            // find new border loop. try to find new loop containing edges from loop we refined in cleanup_boundary,
            // if that fails just use largest loop.
            MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
            int iloop = loops.FindLoopContainingEdge(refinedBorderEdges[0]);
            if (iloop == -1)
                iloop = loops.MaxVerticesLoopIndex;
            EdgeLoop fill_loop = loops.Loops[iloop];

            int extrude_group = (ExtrudeGroup == -1) ? Mesh.AllocateTriangleGroup() : ExtrudeGroup;
            int fill_group = (FillGroup == -1) ? Mesh.AllocateTriangleGroup() : FillGroup;

            // decide on projection plane
            //AxisAlignedBox3d loopbox = fill_loop.GetBounds();
            //Vector3d topPt = loopbox.Center;
            //if ( bIsUpper ) {
            //    topPt.y = loopbox.Max.y + 0.25 * dims.y;
            //} else {
            //    topPt.y = loopbox.Min.y - 0.25 * dims.y;
            //}
            //Frame3f plane = new Frame3f((Vector3f)topPt);

            // extrude loop to this plane
            MeshExtrudeLoop extrude = new MeshExtrudeLoop(Mesh, fill_loop);
            extrude.PositionF = (v, n, i) => {
                return project_to_plane(v);
            };
            extrude.Extrude(extrude_group);
            MeshValidation.IsBoundaryLoop(Mesh, extrude.NewLoop);

            Debug.Assert(Mesh.CheckValidity());

            // smooth the extrude loop
            MeshLoopSmooth loop_smooth = new MeshLoopSmooth(Mesh, extrude.NewLoop);
            loop_smooth.ProjectF = (v, i) => {
                return project_to_plane(v);
            };
            loop_smooth.Alpha = 0.5f;
            loop_smooth.Rounds = 100;
            loop_smooth.Smooth();

            Debug.Assert(Mesh.CheckValidity());

            // fill result
            SimpleHoleFiller filler = new SimpleHoleFiller(Mesh, extrude.NewLoop);
            filler.Fill(fill_group);

            Debug.Assert(Mesh.CheckValidity());

            // make selection for remesh region
            MeshFaceSelection remesh_roi = new MeshFaceSelection(Mesh);
            remesh_roi.Select(extrude.NewTriangles);
            remesh_roi.Select(filler.NewTriangles);
            remesh_roi.ExpandToOneRingNeighbours();
            remesh_roi.ExpandToOneRingNeighbours();
            remesh_roi.LocalOptimize(true, true);
            int[] new_roi = remesh_roi.ToArray();

            // get rid of extrude group
            FaceGroupUtil.SetGroupToGroup(Mesh, extrude_group, 0);

            /*  clean up via remesh
             *     - constrain loop we filled to itself
             */

            RegionRemesher r = new RegionRemesher(Mesh, new_roi) { MinTriangleQuality = 0 };

            DCurve3 top_curve = MeshUtil.ExtractLoopV(Mesh, extrude.NewLoop.Vertices);
            DCurveProjectionTarget curve_target = new DCurveProjectionTarget(top_curve, true);
            int[] top_loop = (int[])extrude.NewLoop.Vertices.Clone();
            r.Region.MapVerticesToSubmesh(top_loop);
            MeshConstraintUtil.ConstrainVtxLoopTo(r.Constraints, r.Mesh, top_loop, curve_target);

            DMeshAABBTree3 spatial = new DMeshAABBTree3(Mesh);
            spatial.Build();
            MeshProjectionTarget target = new MeshProjectionTarget(Mesh, spatial);
            r.SetProjectionTarget(target);

            bool bRemesh = true;
            if (bRemesh) {
                r.Precompute();
                r.EnableFlips = r.EnableSplits = r.EnableCollapses = true;
                r.MinEdgeLength = target_edge_len;
                r.MaxEdgeLength = 2 * target_edge_len;
                r.EnableSmoothing = true;
                r.SmoothSpeedT = 1.0f;
                for (int k = 0; k < 40; ++k)
                    r.BasicRemeshPass();
                r.SetProjectionTarget(null);
                r.SmoothSpeedT = 0.25f;
                for (int k = 0; k < 10; ++k)
                    r.BasicRemeshPass();
                Debug.Assert(Mesh.CheckValidity());

                r.BackPropropagate();
            }

            // smooth around the join region to clean up ugliness
            smooth_region(Mesh, r.Region.BaseBorderV, 3);

            // on a coarse mesh the remeshing and smoothing above can shrink or move other boundaries, pull the new
            // part away from the plane or fold it, and still finish. Then take the straight closure if it is clean,
            // else keep this result
            if (!IsAcceptable(before)) {
                DMesh3 remeshed = new DMesh3(Mesh);
                Mesh.Copy(before);
                if (!CloseStraight())
                    Mesh.Copy(remeshed);
            }
        }



        // true when every boundary other than the closed loop is as in 'before', the result reaches the plane, and no
        // triangle that was added or moved is degenerate or crosses another one
        internal bool IsAcceptable(DMesh3 before)
        {
            HashSet<int> closed = new HashSet<int>(InitialBorderLoop.Edges);
            HashSet<(Vector3d, Vector3d)> boundary = new HashSet<(Vector3d, Vector3d)>();
            foreach (int eid in before.BoundaryEdgeIndices()) {
                if (!closed.Contains(eid))
                    boundary.Add(edge_key(before, eid));
            }
            int count = 0;
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                if (!boundary.Contains(edge_key(Mesh, eid)))
                    return false;
                ++count;
            }
            if (count != boundary.Count)
                return false;

            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            Vector3d origin = (Vector3d)FlatClosePlane.Origin;
            double eps = 1e-6 * before.GetBounds().DiagonalLength;
            double depth = 0;
            foreach (int vid in InitialBorderLoop.Vertices)
                depth += Math.Abs((before.GetVertex(vid) - origin).Dot(n)) / InitialBorderLoop.Vertices.Length;
            double nearest = double.MaxValue;
            List<int> changed = new List<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(tid);
                bool same = before.IsTriangle(tid) && before.GetTriangle(tid) == tv;
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = Mesh.GetVertex(tv[j]);
                    same = same && before.GetVertex(tv[j]) == v;
                }
                if (!same) {
                    changed.Add(tid);
                    for (int j = 0; j < 3; ++j)
                        nearest = Math.Min(nearest, Math.Abs((Mesh.GetVertex(tv[j]) - origin).Dot(n)));
                }
            }
            return nearest <= 0.25 * depth + eps && !any_crossing(changed, eps);
        }

        static (Vector3d, Vector3d) edge_key(DMesh3 mesh, int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
            bool ordered = a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.z <= b.z)));
            return ordered ? (a, b) : (b, a);
        }



        // true when one of the triangles is degenerate or crosses a triangle of the mesh that shares no vertex with it
        bool any_crossing(List<int> triangles, double eps)
        {
            if (triangles.Count == 0)
                return false;
            DMeshAABBTree3 tree = new DMeshAABBTree3(Mesh, true);
            foreach (int tid in triangles) {
                Index3i tv = Mesh.GetTriangle(tid);
                Triangle3d t = new Triangle3d();
                Mesh.GetTriVertices(tid, ref t.V0, ref t.V1, ref t.V2);
                if (!((t.V1 - t.V0).Cross(t.V2 - t.V0).Length > eps * eps))
                    return true;
                AxisAlignedBox3d box = Mesh.GetTriBounds(tid);
                bool crosses = false;
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => !crosses && b.Intersects(box),
                    NextTriangleF = (other) => {
                        Index3i ov = Mesh.GetTriangle(other);
                        if (crosses || ov.a == tv.a || ov.a == tv.b || ov.a == tv.c || ov.b == tv.a || ov.b == tv.b
                            || ov.b == tv.c || ov.c == tv.a || ov.c == tv.b || ov.c == tv.c || !box.Intersects(Mesh.GetTriBounds(other)))
                            return;
                        Triangle3d o = new Triangle3d();
                        Mesh.GetTriVertices(other, ref o.V0, ref o.V1, ref o.V2);
                        crosses = new IntrTriangle3Triangle3(t, o).Test();
                    }
                });
                if (crosses)
                    return true;
            }
            return false;
        }




        // extrude the loop straight to the plane and cap it with a fan. Returns false, with the mesh unchanged, unless
        // the plane is beyond the whole mesh, the fan is not folded and no wall crosses or folds onto the mesh
        internal bool CloseStraight()
        {
            int[] loop = InitialBorderLoop.Vertices;
            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            Vector3d origin = (Vector3d)FlatClosePlane.Origin;

            double side = Math.Sign((Mesh.GetVertex(loop[0]) - origin).Dot(n));
            double eps = 1e-6 * Mesh.GetBounds().DiagonalLength;
            foreach (int vid in Mesh.VertexIndices()) {
                if (!(side * (Mesh.GetVertex(vid) - origin).Dot(n) > eps))
                    return false;
            }

            // a triangle at the loop that lies in the plane of its wall and reaches toward the plane is covered by it
            for (int i = 0; i < loop.Length; ++i) {
                int a = loop[i], b = loop[(i + 1) % loop.Length];
                int eid = Mesh.FindEdge(a, b);
                if (eid == DMesh3.InvalidID || !Mesh.IsBoundaryEdge(eid))
                    return false;
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                Vector3d c = Mesh.GetVertex(IndexUtil.find_tri_other_vtx(a, b, Mesh.GetTriangle(Mesh.GetEdgeT(eid).a)));
                Vector3d wall = (pb - pa).Cross(n);
                double height = Math.Max(side * (pa - origin).Dot(n), side * (pb - origin).Dot(n));
                if (!(wall.Length > eps) || (Math.Abs((c - pa).Dot(wall.Normalized)) <= eps && side * (c - origin).Dot(n) < height))
                    return false;
            }

            DMesh3 before = new DMesh3(Mesh);
            MeshExtrudeLoop extrude = new MeshExtrudeLoop(Mesh, InitialBorderLoop);
            extrude.PositionF = (v, nv, i) => project_to_plane(v);
            SimpleHoleFiller filler = null;
            bool ok = extrude.Extrude((ExtrudeGroup == -1) ? Mesh.AllocateTriangleGroup() : ExtrudeGroup);
            if (ok) {
                filler = new SimpleHoleFiller(Mesh, extrude.NewLoop);
                ok = filler.Fill((FillGroup == -1) ? Mesh.AllocateTriangleGroup() : FillGroup)
                    && is_clean(extrude.NewTriangles, filler.NewTriangles, n, eps);
            }
            if (!ok)
                Mesh.Copy(before);
            return ok;
        }



        bool is_clean(int[] walls, int[] cap, Vector3d n, double eps)
        {
            double orientation = 0;
            foreach (int tid in cap) {
                Triangle3d t = new Triangle3d();
                Mesh.GetTriVertices(tid, ref t.V0, ref t.V1, ref t.V2);
                double a = (t.V1 - t.V0).Cross(t.V2 - t.V0).Dot(n);
                if (!(Math.Abs(a) > eps * eps) || a * orientation < 0)
                    return false;
                orientation = a;
            }

            // only walls can cross: the cap lies in the plane, and the rest of the mesh is strictly on one side of it
            return !any_crossing(new List<int>(walls), eps);
        }



        // local mesh smooth applied to all vertices in N-rings around input list
        public static void smooth_region(DMesh3 mesh, IEnumerable<int> vertices, int nRings)
        {
            MeshFaceSelection roi_t = new MeshFaceSelection(mesh);
            roi_t.SelectVertexOneRings(vertices);
            for (int i = 0; i < nRings; ++i)
                roi_t.ExpandToOneRingNeighbours();
            roi_t.LocalOptimize(true, true);

            MeshVertexSelection roi_v = new MeshVertexSelection(mesh);
            roi_v.SelectTriangleVertices(roi_t.ToArray());

            MeshIterativeSmooth mesh_smooth = new MeshIterativeSmooth(mesh, roi_v.ToArray(), true);
            mesh_smooth.Alpha = 0.2f;
            mesh_smooth.Rounds = 10;
            mesh_smooth.Smooth();
        }


        // smooths embedded loop in mesh, by first smoothing edge loop and then
        // smoothing vertex neighbourhood
        // [TODO] geodesic nbrhoold instead of # of rings
        // [TODO] reprojection?
        public static void smooth_loop(DMesh3 mesh, EdgeLoop loop, int nRings)
        {
            MeshFaceSelection roi_t = new MeshFaceSelection(mesh);
            roi_t.SelectVertexOneRings(loop.Vertices);
            for (int i = 0; i < nRings; ++i)
                roi_t.ExpandToOneRingNeighbours();
            roi_t.LocalOptimize(true, true);

            MeshVertexSelection roi_v = new MeshVertexSelection(mesh);
            roi_v.SelectTriangleVertices(roi_t.ToArray());
            roi_v.Deselect(loop.Vertices);

            MeshLoopSmooth loop_smooth = new MeshLoopSmooth(mesh, loop);
            loop_smooth.Rounds = 1;

            MeshIterativeSmooth mesh_smooth = new MeshIterativeSmooth(mesh, roi_v.ToArray(), true);
            mesh_smooth.Rounds = 1;

            for ( int i = 0; i < 10; ++i ) {
                loop_smooth.Smooth();
                mesh_smooth.Smooth();
            }
        }


        // This function does local remeshing around a boundary loop within a fixed # of
        // rings, to try to 'massage' it into a cleaner shape/topology.
        // The result_edges list is the mapped edges of loop on the resulting mesh, but it is *not* in-order
        // [TODO] use geodesic distance instead of fixed # of rings?
        public static void cleanup_boundary(DMesh3 mesh, EdgeLoop loop, double target_edge_len, out List<int> result_edges, int nRings = 3)
        {
            Debug.Assert(loop.IsBoundaryLoop());

            MeshFaceSelection roi = new MeshFaceSelection(mesh);
            roi.SelectVertexOneRings(loop.Vertices);

            for ( int i = 0; i < nRings; ++i )
                roi.ExpandToOneRingNeighbours();
            roi.LocalOptimize(true, true);

            RegionRemesher r = new RegionRemesher(mesh, roi.ToArray()) { MinTriangleQuality = 0 };

            // tag the input loop edges in the remesher, so that we can find this loop afterwards
            int[] init_loop_edges = new int[loop.EdgeCount];
            Array.Copy(loop.Edges, init_loop_edges, loop.EdgeCount);
            r.Region.MapEdgesToSubmesh(init_loop_edges);
            MeshConstraintUtil.AddTrackedEdges(r.Constraints, init_loop_edges, 100);
            //foreach (int eid in init_loop_edges)
            //    Debug.Assert(r.Region.SubMesh.IsBoundaryEdge(eid));

            r.Precompute();
            r.EnableFlips = r.EnableSplits = r.EnableCollapses = true;
            r.MinEdgeLength = target_edge_len;
            r.MaxEdgeLength = 2 * target_edge_len;
            r.EnableSmoothing = true;
            r.SmoothSpeedT = 0.1f;
            for (int k = 0; k < nRings*3; ++k)
                r.BasicRemeshPass();
            Debug.Assert(mesh.CheckValidity());

            // extract the edges we tagged (they are unordered)
            List<int> new_loop_edges = r.Constraints.FindConstrainedEdgesBySetID(100);
            //foreach (int eid in new_loop_edges)
            //    Debug.Assert(r.Region.SubMesh.IsBoundaryEdge(eid));

            r.BackPropropagate();

            // map the extracted edges back to the backpropped input mesh
            result_edges = MeshIndexUtil.MapEdgesViaVertexMap(r.ReinsertSubToBaseMapV, r.Region.SubMesh, r.BaseMesh, new_loop_edges);
            //foreach (int eid in result_edges)
            //    Debug.Assert(mesh.IsBoundaryEdge(eid));
        }


        // projection onto the plane of FlatClosePlane (perpendicular to its Y axis) in double: upstream cast the vertex
        // to float, which moved every loop vertex by up to 0.25 at UTM coordinates (docs/ROBUSTNESS_SWEEP.md S4)
        Vector3d project_to_plane(Vector3d v)
        {
            // (along the axis directly: a round trip through the float quaternion moves points within the plane by
            // about 6e-8 of their distance from the frame origin)
            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            return v - (v - (Vector3d)FlatClosePlane.Origin).Dot(n) * n;
        }
    }



}

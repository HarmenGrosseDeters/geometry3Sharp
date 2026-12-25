using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    /// <summary>
    /// Extrudes a boundary loop to a plane and closes it. Where the remeshed wall cannot be used, the wall is built
    /// straight in one row and a set TargetEdgeLen has no effect; TargetEdgeLenUnused then says why.
    /// </summary>
    public class MeshLoopClosure
    {
        public enum UnusedLength
        {
            /// <summary>No TargetEdgeLen was set, it was applied, or there is no new wall</summary>
            None,
            /// <summary>The remesh next to the loop replaced every edge of the loop</summary>
            LoopNotKept,
            /// <summary>The remeshed wall did not pass the check</summary>
            RemeshRejected
        }

        /// <summary>
        /// Set by Close and Close_Flat: why the wall was built without the TargetEdgeLen the caller set
        /// </summary>
        public UnusedLength TargetEdgeLenUnused { get; private set; }

        public DMesh3 Mesh;
        public EdgeLoop InitialBorderLoop;

        // [TODO] auto-mode for this option
        public Frame3f FlatClosePlane;

        // 0: the mean edge length of the mesh; a large or very long wall is then built straight (see LargeWallRows)
        public double TargetEdgeLen = 0;

        /// <summary> group of the new wall; -1: group 0 </summary>
        public int ExtrudeGroup = -1;
        /// <summary> group of the cap; -1: a new one </summary>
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


        // the mesh as it was, when the last Close_Flat ended with a result that does not pass the check
        DMesh3 refused_input;

        /// <summary>
        /// Extrudes the loop to FlatClosePlane and closes it. Returns false, with the mesh unchanged, when the only
        /// result found changes other boundaries, misses the plane, or has degenerate or crossing triangles.
        /// </summary>
        public virtual bool Close()
        {
            if (!close_flat(false))
                return false;
            if (refused_input == null)
                return true;
            Mesh.Copy(refused_input);
            refused_input = null;
            return false;
        }


        // With the automatic edge length, a large wall is built straight, in rows of up to two edge lengths, instead of
        // being remeshed: a wall that is more than LargeWallRows rows high and would get more than LargeWallTriangles
        // triangles, or one longer than LongWall edge lengths. Above MaxWallTriangles it is left in one row. A
        // TargetEdgeLen set by the caller always remeshes
        const double LongWall = 512;
        const int LargeWallRows = 32, LargeWallTriangles = 20000, MaxWallTriangles = 500000;
        const double MinCapShare = 0.999;   // of the area of the opening, seen along the normal of the plane
        const double MaxCapPoints = 100000, MaxCapTests = 2e7;     // inner cap points; and times outline points

        /// <summary>
        /// As Close, but keeps a result that Close refuses
        /// </summary>
        public void Close_Flat()
        {
            if (!close_flat(true))
                throw new ArgumentOutOfRangeException(nameof(InitialBorderLoop),
                    "no edge of the loop survives the remesh, and closing the loop straight gives no clean result");
        }

        // false: no result at all, the mesh is unchanged. keepRefused: a result that Close refuses is wanted
        bool close_flat(bool keepRefused)
        {
            refused_input = null;
            TargetEdgeLenUnused = UnusedLength.None;
            double minlen, maxlen, avglen;
            MeshQueries.EdgeLengthStats(Mesh, out minlen, out maxlen, out avglen, 1000);
            double target_edge_len = (TargetEdgeLen <= 0) ? avglen : TargetEdgeLen;

            // massage around boundary loop
            List<int> refinedBorderEdges;
            // the remesh below halves the edges of the wall over and over: time and the triangle count in between grow
            // much faster than its length (minutes for a distant plane)
            double length = 0;
            foreach (int vid in InitialBorderLoop.Vertices)
                length = Math.Max(length, Mesh.GetVertex(vid).Distance(project_to_plane(Mesh.GetVertex(vid))));
            double rows = Math.Ceiling(length / (2 * target_edge_len));
            double triangles = 2 * rows * InitialBorderLoop.Vertices.Length;
            bool large = rows > LargeWallRows && triangles > LargeWallTriangles;
            bool graded = triangles <= MaxWallTriangles;
            if (TargetEdgeLen <= 0 && (large || length > LongWall * target_edge_len)
                && CloseStraight(graded ? (int)rows : 1, graded ? 2 * target_edge_len : 0))
                return true;

            DMesh3 before = new DMesh3(Mesh);
            cleanup_boundary(Mesh, InitialBorderLoop, avglen, out refinedBorderEdges, 3);

            // on a coarse mesh the remesh above can replace every edge of the loop, which used to throw here. Then
            // close the given loop on the unchanged mesh without remeshing or smoothing; if that does not give a clean
            // result, the mesh stays as it was
            if (refinedBorderEdges.Count == 0) {
                Mesh.Copy(before);
                if (!CloseStraight())
                    return false;
                note_unused(UnusedLength.LoopNotKept);
                return true;
            }

            // once more with the loop as it is: the remesh above cuts its corners
            Mesh.Copy(before);
            cleanup_boundary(Mesh, InitialBorderLoop, avglen, out refinedBorderEdges, 3, true);

            // find new border loop. try to find new loop containing edges from loop we refined in cleanup_boundary,
            // if that fails just use largest loop.
            MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
            int iloop = loops.FindLoopContainingEdge(refinedBorderEdges[0]);
            if (iloop == -1)
                iloop = loops.MaxVerticesLoopIndex;
            EdgeLoop fill_loop = loops.Loops[iloop];

            int extrude_group = allocate_wall_group();
            // decide on projection plane
            //AxisAlignedBox3d loopbox = fill_loop.GetBounds();
            //Vector3d topPt = loopbox.Center;
            //if ( bIsUpper ) {
            //    topPt.y = loopbox.Max.y + 0.25 * dims.y;
            //} else {
            //    topPt.y = loopbox.Min.y - 0.25 * dims.y;
            //}
            //Frame3f plane = new Frame3f((Vector3f)topPt);

            // extrude loop to this plane, in rows of about the longest edge the remesh leaves (one row for a distant plane would be
            // halved over and over, which took half a minute for 100 rows)
            double most = Math.Max(1, MaxWallTriangles / (2 * fill_loop.Vertices.Length));
            extrude_wall(rows > 1 ? (int)Math.Min(rows, most) : 1, fill_loop, extrude_group, out EdgeLoop top, out int[] wall);

            Debug.Assert(Mesh.CheckValidity());

            // cap; a fan from its centre, which can fold, only where the outline crosses itself
            Vector3d normal = FlatClosePlane.GetAxis(1);
            normal.Normalize();
            DMesh3 open = new DMesh3(Mesh);
            int[] cap = fill_outline(top.Vertices, normal, 0);
            if (cap == null) {
                Mesh.Copy(open);
                SimpleHoleFiller filler = new SimpleHoleFiller(Mesh, top);
                filler.Fill((FillGroup == -1) ? Mesh.AllocateTriangleGroup() : FillGroup);
                cap = filler.NewTriangles;
            }

            Debug.Assert(Mesh.CheckValidity());

            // make selection for remesh region
            MeshFaceSelection remesh_roi = new MeshFaceSelection(Mesh);
            remesh_roi.Select(wall);
            remesh_roi.Select(cap);
            remesh_roi.ExpandToOneRingNeighbours();
            remesh_roi.ExpandToOneRingNeighbours();
            remesh_roi.LocalOptimize(true, true);
            int[] new_roi = remesh_roi.ToArray();

            FaceGroupUtil.SetGroupToGroup(Mesh, extrude_group, (ExtrudeGroup == -1) ? 0 : ExtrudeGroup);

            /*  clean up via remesh
             *     - the outline of the cap stays as it is: the cap keeps the size and shape of the opening
             */

            RegionRemesher r = new RegionRemesher(Mesh, new_roi);

            int[] top_loop = (int[])top.Vertices.Clone();
            r.Region.MapVerticesToSubmesh(top_loop);
            int[] top_edges = new int[top_loop.Length];
            for (int i = 0; i < top_loop.Length; ++i)
                top_edges[i] = r.Mesh.FindEdge(top_loop[i], top_loop[(i + 1) % top_loop.Length]);
            keep_edges(r.Constraints, r.Mesh, top_edges);
            // the wall begins where the opening was, so its group does not mix with the one of the mesh
            int[] join = (int[])fill_loop.Vertices.Clone();
            r.Region.MapVerticesToSubmesh(join);
            MeshConstraintUtil.ConstrainVtxLoopTo(r.Constraints, r.Mesh, join, new DCurveProjectionTarget(MeshUtil.ExtractLoopV(Mesh, fill_loop.Vertices), true));

            DMeshAABBTree3 spatial = new DMeshAABBTree3(Mesh);
            spatial.Build();
            MeshProjectionTarget target = new MeshProjectionTarget(Mesh, spatial);
            r.SetProjectionTarget(target);

            // The smoothing around the region after the passes can move another boundary next to it, eg the other end
            // of a short tube (the cleanup above can too). IsAcceptable then refuses whatever the passes give, which can
            // take minutes: the straight closure is taken at once if it is clean. Else Close can stop here, and only
            // Close_Flat needs the passes
            if (moves_other_boundary(r.Region, before)) {
                if (close_straight_instead(before))
                    return true;
                if (!keepRefused) {
                    Mesh.Copy(before);
                    return false;
                }
            }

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
            smooth_join(Mesh, r.Region.BaseBorderV, tolerance(before));

            // on a coarse mesh the remeshing and smoothing above can shrink or move other boundaries, pull the new
            // part away from the plane or fold it, and still finish. Then take the straight closure if it is clean,
            // else keep this result, which Close refuses
            if (!IsAcceptable(before)) {
                DMesh3 remeshed = new DMesh3(Mesh);
                Mesh.Copy(before);
                if (!CloseStraight()) {
                    Mesh.Copy(remeshed);
                    refused_input = before;
                } else
                    note_unused(UnusedLength.RemeshRejected);
            }
            return true;
        }



        // on a copy, so that the mesh is unchanged if the straight closure gives nothing
        bool close_straight_instead(DMesh3 before)
        {
            var trial = new MeshLoopClosure(new DMesh3(before), InitialBorderLoop) {
                FlatClosePlane = FlatClosePlane, ExtrudeGroup = ExtrudeGroup, FillGroup = FillGroup
            };
            if (!trial.CloseStraight())
                return false;
            Mesh.Copy(trial.Mesh);
            note_unused(UnusedLength.RemeshRejected);
            return true;
        }

        // Whether a boundary other than the loop to close is already gone, or will be moved by the smoothing after the
        // remesh: only boundary vertices outside the remeshed region, which the passes do not touch. A vertex that only
        // lies in the same place as one may move
        bool moves_other_boundary(DSubmesh3 region, DMesh3 before)
        {
            HashSet<int> closed = new HashSet<int>(InitialBorderLoop.Edges);
            HashSet<Vector3d> positions = new HashSet<Vector3d>();
            foreach (int eid in before.BoundaryEdgeIndices()) {
                if (closed.Contains(eid))
                    continue;
                Index2i ev = before.GetEdgeV(eid);
                positions.Add(before.GetVertex(ev.a));
                positions.Add(before.GetVertex(ev.b));
            }
            if (positions.Count == 0)
                return false;

            List<int> outside = new List<int>();
            HashSet<Vector3d> missing = new HashSet<Vector3d>(positions);
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d v = Mesh.GetVertex(vid);
                missing.Remove(v);
                if (positions.Contains(v) && !region.BaseSubmeshV[vid] && Mesh.IsBoundaryVertex(vid))
                    outside.Add(vid);
            }
            if (missing.Count > 0)
                return true;
            if (outside.Count == 0)
                return false;

            DMesh3 smoothed = new DMesh3(Mesh);
            double eps = tolerance(before);     // above rounding; a rim the smoothing moves goes much farther, so uncritical
            smooth_join(smoothed, region.BaseBorderV, eps);
            foreach (int vid in outside) {
                if (smoothed.GetVertex(vid).Distance(Mesh.GetVertex(vid)) > eps)
                    return true;
            }
            return false;
        }

        void note_unused(UnusedLength why)
        {
            if (TargetEdgeLen > 0)
                TargetEdgeLenUnused = why;
        }


        // true when every boundary other than the closed loop is as in 'before', the plane has a cap of the size of the opening, and no
        // triangle that was added or moved is degenerate or crosses another one
        internal bool IsAcceptable(DMesh3 before)
        {
            HashSet<int> closed = new HashSet<int>(InitialBorderLoop.Edges);
            // counted by positions: several boundary edges can lie in the same place
            Dictionary<(Vector3d, Vector3d), int> boundary = new Dictionary<(Vector3d, Vector3d), int>();
            foreach (int eid in before.BoundaryEdgeIndices()) {
                if (!closed.Contains(eid)) {
                    var key = edge_key(before, eid);
                    boundary.TryGetValue(key, out int n0);
                    boundary[key] = n0 + 1;
                }
            }
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                var key = edge_key(Mesh, eid);
                if (!boundary.TryGetValue(key, out int left))
                    return false;
                boundary[key] = left - 1;
            }
            foreach (int left in boundary.Values) {
                if (left != 0)
                    return false;
            }

            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            Vector3d origin = (Vector3d)FlatClosePlane.Origin;
            double eps = tolerance(before);
            double cap = 0;     // area of the new triangles in the plane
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
                    bool flat = true;
                    for (int j = 0; j < 3; ++j)
                        flat = flat && Math.Abs((Mesh.GetVertex(tv[j]) - origin).Dot(n)) <= eps;
                    if (flat)
                        cap += Mesh.GetTriArea(tid);
                }
            }
            Vector3d opening = Vector3d.Zero, first = before.GetVertex(InitialBorderLoop.Vertices[0]);
            for (int i = 1; i + 1 < InitialBorderLoop.Vertices.Length; ++i)
                opening += 0.5 * (before.GetVertex(InitialBorderLoop.Vertices[i]) - first).Cross(before.GetVertex(InitialBorderLoop.Vertices[i + 1]) - first);
            return cap >= MinCapShare * Math.Abs(opening.Dot(n)) && !any_crossing(changed, eps);
        }

        // from the size of the loop: far-away parts of the mesh, unused vertices or a distant plane must not make the
        // new triangles count as degenerate
        double tolerance(DMesh3 mesh)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int vid in InitialBorderLoop.Vertices)
                box.Contain(mesh.GetVertex(vid));
            return 1e-6 * box.DiagonalLength;
        }

        static (Vector3d, Vector3d) edge_key(DMesh3 mesh, int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
            bool ordered = a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.z <= b.z)));
            return ordered ? (a, b) : (b, a);
        }



        // true when one of the triangles is degenerate or crosses another triangle of the mesh. Triangles that share a
        // vertex touch at it, so it is moved a little into each of them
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
                    NextBoxDF = (b, depth) => !crosses && touch(b, box),
                    NextTriangleF = (other) => {
                        if (crosses || other == tid || !touch(box, Mesh.GetTriBounds(other)))
                            return;
                        Index3i ov = Mesh.GetTriangle(other);
                        int shared = 0;
                        for (int j = 0; j < 3; ++j) {
                            if (ov.a == tv[j] || ov.b == tv[j] || ov.c == tv[j])
                                ++shared;
                        }
                        crosses = shared == 3 || cross(tid, other);
                    }
                });
                if (crosses)
                    return true;
            }
            return false;
        }

        // boxes that overlap or touch: AxisAlignedBox3d.Intersects is strict, so two flat boxes in one plane never do
        static bool touch(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        bool cross(int ta, int tb)
        {
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            return new IntrTriangle3Triangle3(apart(a, b), apart(b, a)).Test();     // an exact test
        }

        // the triangle t, with the vertices it shares with o pulled a little towards its centre
        Triangle3d apart(Index3i t, Index3i o)
        {
            Vector3d centre = Vector3d.Zero;
            for (int j = 0; j < 3; ++j)
                centre += (Mesh.GetVertex(t[j]) - Mesh.GetVertex(t.a)) / 3;
            centre += Mesh.GetVertex(t.a);
            Triangle3d result = new Triangle3d();
            for (int j = 0; j < 3; ++j) {
                Vector3d v = Mesh.GetVertex(t[j]);
                if (t[j] == o.a || t[j] == o.b || t[j] == o.c)
                    v += (centre - v) * 1e-4;
                result[j] = v;
            }
            return result;
        }



        // extrude the loop straight to the plane and cap it with a constrained triangulation of the outline there. Returns
        // false, with the mesh unchanged, unless the plane is beyond the whole mesh, the outline does not cross itself and
        // no wall crosses or folds onto the mesh
        internal bool CloseStraight(int rows = 1, double capSpacing = 0)
        {
            int[] loop = InitialBorderLoop.Vertices;
            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            Vector3d origin = (Vector3d)FlatClosePlane.Origin;

            double side = (Mesh.GetVertex(loop[0]) - origin).Dot(n) > 0 ? 1 : -1;     // NaN is refused below
            double eps = tolerance(Mesh);
            foreach (int vid in Mesh.VertexIndices()) {
                if (Mesh.GetVtxEdgeCount(vid) > 0 && !(side * (Mesh.GetVertex(vid) - origin).Dot(n) > eps))
                    return false;
            }

            // the loop has to run as the mesh orients its boundary, else the closure comes out inside out. A triangle at
            // the loop that lies in the plane of its wall and reaches toward the plane is covered by it
            for (int i = 0; i < loop.Length; ++i) {
                int a = loop[i], b = loop[(i + 1) % loop.Length];
                int eid = Mesh.FindEdge(a, b);
                if (eid == DMesh3.InvalidID || !Mesh.IsBoundaryEdge(eid) || Mesh.GetOrientedBoundaryEdgeV(eid).a != a)
                    return false;
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                Vector3d c = Mesh.GetVertex(IndexUtil.find_tri_other_vtx(a, b, Mesh.GetTriangle(Mesh.GetEdgeT(eid).a)));
                Vector3d wall = (pb - pa).Cross(n);
                // the height of the edge, continued as a line, beside c
                double ha = side * (pa - origin).Dot(n), hb = side * (pb - origin).Dot(n), height = Math.Max(ha, hb);
                Vector3d along = pb - pa;
                along -= along.Dot(n) * n;
                if (along.LengthSquared > 0)
                    height = ha + (hb - ha) * ((c - pa).Dot(along) / along.LengthSquared);
                if (Math.Abs((c - pa).Dot(wall)) <= eps * wall.Length && side * (c - origin).Dot(n) < height)
                    return false;
            }

            // checked with a wall of one row first; more rows subdivide the same surface, but rounding can still collapse
            // them, so they are checked again
            DMesh3 before = new DMesh3(Mesh);
            int extrude_group = allocate_wall_group();
            if (!build_straight(1, 0, n, extrude_group, out int[] walls, out int[] cap) || !is_clean(walls, cap, n, eps)) {
                Mesh.Copy(before);
                return false;
            }
            if (rows > 1) {
                Mesh.Copy(before);
                extrude_group = allocate_wall_group();
                if (!build_straight(rows, capSpacing, n, extrude_group, out walls, out cap) || !is_clean(walls, cap, n, eps)) {
                    Mesh.Copy(before);      // back to one row, which passed
                    extrude_group = allocate_wall_group();
                    build_straight(1, 0, n, extrude_group, out walls, out cap);
                }
            }
            FaceGroupUtil.SetGroupToGroup(Mesh, extrude_group, (ExtrudeGroup == -1) ? 0 : ExtrudeGroup);
            return true;
        }

        // a group that no triangle of the mesh or of the cap has, for the wall until it is finished
        int allocate_wall_group()
        {
            int group = Mesh.AllocateTriangleGroup();
            return (group == FillGroup) ? Mesh.AllocateTriangleGroup() : group;
        }


        // extrude the loop to the plane in the given number of rows and cap it, with inner points at capSpacing if set
        bool build_straight(int rows, double capSpacing, Vector3d n, int extrude_group, out int[] walls, out int[] cap)
        {
            cap = null;
            if (!extrude_wall(rows, InitialBorderLoop, extrude_group, out EdgeLoop end, out walls))
                return false;
            cap = fill_outline(end.Vertices, n, capSpacing);
            return cap != null;
        }

        // the wall from the loop to the plane; top: the loop there
        bool extrude_wall(int rows, EdgeLoop loop, int group, out EdgeLoop top, out int[] triangles)
        {
            List<int> added = new List<int>();
            top = loop;
            triangles = null;
            for (int left = rows; left >= 1; --left) {
                MeshExtrudeLoop extrude = new MeshExtrudeLoop(Mesh, top);
                extrude.PositionF = (v, nv, i) => {
                    Vector3d end = project_to_plane(v);
                    return (left == 1) ? end : v + (end - v) / left;
                };
                if (!extrude.Extrude(group))
                    return false;
                added.AddRange(extrude.NewTriangles);
                top = extrude.NewLoop;
            }
            triangles = added.ToArray();
            return true;
        }



        // triangles between the vertices of the new loop, which lies in the plane with normal n, oriented to match the
        // walls. Returns null when the outline cannot be triangulated as given (it crosses or touches itself, or an edge of
        // the loop would stay open)
        int[] fill_outline(int[] vertices, Vector3d n, double spacing)
        {
            Vector3d u = Vector3d.Zero, v = Vector3d.Zero;
            Vector3d.MakePerpVectors(ref n, out u, out v);
            Vector3d first = Mesh.GetVertex(vertices[0]);
            var input = new ConstrainedMesh2Input();
            int[] ring = new int[vertices.Length];
            for (int i = 0; i < vertices.Length; ++i) {
                Vector3d d = Mesh.GetVertex(vertices[i]) - first;
                Vector2d p = new Vector2d(d.Dot(u), d.Dot(v));
                if (!(Math.Abs(p.x) <= DelaunayMesh2.CoordinateLimit && Math.Abs(p.y) <= DelaunayMesh2.CoordinateLimit))
                    return null;
                ring[i] = i;
                input.Points.Add(p);
            }
            input.Rings.Add(new Mesh2Ring(ring, hole: false));
            if (spacing > 0)
                add_inner_points(input.Points, spacing);
            ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2() { ResolveCrossings = false }.Compute(input);
            if (cdt.Status != Triangulation2Status.Success || cdt.Mesh.Vertices.Count != input.Points.Count)
                return null;
            int[] vertex = new int[input.Points.Count];
            for (int i = 0; i < vertex.Length; ++i) {
                Vector2d p = input.Points[i];
                vertex[cdt.Mesh.InputToVertex[i]] = (i < vertices.Length) ? vertices[i] : Mesh.AppendVertex(first + p.x * u + p.y * v);
            }

            // the walls traverse the first edge of the new loop one way, so the cap has to traverse it the other way
            bool along = Mesh.GetOrientedBoundaryEdgeV(Mesh.FindEdge(vertices[0], vertices[1])).a == vertices[0];
            bool flip = false;
            foreach (Index3i t in cdt.Mesh.Triangles) {
                Index3i tri = new Index3i(vertex[t.a], vertex[t.b], vertex[t.c]);
                if (IndexUtil.find_tri_ordered_edge(vertices[0], vertices[1], ref tri) != DMesh3.InvalidID)
                    flip = along;
                else if (IndexUtil.find_tri_ordered_edge(vertices[1], vertices[0], ref tri) != DMesh3.InvalidID)
                    flip = !along;
            }

            int group = (FillGroup == -1) ? Mesh.AllocateTriangleGroup() : FillGroup;
            List<int> added = new List<int>(cdt.Mesh.Triangles.Count);
            foreach (Index3i t in cdt.Mesh.Triangles) {
                int a = vertex[t.a], b = vertex[t.b], c = vertex[t.c];
                int tid = Mesh.AppendTriangle(flip ? new Index3i(a, c, b) : new Index3i(a, b, c), group);
                if (tid < 0)
                    return null;
                added.Add(tid);
            }
            // a vertex on another edge of the outline splits that edge, which the cap then leaves open
            for (int i = 0; i < vertices.Length; ++i) {
                if (Mesh.IsBoundaryEdge(Mesh.FindEdge(vertices[i], vertices[(i + 1) % vertices.Length])))
                    return null;
            }
            return added.ToArray();
        }



        // a triangular grid inside the outline (the points given so far), away from it by half the spacing. The spacing
        // grows where the grid over the outline's box would get too large
        static void add_inner_points(IList<Vector2d> points, double spacing)
        {
            var outline = new Polygon2d(points);
            AxisAlignedBox2d box = outline.Bounds;
            double cells = box.Width * box.Height / (spacing * spacing);
            double limit_cells = Math.Min(MaxCapPoints, MaxCapTests / points.Count);
            if (cells > limit_cells)
                spacing *= Math.Sqrt(cells / limit_cells);
            double step = spacing * Math.Sqrt(3) / 2, limit = spacing * spacing / 4;
            for (int row = 1; box.Min.y + row * step < box.Max.y; ++row) {
                for (double x = box.Min.x + (row % 2 == 0 ? spacing : spacing / 2); x < box.Max.x; x += spacing) {
                    Vector2d p = new Vector2d(x, box.Min.y + row * step);
                    if (outline.Contains(p) && outline.DistanceSquared(p) > limit)
                        points.Add(p);
                }
            }
        }



        bool is_clean(int[] walls, int[] cap, Vector3d n, double eps)
        {
            foreach (int tid in cap) {
                Triangle3d t = new Triangle3d();
                Mesh.GetTriVertices(tid, ref t.V0, ref t.V1, ref t.V2);
                if (!(Math.Abs((t.V1 - t.V0).Cross(t.V2 - t.V0).Dot(n)) > eps * eps))
                    return false;
            }

            // only walls can cross: the cap lies in the plane, and the rest of the mesh is strictly on one side of it
            return !any_crossing(new List<int>(walls), eps);
        }



        // local mesh smooth applied to all vertices in N-rings around input list
        public static void smooth_region(DMesh3 mesh, IEnumerable<int> vertices, int nRings)
        {
            smooth_region(mesh, vertices, nRings, null);
        }

        // the cap stays in its plane, also where the wall is so short that the smoothed region reaches it
        void smooth_join(DMesh3 mesh, IEnumerable<int> vertices, double eps)
        {
            smooth_region(mesh, vertices, 3, vid => mesh.GetVertex(vid).Distance(project_to_plane(mesh.GetVertex(vid))) <= eps);
        }

        static void smooth_region(DMesh3 mesh, IEnumerable<int> vertices, int nRings, Func<int, bool> keep)
        {
            MeshFaceSelection roi_t = new MeshFaceSelection(mesh);
            roi_t.SelectVertexOneRings(vertices);
            for (int i = 0; i < nRings; ++i)
                roi_t.ExpandToOneRingNeighbours();
            roi_t.LocalOptimize(true, true);

            MeshVertexSelection roi_v = new MeshVertexSelection(mesh);
            roi_v.SelectTriangleVertices(roi_t.ToArray());

            int[] moved = roi_v.ToArray();
            if (keep != null)
                moved = Array.FindAll(moved, vid => !keep(vid));
            MeshIterativeSmooth mesh_smooth = new MeshIterativeSmooth(mesh, moved, true);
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
            cleanup_boundary(mesh, loop, target_edge_len, out result_edges, nRings, false);
        }

        // keepLoop: the loop keeps its shape, its edges are only split
        static void cleanup_boundary(DMesh3 mesh, EdgeLoop loop, double target_edge_len, out List<int> result_edges, int nRings, bool keepLoop)
        {
            Debug.Assert(loop.IsBoundaryLoop());

            MeshFaceSelection roi = new MeshFaceSelection(mesh);
            roi.SelectVertexOneRings(loop.Vertices);

            for ( int i = 0; i < nRings; ++i )
                roi.ExpandToOneRingNeighbours();
            roi.LocalOptimize(true, true);

            RegionRemesher r = new RegionRemesher(mesh, roi.ToArray());
            if (!keepLoop)
                r.MinTriangleQuality = 0;

            // tag the input loop edges in the remesher, so that we can find this loop afterwards
            int[] init_loop_edges = new int[loop.EdgeCount];
            Array.Copy(loop.Edges, init_loop_edges, loop.EdgeCount);
            r.Region.MapEdgesToSubmesh(init_loop_edges);
            if (keepLoop)
                keep_edges(r.Constraints, r.Mesh, init_loop_edges);
            else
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


        // the vertices of these edges stay in place, and the edges can only be split; tracked as set 100
        static void keep_edges(MeshConstraints constraints, DMesh3 mesh, int[] edges)
        {
            var kept = new EdgeConstraint(EdgeRefineFlags.NoFlip | EdgeRefineFlags.NoCollapse) { TrackingSetID = 100 };
            foreach (int eid in edges) {
                Index2i ev = mesh.GetEdgeV(eid);
                constraints.SetOrUpdateEdgeConstraint(eid, kept);
                constraints.SetOrUpdateVertexConstraint(ev.a, VertexConstraint.Pinned);
                constraints.SetOrUpdateVertexConstraint(ev.b, VertexConstraint.Pinned);
            }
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

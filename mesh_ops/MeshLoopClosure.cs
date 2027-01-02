using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    /// <summary>
    /// Extrudes a boundary loop to a plane and closes it. The mesh itself stays as it is, except that long edges of the
    /// loop are split; only the new wall and cap are remeshed, and the cap has the outline of the opening. Where the
    /// remeshed wall cannot be used, the wall is built straight in one row and a set TargetEdgeLen has no effect;
    /// TargetEdgeLenUnused then says why.
    /// </summary>
    public class MeshLoopClosure
    {
        public enum UnusedLength
        {
            /// <summary>No TargetEdgeLen was set, it was applied, or there is no new wall</summary>
            None,
            /// <summary>No longer used: the mesh next to the loop is not remeshed</summary>
            LoopNotKept,
            /// <summary>
            /// The wall has one row: neither the remeshed wall nor one built in rows passed the check, or they were not tried,
            /// as the wall would have more than about 500000 triangles, or the cap more than about 100000 inner points
            /// (fewer with a fine outline)
            /// </summary>
            RemeshRejected
        }

        /// <summary>
        /// Set by Close and Close_Flat: why the wall was built without the TargetEdgeLen the caller set
        /// </summary>
        public UnusedLength TargetEdgeLenUnused { get; private set; }

        /// <summary>
        /// Set by Close and Close_Flat: the space between the opening and the plane is more than 1 % (and more than rounding) larger or smaller than with
        /// straight walls. Only where the straight wall is not clean, eg as another part of the mesh is in its way, and the
        /// remeshed one passes beside it. Close returns true for such a wall if it is clean; where Close returns false, this is
        /// about the wall it refused
        /// </summary>
        public bool VolumeNotKept { get; private set; }

        public DMesh3 Mesh;
        public EdgeLoop InitialBorderLoop;

        // [TODO] auto-mode for this option
        /// <summary>
        /// The plane of the cap; the wall runs from the loop straight to it. It has to lie on the open side of the loop. A plane behind the body gives a closed mesh around the
        /// space beside the body: the body's own triangles keep their direction, so the whole is inside out (reverse it to have that space as a solid)
        /// </summary>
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


        // set by CloseStraight: with the rows and the spacing it was given
        bool built_as_asked;

        // the mesh as it was, when the last Close_Flat ended with a result that does not pass the check
        DMesh3 refused_input;

        /// <summary>
        /// Extrudes the loop to FlatClosePlane and closes it. Returns false, with the mesh unchanged, when the only
        /// result found changes other boundaries, misses the plane, or has degenerate or crossing triangles, and when the
        /// loop is empty or, without a TargetEdgeLen, all edges of the mesh have the length 0.
        /// </summary>
        public virtual bool Close()
        {
            bool closed = true;
            with_groups(() => {
                close_flat();
                if (refused_input == null)
                    return;
                Mesh.Copy(refused_input);
                refused_input = null;
                closed = false;
            });
            return closed;
        }

        // the wall is told from the cap by its triangle group, so a mesh without groups gets them while it is closed
        void with_groups(Action close)
        {
            bool given = Mesh.HasTriangleGroups;
            Mesh.EnableTriangleGroups();
            try {
                close();
            } finally {
                if (!given)
                    Mesh.DiscardTriangleGroups();
            }
        }


        // With the automatic edge length, a large wall is built straight, in rows of up to two edge lengths, instead of
        // being remeshed: a wall that is more than LargeWallRows rows high and would get more than LargeWallTriangles
        // triangles, or one longer than LongWall edge lengths. Above MaxWallTriangles it is left in one row
        const double LongWall = 512;
        const int LargeWallRows = 32, LargeWallTriangles = 20000, MaxWallTriangles = 500000;
        const double NarrowOpening = 0.1;   // mean width in edge lengths
        const int FineOutline = 1000;
        internal int MaxRemeshTriangles = 50000;   // about 10 s; a test sets less
        const double MaxVolumeError = 0.01;    // of the space between the opening and the plane
        const double MinCapShare = 0.999;   // of the area of the opening, seen along the normal of the plane
        const double MaxCapPoints = 100000, MaxCapTests = 1e8;     // inner cap points; and times outline points

        /// <summary>
        /// As Close, but keeps a result that Close refuses, and says nothing where there is nothing to close
        /// </summary>
        public void Close_Flat()
        {
            with_groups(close_flat);
        }

        void close_flat()
        {
            Dictionary<int, Vector3f> oldNormals = capture_old_normals();
            close_flat_core();
            if (refused_input == null)
                finalize_closure_normals(oldNormals);
        }

        Dictionary<int, Vector3f> capture_old_normals()
        {
            if (!Mesh.HasVertexNormals)
                return null;
            var old = new Dictionary<int, Vector3f>(Mesh.VertexCount);
            foreach (int vid in Mesh.VertexIndices())
                old[vid] = Mesh.GetVertexNormal(vid);
            return old;
        }

        void finalize_closure_normals(Dictionary<int, Vector3f> oldNormals)
        {
            if (oldNormals == null || !Mesh.HasVertexNormals)
                return;
            var newVerts = new List<int>();
            foreach (int vid in Mesh.VertexIndices()) {
                if (oldNormals.TryGetValue(vid, out Vector3f prev))
                    Mesh.SetVertexNormal(vid, prev);
                else
                    newVerts.Add(vid);
            }
            if (newVerts.Count > 0)
                HoleFillNormals.SetNewVertexNormals(Mesh, newVerts, null, FlatClosePlane.GetAxis(1));
        }

        void close_flat_core()
        {
            refused_input = null;
            TargetEdgeLenUnused = UnusedLength.None;
            VolumeNotKept = false;
            double minlen, maxlen, avglen;
            MeshQueries.EdgeLengthStats(Mesh, out minlen, out maxlen, out avglen, 1000);
            double target_edge_len = (TargetEdgeLen <= 0) ? avglen : TargetEdgeLen;
            // an empty loop, or a mesh whose edges have no length to take over (all of it is a point; the wall would get MaxWallTriangles): there is nothing to close
            if (InitialBorderLoop.Edges.Length == 0 || target_edge_len == 0) {
                refused_input = new DMesh3(Mesh);
                return;
            }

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
                return;

            DMesh3 before = new DMesh3(Mesh);

            split_long_edges(2 * target_edge_len);

            // the loop as the boundary of the mesh runs
            MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
            int iloop = loops.FindLoopContainingEdge(InitialBorderLoop.Edges[0]);
            if (iloop == -1)
                iloop = loops.MaxVerticesLoopIndex;
            EdgeLoop fill_loop = loops.Loops[iloop];

            // rows and inner cap points at the wanted distance, without the remesh
            bool slow = remesh_is_slow(target_edge_len, out double opening_area);
            DMesh3 split = new DMesh3(Mesh);
            Func<bool, bool> close_in_rows = beyond => {
                int count = fill_loop.Vertices.Length;
                double spacing = 2 * target_edge_len;
                return 2 * rows * count <= MaxWallTriangles && cap_spacing(opening_area, count, spacing) == spacing
                    && CloseStraight((int)rows, spacing, fill_loop, beyond) && built_as_asked;
            };
            if (slow) {
                if (close_in_rows(false))
                    return;
                Mesh.Copy(before);
                if (CloseStraight()) {
                    note_unused(UnusedLength.RemeshRejected);
                    return;
                }
                Mesh.Copy(split);
            }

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

            // extrude loop to this plane, in rows of about the longest edge the remesh leaves (one row for a distant plane
            // would be halved over and over, which took half a minute for 100 rows)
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

            // only the new part is remeshed, the mesh stays as it is
            List<int> new_roi = new List<int>(wall);
            new_roi.AddRange(cap);

            /*  clean up via remesh
             *     - the outline of the cap stays as it is: the cap keeps the size and shape of the opening
             */

            RegionRemesher r = new RegionRemesher(Mesh, new_roi.ToArray()) { SeparateSweeps = false, KeepNarrowGaps = false };

            int[] top_loop = (int[])top.Vertices.Clone();
            r.Region.MapVerticesToSubmesh(top_loop);
            int[] top_edges = new int[top_loop.Length];
            for (int i = 0; i < top_loop.Length; ++i)
                top_edges[i] = r.Mesh.FindEdge(top_loop[i], top_loop[(i + 1) % top_loop.Length]);
            MeshConstraintUtil.FixEdges(r.Constraints, r.Mesh, top_edges);

            DMeshAABBTree3 spatial = new DMeshAABBTree3(Mesh);
            spatial.Build();
            MeshProjectionTarget target = new MeshProjectionTarget(Mesh, spatial);
            r.SetProjectionTarget(target);

            r.Precompute();
            r.EnableFlips = r.EnableSplits = r.EnableCollapses = true;
            r.MinEdgeLength = target_edge_len;
            r.MaxEdgeLength = 2 * target_edge_len;
            r.EnableSmoothing = true;
            r.SmoothSpeedT = 1.0f;
            for (int k = 0; k < 40; ++k)
                r.BasicRemeshPass();
            r.SmoothSpeedT = 0.25f;
            for (int k = 0; k < 10; ++k)
                r.BasicRemeshPass();
            int[] join_loop = (int[])fill_loop.Vertices.Clone();
            r.Region.MapVerticesToSubmesh(join_loop);
            uncover_corners(r.Mesh, extrude_group, top_loop);
            uncover_corners(r.Mesh, extrude_group, join_loop);
            Debug.Assert(Mesh.CheckValidity());

            r.BackPropropagate();
            FaceGroupUtil.SetGroupToGroup(Mesh, extrude_group, (ExtrudeGroup == -1) ? 0 : ExtrudeGroup);

            // where another part of the mesh is in the way, or the outline of the cap crosses itself, the new part is not
            // clean, and a coarse wall can be drawn in. Then take the straight closure, in rows or else in one, if it is clean, else
            // keep this result, which Close refuses if it is not clean
            bool clean = IsAcceptable(before);
            double change = volume_change(before, out double straight), allowed = MaxVolumeError * Math.Abs(straight);
            if (!clean || !(change <= allowed)) {
                DMesh3 remeshed = new DMesh3(Mesh);
                Mesh.Copy(split);
                if (!slow && close_in_rows(true))
                    return;
                Mesh.Copy(before);
                if (!CloseStraight(beyond: true)) {
                    Mesh.Copy(remeshed);
                    refused_input = clean ? null : before;
                    // (with the plane at the level of the opening the straight volume is 0, and the change is rounding)
                    VolumeNotKept = !(change <= Math.Max(allowed, tolerance(before) * opening_area));
                } else
                    note_unused(UnusedLength.RemeshRejected);
            }
        }



        // The remesh can leave triangles of the wall with all corners on one of its two borders: they lie across a corner of
        // the outline, not on the wall, and at a convex corner on the cap. Flips the edge across the corner back
        static void uncover_corners(DMesh3 mesh, int wall_group, int[] border)
        {
            var on_border = new HashSet<int>(border);
            Func<int, bool> across = tid => {
                Index3i tv = mesh.GetTriangle(tid);
                return mesh.GetTriangleGroup(tid) == wall_group && on_border.Contains(tv.a) && on_border.Contains(tv.b) && on_border.Contains(tv.c);
            };
            var open = new List<int>();
            foreach (int tid in mesh.TriangleIndices()) {
                if (across(tid))
                    open.Add(tid);
            }
            for (int left = 0; open.Count != left; ) {
                left = open.Count;
                foreach (int tid in open) {
                    for (int j = 0; j < 3 && across(tid); ++j) {
                        int eid = mesh.GetTriEdge(tid, j);
                        Index2i et = mesh.GetEdgeT(eid);
                        int other = (et.a == tid) ? et.b : et.a;
                        if (other != DMesh3.InvalidID && mesh.GetTriangleGroup(other) == wall_group && !across(other))
                            mesh.FlipEdge(eid, out DMesh3.EdgeFlipInfo flip);
                    }
                }
                open.RemoveAll(tid => !across(tid));
            }
        }



        // the remesh would take more than some seconds, for the number of triangles, or as the vertices of the wall get
        // hundreds of edges to a fine outline; or in vain: the two sides of a narrow opening cross where edges are moved
        bool remesh_is_slow(double edge_length, out double area)
        {
            Vector3d normal = FlatClosePlane.GetAxis(1), opening = Vector3d.Zero;
            normal.Normalize();
            double around = 0, wall = 0, lowest = double.MaxValue, highest = 0;
            int[] v = InitialBorderLoop.Vertices;
            Vector3d first = project_to_plane(Mesh.GetVertex(v[0]));
            for (int i = 0; i < v.Length; ++i) {
                Vector3d p = Mesh.GetVertex(v[i]), a = project_to_plane(p), b = project_to_plane(Mesh.GetVertex(v[(i + 1) % v.Length]));
                around += a.Distance(b);
                wall += a.Distance(b) * p.Distance(a);
                lowest = Math.Min(lowest, p.Distance(a));
                highest = Math.Max(highest, p.Distance(a));
                opening += (a - first).Cross(b - first) / 2;
            }
            area = Math.Abs(opening.Dot(normal));
            // equilateral triangles with edges in the middle of the range the remesh leaves
            double triangle = Math.Sqrt(3) / 4 * 2.25 * edge_length * edge_length;
            // rows are flat where the wall is low, so the remesh may take longer for a wall of uneven height
            double most = (lowest < highest / 2) ? 2 * MaxRemeshTriangles : MaxRemeshTriangles;
            return (wall + area) / triangle > most || 2 * area < NarrowOpening * edge_length * around
                || (v.Length > FineOutline && around < edge_length * v.Length / 16);
        }



        // halve the edges of the loop until they are no longer than this: the shape of the mesh stays, and the wall can begin with
        // edges of the wanted length
        void split_long_edges(double max_length)
        {
            var edges = new Queue<int>(InitialBorderLoop.Edges);
            for (int left = MaxWallTriangles; edges.Count > 0 && left > 0; ) {
                int eid = edges.Dequeue();
                if (Mesh.GetEdgePoint(eid, 0).Distance(Mesh.GetEdgePoint(eid, 1)) > max_length
                    && Mesh.SplitEdge(eid, out DMesh3.EdgeSplitInfo split) == MeshResult.Ok) {
                    edges.Enqueue(eid);
                    edges.Enqueue(split.eNewBN);
                    --left;
                }
            }
        }

        void note_unused(UnusedLength why)
        {
            if (TargetEdgeLen > 0)
                TargetEdgeLenUnused = why;
        }


        // true when every boundary other than the closed loop is as in 'before', the plane has a cap of the size of the
        // opening, and no triangle that was added or moved is degenerate or crosses another one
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

        // the remesh moves the vertices of the wall, and can draw a wall of few triangles in: the space between the opening and the plane should keep the size it has with
        // straight walls. Returns by how much it differs from that size
        double volume_change(DMesh3 before, out double straight)
        {
            Vector3d o = before.GetVertex(InitialBorderLoop.Vertices[0]);
            Func<Vector3d, Vector3d, Vector3d, double> tet = (a, b, c) => (a - o).Dot((b - o).Cross(c - o)) / 6;
            // of the triangles of one mesh that the other does not have
            Func<DMesh3, DMesh3, double> only = (mesh, other) => {
                double sum = 0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    if (!other.IsTriangle(tid) || other.GetTriangle(tid) != t || other.GetVertex(t.a) != a || other.GetVertex(t.b) != b || other.GetVertex(t.c) != c)
                        sum += tet(a, b, c);
                }
                return sum;
            };
            double built = only(Mesh, before) - only(before, Mesh);
            straight = 0;
            Vector3d top = project_to_plane(o);
            foreach (int eid in InitialBorderLoop.Edges) {
                Index2i e = before.GetOrientedBoundaryEdgeV(eid);
                Vector3d a = before.GetVertex(e.a), b = before.GetVertex(e.b), ta = project_to_plane(a), tb = project_to_plane(b);
                straight += tet(b, a, ta) + tet(b, ta, tb) + tet(tb, ta, top);
            }
            return Math.Abs(built - straight);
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



        // true when one of the triangles is degenerate or crosses another triangle of the mesh: meets it anywhere else than in the vertices and the edge they share (exact)
        bool any_crossing(List<int> triangles, double eps)
        {
            if (triangles.Count == 0)
                return false;
            DMeshAABBTree3 tree = new DMeshAABBTree3(Mesh, true);
            // the boxes of the triangles of a sheared wall span many rows, so most pairs that pass them are far apart: those are left out by the axes of
            // one of the two before the exact test (#4463). Apart there means no common point, so the answer is the same
            double[] axes = new double[TriangleSeparatingAxes.Stride], otherAxes = new double[TriangleSeparatingAxes.Stride];
            bool[] done = new bool[Mesh.MaxTriangleID];     // a pair with a triangle that is done has been tested
            foreach (int tid in triangles) {
                Index3i tv = Mesh.GetTriangle(tid);
                Triangle3d t = new Triangle3d();
                Mesh.GetTriVertices(tid, ref t.V0, ref t.V1, ref t.V2);
                if (!((t.V1 - t.V0).Cross(t.V2 - t.V0).Length > eps * eps))
                    return true;
                TriangleSeparatingAxes.Compute(t.V0, t.V1, t.V2, axes, 0);
                AxisAlignedBox3d box = Mesh.GetTriBounds(tid);
                bool crosses = false;
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => !crosses && touch(b, box)
                        && !TriangleSeparatingAxes.BoxApart(axes, 0, b.Min.x, b.Min.y, b.Min.z, b.Max.x, b.Max.y, b.Max.z),
                    NextTriangleF = (other) => {
                        if (crosses || other == tid || done[other] || !touch(box, Mesh.GetTriBounds(other)))
                            return;
                        Triangle3d o = new Triangle3d();
                        Mesh.GetTriVertices(other, ref o.V0, ref o.V1, ref o.V2);
                        if (TriangleSeparatingAxes.Apart(axes, 0, o.V0, o.V1, o.V2))
                            return;
                        TriangleSeparatingAxes.Compute(o.V0, o.V1, o.V2, otherAxes, 0);
                        if (TriangleSeparatingAxes.Apart(otherAxes, 0, t.V0, t.V1, t.V2))
                            return;
                        Index3i ov = Mesh.GetTriangle(other);
                        int shared = 0;
                        for (int j = 0; j < 3; ++j) {
                            if (ov.a == tv[j] || ov.b == tv[j] || ov.c == tv[j])
                                ++shared;
                        }
                        ++ExactPairTests;
                        crosses = shared == 3 || cross(tid, other);
                    }
                });
                if (crosses)
                    return true;
                // (not for corners near the range of a double or beyond: the tree does not reach such a pair from both sides)
                done[tid] = t.V0.MaxAbs < double.MaxValue / 4 && t.V1.MaxAbs < double.MaxValue / 4 && t.V2.MaxAbs < double.MaxValue / 4;
            }
            return false;
        }

        internal long ExactPairTests;      // pairs given to the exact test by any_crossing, over all calls (for tests of the cost)

        // boxes that overlap or touch: AxisAlignedBox3d.Intersects is strict, so two flat boxes in one plane never do
        static bool touch(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        bool cross(int ta, int tb)
        {
            Triangle3d a = new Triangle3d(), b = new Triangle3d();
            Mesh.GetTriVertices(ta, ref a.V0, ref a.V1, ref a.V2);
            Mesh.GetTriVertices(tb, ref b.V0, ref b.V1, ref b.V2);
            return ExactTriangleIntersection.IntersectsBeyondShared(Mesh.GetTriangle(ta), ref a, Mesh.GetTriangle(tb), ref b);
        }



        // extrude the loop straight to the plane and cap it with a constrained triangulation of the outline there. Returns
        // false, with the mesh unchanged, unless the plane is beyond the whole mesh (or beyond the loop if beyond is true),
        // the outline does not cross itself and no wall or cap triangle crosses or folds onto the mesh
        internal bool CloseStraight(int rows = 1, double capSpacing = 0, EdgeLoop border = null, bool beyond = false)
        {
            border = border ?? InitialBorderLoop;
            int[] loop = border.Vertices;
            Vector3d n = FlatClosePlane.GetAxis(1);
            n.Normalize();
            Vector3d origin = (Vector3d)FlatClosePlane.Origin;

            double side = (Mesh.GetVertex(loop[0]) - origin).Dot(n) > 0 ? 1 : -1;     // NaN is refused below
            double eps = tolerance(Mesh);
            // (beyond: only the loop has to be on one side. The check for crossings covers the rest of the mesh)
            foreach (int vid in beyond ? loop : Mesh.VertexIndices()) {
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
            Dictionary<int, Vector3f> oldNormals = capture_old_normals();
            DMesh3 before = new DMesh3(Mesh);
            int extrude_group = allocate_wall_group();
            if (!build_straight(border, 1, 0, n, extrude_group, out int[] walls, out int[] cap) || !is_clean(walls, cap, n, eps)) {
                Mesh.Copy(before);
                return false;
            }
            built_as_asked = true;
            if (rows > 1 || capSpacing > 0) {
                Mesh.Copy(before);
                extrude_group = allocate_wall_group();
                if (!build_straight(border, rows, capSpacing, n, extrude_group, out walls, out cap) || !is_clean(walls, cap, n, eps)) {
                    Mesh.Copy(before);      // back to one row, which passed
                    built_as_asked = false;
                    extrude_group = allocate_wall_group();
                    build_straight(border, 1, 0, n, extrude_group, out walls, out cap);
                }
            }
            FaceGroupUtil.SetGroupToGroup(Mesh, extrude_group, (ExtrudeGroup == -1) ? 0 : ExtrudeGroup);
            finalize_closure_normals(oldNormals);
            return true;
        }

        // a group that no triangle of the mesh or of the cap has, for the wall until it is finished
        int allocate_wall_group()
        {
            int group = Mesh.AllocateTriangleGroup();
            return (group == FillGroup) ? Mesh.AllocateTriangleGroup() : group;
        }


        // extrude the loop to the plane in the given number of rows and cap it, with inner points at capSpacing if set
        bool build_straight(EdgeLoop border, int rows, double capSpacing, Vector3d n, int extrude_group, out int[] walls, out int[] cap)
        {
            cap = null;
            if (!extrude_wall(rows, border, extrude_group, out EdgeLoop end, out walls))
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



        // the spacing, or a larger one where the cap would get too many inner points
        static double cap_spacing(double area, int outline_count, double spacing)
        {
            double points = area / (spacing * spacing * Math.Sqrt(3) / 2);
            double most = Math.Min(MaxCapPoints, MaxCapTests / outline_count);
            return (points > most) ? spacing * Math.Sqrt(points / most) : spacing;
        }

        // a triangular grid inside the outline (the points given so far), away from it by half the spacing
        internal static void add_inner_points(IList<Vector2d> points, double spacing)
        {
            var outline = new Polygon2d(points);
            AxisAlignedBox2d box = outline.Bounds;
            spacing = cap_spacing(Math.Abs(outline.SignedArea), points.Count, spacing);
            double step = spacing * Math.Sqrt(3) / 2, limit = spacing * spacing / 4;
            var crossings = new List<double>();
            for (int row = 1; box.Min.y + row * step < box.Max.y; ++row) {
                double y = box.Min.y + row * step, x0 = box.Min.x + (row % 2 == 0 ? 0 : spacing / 2);
                crossings.Clear();
                for (int i = 0; i < outline.VertexCount; ++i) {
                    Vector2d a = outline[i], b = outline[(i + 1) % outline.VertexCount];
                    if ((a.y <= y) != (b.y <= y))
                        crossings.Add(a.x + (b.x - a.x) * ((y - a.y) / (b.y - a.y)));
                }
                crossings.Sort();
                for (int k = 0; k + 1 < crossings.Count; k += 2) {
                    for (double i = Math.Ceiling((crossings[k] - x0) / spacing); x0 + i * spacing < crossings[k + 1]; ++i) {
                        Vector2d p = new Vector2d(x0 + i * spacing, y);
                        if (outline.DistanceSquared(p) > limit)
                            points.Add(p);
                    }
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

            // check both walls and cap against the whole mesh (when beyond is true, another part of the mesh may reach onto or across the plane)
            var added = new List<int>(walls.Length + cap.Length);
            added.AddRange(walls);
            added.AddRange(cap);
            return !any_crossing(added, eps);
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

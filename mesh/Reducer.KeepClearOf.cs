using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        // does one of the triangles intersect a triangle of KeepClearOf? The tree's boxes prune: a triangle far from the
        // obstacle (the wrap lies about one offset from its input) visits a few boxes and no triangle
        bool new_triangles_touch_obstacle(List<Triangle3d> tris)
        {
            return TrianglesTouch(KeepClearOf, tris);
        }

        // closed overlap test on exact boxes (exact coordinate comparisons only, zero rounding):
        // AxisAlignedBox3d.Intersects is open (boxes that only touch, and flat boxes of triangles in one axis plane, never overlap by it)
        static bool BoxesTouch(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && a.Max.x >= b.Min.x && a.Min.y <= b.Max.y && a.Max.y >= b.Min.y && a.Min.z <= b.Max.z && a.Max.z >= b.Min.z;
        }

        static bool BoxesTouch(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && a.Max.x >= b.Min.x && a.Min.y <= b.Max.y && a.Max.y >= b.Min.y && a.Min.z <= b.Max.z && a.Max.z >= b.Min.z;
        }

        struct TrianglesTouchVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 Obstacle;
            public IList<Triangle3d> Tris;
            public AxisAlignedBox3d Union;
            public bool Hit;

            public bool NextBox(ref AxisAlignedBox3d bx, int depth)
            {
                return !Hit && BoxesTouch(ref bx, ref Union);
            }

            public void NextTriangle(int tid)
            {
                if (Hit) return;
                Index3i ot = Obstacle.GetTriangle(tid);
                Triangle3d O = new Triangle3d(Obstacle.GetVertex(ot.a), Obstacle.GetVertex(ot.b), Obstacle.GetVertex(ot.c));
                var ob = new AxisAlignedBox3d(O.V0); ob.Contain(O.V1); ob.Contain(O.V2);
                // (degenerate obstacle triangles too: ExactTriangleIntersection takes a collinear one as its segment, a
                // point one as its point; the wrap's input may have them, and the wrap must keep them enclosed)
                if (BoxesTouch(ref ob, ref Union) == false) return;
                bool haveDegO = false, degO = false;
                for (int i = 0; i < Tris.Count; ++i) {
                    Triangle3d A = Tris[i];
                    var ab = new AxisAlignedBox3d(A.V0); ab.Contain(A.V1); ab.Contain(A.V2);
                    // Exact closed box cull: two closed triangles that share a point share it in their exact [min,max] boxes.
                    if (BoxesTouch(ref ob, ref ab) == false) continue;
                    if (!haveDegO) { degO = ExactTriangleIntersection.IsDegenerate(ref O); haveDegO = true; }
                    if (ExactTriangleIntersection.Intersects(ref A, ExactTriangleIntersection.IsDegenerate(ref A), ref O, degO)) { Hit = true; return; }
                }
            }
        }

        /// <summary> does one of the triangles intersect or touch a triangle of the tree's mesh, degenerate ones included (exact predicates)? Only reads the tree. </summary>
        internal static bool TrianglesTouch(DMeshAABBTree3 tree, IList<Triangle3d> tris)
        {
            AxisAlignedBox3d union = AxisAlignedBox3d.Empty;
            for (int i = 0; i < tris.Count; ++i) {
                Triangle3d A = tris[i];
                var box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                if (i == 0) union = box; else union.Contain(box);
            }
            var visitor = new TrianglesTouchVisitor {
                Obstacle = tree.Mesh,
                Tris = tris,
                Union = union,
                Hit = false
            };
            tree.DoTraversal(ref visitor);
            return visitor.Hit;
        }

        /// <summary>
        /// does a triangle of the tree's mesh meet the region of the tetrahedra (4 corners each in corners)? It meets a
        /// tetrahedron if it touches one of its faces (TrianglesTouch, exact) or lies inside it (a corner or the centroid
        /// strictly inside by exact orientations). Used for the region an operation sweeps: the union of the tetrahedra
        /// (old triangle, new vertex). As a chain their boundary is the old surface minus the new one (the side faces
        /// cancel), so the winding number of a point changes only inside them, and a triangle that touches neither surface
        /// changes sides as a whole: one of its corners or its centroid is then strictly inside a tetrahedron, or it lies
        /// in a face, which the face test finds. Only reads the tree.
        /// </summary>
        internal static bool TetrahedraMeet(DMeshAABBTree3 tree, IList<Vector3d> corners)
        {
            int nt = corners.Count / 4;
            if (nt == 0) return false;
            var faces = new List<Triangle3d>(4 * nt);
            for (int i = 0; i < nt; ++i) {
                Vector3d a = corners[4 * i], b = corners[4 * i + 1], c = corners[4 * i + 2], d = corners[4 * i + 3];
                faces.Add(new Triangle3d(a, b, c)); faces.Add(new Triangle3d(a, b, d));
                faces.Add(new Triangle3d(b, c, d)); faces.Add(new Triangle3d(c, a, d));
            }
            return TetrahedraMeet(tree, corners, faces);
        }

        struct TetrahedraInsideVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 Obstacle;
            public IList<Vector3d> Corners;
            public int Nt;
            public AxisAlignedBox3d Union;
            public bool Inside;

            public bool NextBox(ref AxisAlignedBox3d bx, int depth)
            {
                return !Inside && BoxesTouch(bx, Union);
            }

            public void NextTriangle(int tid)
            {
                if (Inside) return;
                Index3i it = Obstacle.GetTriangle(tid);
                Vector3d p0 = Obstacle.GetVertex(it.a), p1 = Obstacle.GetVertex(it.b), p2 = Obstacle.GetVertex(it.c);
                for (int k = 0; k < 4 && !Inside; ++k) {
                    Vector3d p = k == 0 ? p0 : k == 1 ? p1 : k == 2 ? p2 : (p0 + p1 + p2) / 3;
                    if (!Union.Contains(p)) continue;
                    for (int i = 0; i < Nt; ++i)
                        if (strictly_inside(Corners[4 * i], Corners[4 * i + 1], Corners[4 * i + 2], Corners[4 * i + 3], p)) { Inside = true; break; }
                }
            }
        }

        /// <summary>
        /// TetrahedraMeet with the faces to test given: the caller may leave out faces it knows to be clear of the tree's
        /// mesh (the old surface, kept clear of it; the new triangles, tested on their own) and list a face shared by two
        /// tetrahedra once
        /// </summary>
        internal static bool TetrahedraMeet(DMeshAABBTree3 tree, IList<Vector3d> corners, List<Triangle3d> faces)
        {
            int nt = corners.Count / 4;
            if (nt == 0) return false;
            AxisAlignedBox3d union = new AxisAlignedBox3d(corners[0]);
            for (int i = 1; i < corners.Count; ++i) union.Contain(corners[i]);
            if (faces.Count > 0 && TrianglesTouch(tree, faces)) return true;
            var visitor = new TetrahedraInsideVisitor {
                Obstacle = tree.Mesh,
                Corners = corners,
                Nt = nt,
                Union = union,
                Inside = false
            };
            tree.DoTraversal(ref visitor);
            return visitor.Inside;
        }

        static bool strictly_inside(Vector3d a, Vector3d b, Vector3d c, Vector3d d, Vector3d p)
        {
            int s = ExactPredicates.Orient3d(a, b, c, d);
            if (s == 0) return false;
            return strictly_inside_with_sign(a, b, c, d, s, p);
        }

        static bool strictly_inside_with_sign(Vector3d a, Vector3d b, Vector3d c, Vector3d d, int s, Vector3d p)
        {
            return ExactPredicates.Orient3d(p, b, c, d) == s && ExactPredicates.Orient3d(a, p, c, d) == s
                && ExactPredicates.Orient3d(a, b, p, d) == s && ExactPredicates.Orient3d(a, b, c, p) == s;
        }

        /// <summary>
        /// (tests) false: run the three KeepClearOf checks (new triangles, swept side faces, swept interior) as
        /// separate AABB tree walks instead of one fused walk with per-triangle closed box cull and cached degeneracy;
        /// bit-identical results.
        /// </summary>
        internal bool KeepClearOfSingleWalk = true;

        // Per-Reducer lazy cache of exact obstacle triangle degeneracy (0 = unknown, 1 = non-degenerate, 2 = degenerate).
        // Stored on Reducer (never on the shared KeepClearOf tree) so PartitionedReduction worker slabs stay thread-safe.
        DMeshAABBTree3 obstacleDegTree;
        int obstacleDegTimestamp = -1;
        byte[] obstacleDegCache;

        void ensure_obstacle_deg_cache()
        {
            if (KeepClearOf == null) {
                obstacleDegTree = null;
                obstacleDegTimestamp = -1;
                obstacleDegCache = null;
                return;
            }
            int ts = KeepClearOf.Mesh.ShapeTimestamp;
            int maxTid = KeepClearOf.Mesh.MaxTriangleID;
            if (obstacleDegTree != KeepClearOf || obstacleDegTimestamp != ts || obstacleDegCache == null || obstacleDegCache.Length < maxTid) {
                obstacleDegTree = KeepClearOf;
                obstacleDegTimestamp = ts;
                obstacleDegCache = new byte[maxTid];
            }
            if (keepNewBoxes == null) {
                keepNewBoxes = new AxisAlignedBox3d[32];
                keepFaceBoxes = new AxisAlignedBox3d[32];
                keepFaceDeg = new bool[32];
                keepTetBoxes = new AxisAlignedBox3d[32];
                keepTetSigns = new int[32];
            }
        }

        AxisAlignedBox3d[] keepNewBoxes;
        AxisAlignedBox3d[] keepFaceBoxes;
        bool[] keepFaceDeg;
        AxisAlignedBox3d[] keepTetBoxes;
        int[] keepTetSigns;

        // Single-walk KeepClearOf visitor combining:
        //   1. newTris touching obstacle (all newTris are pre-verified non-degenerate; exact closed box cull)
        //   2. sweptFaces touching obstacle (per-face exact closed box cull + cached degeneracy)
        //   3. obstacle vertex or centroid strictly inside a non-flat swept tetrahedron (exact closed tet box cull + precomputed Orient3d sign)
        // Per-triangle boxes, swept faces/degeneracies, and non-flat tet signs/boxes are prepared lazily on the first
        // obstacle triangle whose exact box overlaps AllUnion, so collapses clear of the obstacle pay only 1 AABB walk
        // and zero Orient3d / IsDegenerate / swept-face construction.
        struct KeepClearOfVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public Reducer Owner;
            public DMesh3 Obstacle;
            public byte[] ObstacleDegCache;
            public AxisAlignedBox3d AllUnion;

            public int VtxA;
            public int VtxB;
            public Vector3d NewPos;

            public List<Triangle3d> NewTris;
            public int NewCount;
            public bool PreparedNew;
            public AxisAlignedBox3d[] NewBoxes;
            public AxisAlignedBox3d NewUnion;

            public bool CheckSwept;
            public bool PreparedSwept;
            public List<Triangle3d> SweptFaces;
            public AxisAlignedBox3d[] FaceBoxes;
            public bool[] FaceDeg;
            public int FaceCount;
            public AxisAlignedBox3d FaceUnion;

            public List<Vector3d> TetCorners;
            public AxisAlignedBox3d[] TetBoxes;
            public int[] TetSigns;
            public int TetCount;
            public AxisAlignedBox3d TetUnion;

            public bool Hit;

            public bool NextBox(ref AxisAlignedBox3d bx, int depth)
            {
                return !Hit && BoxesTouch(ref bx, ref AllUnion);
            }

            bool get_obstacle_deg(int tid, ref Triangle3d O)
            {
                byte[] cache = ObstacleDegCache;
                if (cache != null && (uint)tid < (uint)cache.Length) {
                    byte state = cache[tid];
                    if (state != 0)
                        return state == 2;
                    bool deg = ExactTriangleIntersection.IsDegenerate(ref O);
                    cache[tid] = deg ? (byte)2 : (byte)1;
                    return deg;
                }
                return ExactTriangleIntersection.IsDegenerate(ref O);
            }

            public void NextTriangle(int tid)
            {
                if (Hit) return;
                Index3i ot = Obstacle.GetTriangle(tid);
                Vector3d p0 = Obstacle.GetVertex(ot.a), p1 = Obstacle.GetVertex(ot.b), p2 = Obstacle.GetVertex(ot.c);
                var ob = new AxisAlignedBox3d(p0); ob.Contain(p1); ob.Contain(p2);

                // Exact closed box cull against AllUnion before any lazy preparation:
                // - Check 1 & 2 test closed triangles inside AllUnion -> disjoint ob cannot intersect.
                // - Check 3 tests strict interior of tets inside AllUnion -> even with 1-ULP rounding of (p0+p1+p2)/3,
                //   a triangle whose box is strictly outside AllUnion by >= 1 ULP cannot place its centroid strictly inside AllUnion.
                if (!BoxesTouch(ref ob, ref AllUnion)) return;

                bool haveO = false, degO = false;
                Triangle3d O = default(Triangle3d);

                // 1. New triangles touch obstacle (exact closed box cull; newTris are already verified non-degenerate)
                if (NewCount > 0) {
                    if (!PreparedNew) {
                        Owner.prepare_keep_new(NewTris, out NewUnion);
                        NewBoxes = Owner.keepNewBoxes;
                        PreparedNew = true;
                    }
                    if (BoxesTouch(ref ob, ref NewUnion)) {
                        for (int i = 0; i < NewCount; ++i) {
                            if (!BoxesTouch(ref ob, ref NewBoxes[i])) continue;
                            if (!haveO) {
                                O = new Triangle3d(p0, p1, p2);
                                degO = get_obstacle_deg(tid, ref O);
                                haveO = true;
                            }
                            Triangle3d A = NewTris[i];
                            if (ExactTriangleIntersection.Intersects(ref A, false, ref O, degO)) { Hit = true; return; }
                        }
                    }
                }

                if (!CheckSwept) return;

                if (!PreparedSwept) {
                    Owner.prepare_keep_swept(VtxA, VtxB, NewPos, out FaceCount, out FaceUnion, out TetCount, out TetUnion);
                    SweptFaces = Owner.sweptFaces;
                    FaceBoxes = Owner.keepFaceBoxes;
                    FaceDeg = Owner.keepFaceDeg;
                    TetCorners = Owner.sweptCorners;
                    TetBoxes = Owner.keepTetBoxes;
                    TetSigns = Owner.keepTetSigns;
                    PreparedSwept = true;
                }

                // 2. Swept side faces touch obstacle (exact closed box cull + cached degeneracy)
                if (FaceCount > 0 && BoxesTouch(ref ob, ref FaceUnion)) {
                    for (int i = 0; i < FaceCount; ++i) {
                        if (!BoxesTouch(ref ob, ref FaceBoxes[i])) continue;
                        if (!haveO) {
                            O = new Triangle3d(p0, p1, p2);
                            degO = get_obstacle_deg(tid, ref O);
                            haveO = true;
                        }
                        Triangle3d F = SweptFaces[i];
                        if (ExactTriangleIntersection.Intersects(ref F, FaceDeg[i], ref O, degO)) { Hit = true; return; }
                    }
                }

                // 3. Obstacle vertex or centroid strictly inside a swept tetrahedron.
                // Test each candidate point directly against the exact closed TetUnion and TetBoxes[i].
                if (TetCount > 0) {
                    for (int k = 0; k < 4; ++k) {
                        Vector3d p = k == 0 ? p0 : k == 1 ? p1 : k == 2 ? p2 : (p0 + p1 + p2) / 3;
                        if (!TetUnion.Contains(ref p)) continue;
                        for (int i = 0; i < TetCount; ++i) {
                            if (!TetBoxes[i].Contains(ref p)) continue;
                            int b4 = 4 * i;
                            if (strictly_inside_with_sign(TetCorners[b4], TetCorners[b4 + 1], TetCorners[b4 + 2], TetCorners[b4 + 3], TetSigns[i], p)) {
                                Hit = true;
                                return;
                            }
                        }
                    }
                }
            }
        }

        void prepare_keep_new(List<Triangle3d> newTris, out AxisAlignedBox3d newUnion)
        {
            int newCount = newTris.Count;
            if (keepNewBoxes.Length < newCount) keepNewBoxes = new AxisAlignedBox3d[Math.Max(newCount, 2 * keepNewBoxes.Length)];
            newUnion = AxisAlignedBox3d.Empty;
            for (int i = 0; i < newCount; ++i) {
                Triangle3d A = newTris[i];
                var bx = new AxisAlignedBox3d(A.V0); bx.Contain(A.V1); bx.Contain(A.V2);
                keepNewBoxes[i] = bx;
                if (i == 0) newUnion = bx; else newUnion.Contain(bx);
            }
        }

        void prepare_keep_swept(int a, int b, Vector3d newPos, out int faceCount, out AxisAlignedBox3d faceUnion, out int tetCount, out AxisAlignedBox3d tetUnion)
        {
            sweptCorners.Clear(); sweptFaces.Clear(); sweptEdges.Clear();
            tetCount = 0;
            tetUnion = AxisAlignedBox3d.Empty;
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            foreach (int tid in gridRingTris) {
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                int s = ExactPredicates.Orient3d(va, vb, vc, newPos);
                if (s == 0) continue;   // flat tet has empty strict interior
                if (keepTetBoxes.Length <= tetCount) {
                    int nextCap = Math.Max(tetCount + 1, 2 * keepTetBoxes.Length);
                    Array.Resize(ref keepTetBoxes, nextCap);
                    Array.Resize(ref keepTetSigns, nextCap);
                }
                sweptCorners.Add(va); sweptCorners.Add(vb); sweptCorners.Add(vc); sweptCorners.Add(newPos);
                var tb = new AxisAlignedBox3d(va); tb.Contain(vb); tb.Contain(vc); tb.Contain(newPos);
                keepTetBoxes[tetCount] = tb;
                keepTetSigns[tetCount] = s;
                if (tetCount == 0) tetUnion = tb; else tetUnion.Contain(tb);
                tetCount++;
            }

            faceCount = 0;
            faceUnion = AxisAlignedBox3d.Empty;
            for (int k = 0; k < 2; ++k) {
                foreach (int eid in mesh.VtxEdgesFast(k == 0 ? a : b)) {
                    if (!sweptEdges.Add(eid)) continue;
                    Index2i ev = mesh.GetEdgeV(eid);
                    Triangle3d f = new Triangle3d(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), newPos);
                    if (keepFaceBoxes.Length <= faceCount) {
                        int nextCap = Math.Max(faceCount + 1, 2 * keepFaceBoxes.Length);
                        Array.Resize(ref keepFaceBoxes, nextCap);
                        Array.Resize(ref keepFaceDeg, nextCap);
                    }
                    sweptFaces.Add(f);
                    var fb = new AxisAlignedBox3d(f.V0); fb.Contain(f.V1); fb.Contain(f.V2);
                    keepFaceBoxes[faceCount] = fb;
                    keepFaceDeg[faceCount] = ExactTriangleIntersection.IsDegenerate(ref f);
                    if (faceCount == 0) faceUnion = fb; else faceUnion.Contain(fb);
                    faceCount++;
                }
            }
        }

        // Combined KeepClearOf check: new triangles touching obstacle, plus (when KeepClearOfSwept) swept side faces
        // touching obstacle and obstacle vertices/centroids strictly inside swept tetrahedra — in one AABB tree walk.
        // Note: PairCoincidentVertices throws InvalidOperationException when KeepClearOf != null (ensure_vertex_pairs),
        // so AllUnion covers a single edge (a, b) with no twin ring.
        bool collapse_meets_obstacle(int a, int b, Vector3d newPos, List<Triangle3d> newTris)
        {
            Debug.Assert(PairCoincidentVertices == false, "collapse_meets_obstacle assumes no twin ring (PairCoincidentVertices forbids KeepClearOf)");
            if (KeepClearOfSingleWalk == false)
                return new_triangles_touch_obstacle(newTris) || (KeepClearOfSwept && collapse_sweeps_obstacle(a, b, newPos));

            ensure_obstacle_deg_cache();

            int newCount = newTris.Count;
            bool checkSwept = KeepClearOfSwept && gridRingTris.Count > 0;

            // Fast exact closed union box of all vertices involved in the collapse (newTris, sweptFaces, sweptCorners):
            // when KeepClearOfSwept is enabled, the 1-ring bounds of a and b plus newPos contain every vertex of all
            // three checks in ~15 vertex reads with zero Orient3d / IsDegenerate / HashSet work on obstacle misses.
            AxisAlignedBox3d allUnion;
            if (checkSwept) {
                allUnion = mesh.GetVtxOneRingBounds(a);
                allUnion.Contain(mesh.GetVtxOneRingBounds(b));
                allUnion.Contain(newPos);
            } else if (newCount > 0) {
                Triangle3d t0 = newTris[0];
                allUnion = new AxisAlignedBox3d(t0.V0); allUnion.Contain(t0.V1); allUnion.Contain(t0.V2);
                for (int i = 1; i < newCount; ++i) {
                    Triangle3d ti = newTris[i];
                    allUnion.Contain(ti.V0); allUnion.Contain(ti.V1); allUnion.Contain(ti.V2);
                }
            } else {
                allUnion = AxisAlignedBox3d.Empty;
            }

            var visitor = new KeepClearOfVisitor {
                Owner = this,
                Obstacle = KeepClearOf.Mesh,
                ObstacleDegCache = obstacleDegCache,
                AllUnion = allUnion,
                VtxA = a,
                VtxB = b,
                NewPos = newPos,
                NewTris = newTris,
                NewCount = newCount,
                CheckSwept = checkSwept,
                Hit = false
            };
            KeepClearOf.DoTraversal(ref visitor);
            return visitor.Hit;
        }

        // the swept region of a collapse to newPos: the tetrahedra (old triangle, newPos) of every triangle around a or b
        // (gridRingTris, the two removed ones included; their chain boundary is the old patch minus the new fan)
        // Faces: the old triangles are clear of KeepClearOf (every collapse keeps them so) and the new ones are tested by the
        // caller, so only the side faces (p, q, newPos) of the edges at a or b remain, each once
        readonly List<Vector3d> sweptCorners = new List<Vector3d>();
        readonly List<Triangle3d> sweptFaces = new List<Triangle3d>();
        readonly HashSet<int> sweptEdges = new HashSet<int>();
        bool collapse_sweeps_obstacle(int a, int b, Vector3d newPos)
        {
            sweptCorners.Clear(); sweptFaces.Clear(); sweptEdges.Clear();
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            foreach (int tid in gridRingTris) {
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                sweptCorners.Add(va); sweptCorners.Add(vb); sweptCorners.Add(vc); sweptCorners.Add(newPos);
            }
            for (int k = 0; k < 2; ++k)
                foreach (int eid in mesh.VtxEdgesFast(k == 0 ? a : b)) {
                    if (!sweptEdges.Add(eid)) continue;
                    Index2i ev = mesh.GetEdgeV(eid);
                    sweptFaces.Add(new Triangle3d(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), newPos));
                }
            return TetrahedraMeet(KeepClearOf, sweptCorners, sweptFaces);
        }

        /// <summary>
        /// (tests) Checks the exact invariant of the localized triangle grid after a partial-mask reduction:
        /// every live triangle touching localSiBoxes is present in triangleGrid with its exact current box,
        /// triInGrid agrees with triangleGrid, and no dead triangle remains in triangleGrid. Returns "" when valid.
        /// </summary>
        internal string CheckLocalTriangleGridInvariant()
        {
            if (triangleGrid == null || triInGrid == null)
                return "triangleGrid or triInGrid is null";
            int limit = Math.Max(mesh.MaxTriangleID, triInGrid.Length);
            int livePresent = 0;
            for (int tid = 0; tid < limit; ++tid) {
                bool present = triangleGrid.TryGetBox(tid, out AxisAlignedBox3d stored);
                bool flag = (uint)tid < (uint)triInGrid.Length && triInGrid[tid];
                if (!mesh.IsTriangle(tid)) {
                    if (present) return "dead triangle " + tid + " still in triangleGrid";
                    if (flag) return "dead triangle " + tid + " still marked in triInGrid";
                    continue;
                }
                AxisAlignedBox3d cur = tri_box(tid);
                bool touches = box_touches_local_si(ref cur);
                if (touches && !present)
                    return "live triangle " + tid + " touching localSiBoxes missing from triangleGrid";
                if (present != flag)
                    return "triInGrid/triangleGrid mismatch for triangle " + tid;
                if (present) {
                    if (stored.Min != cur.Min || stored.Max != cur.Max)
                        return "stale box in triangleGrid for triangle " + tid;
                    livePresent++;
                }
            }
            if (triangleGrid.Count != livePresent)
                return "triangleGrid.Count=" + triangleGrid.Count + " != livePresent=" + livePresent;
            return "";
        }

        // KeepClearOf-only check when localized self-intersection skips si_grid on an unmarked collapse.
        // Note: PairCoincidentVertices throws InvalidOperationException when KeepClearOf != null (ensure_vertex_pairs).
        bool collapse_meets_obstacle_only(int a, int b, int vKeep, Vector3d newPos)
        {
            Debug.Assert(PairCoincidentVertices == false, "collapse_meets_obstacle_only assumes no twin ring (PairCoincidentVertices forbids KeepClearOf)");
            gridRingTris.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(a)) gridRingTris.Add(tid);
            foreach (int tid in mesh.VtxTrianglesFast(b)) gridRingTris.Add(tid);
            List<Triangle3d> newTris = siNewTris;
            newTris.Clear();
            foreach (int tid in gridRingTris) {
                Index3i t = mesh.GetTriangle(tid);
                bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                if (hasA && hasB) continue;
                Index3i nt = t;
                for (int k = 0; k < 3; ++k)
                    if (nt[k] == a || nt[k] == b) nt[k] = vKeep;
                Triangle3d tri = new Triangle3d(
                    nt.a == vKeep ? newPos : mesh.GetVertex(nt.a),
                    nt.b == vKeep ? newPos : mesh.GetVertex(nt.b),
                    nt.c == vKeep ? newPos : mesh.GetVertex(nt.c));
                if (is_finite(ref tri) == false || ExactTriangleIntersection.IsDegenerate(ref tri)) continue;
                newTris.Add(tri);
            }
            return collapse_meets_obstacle(a, b, newPos, newTris);
        }
	}
}

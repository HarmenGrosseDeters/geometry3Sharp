using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Try to fill planar holes in a mesh. The fill is computed by mapping the hole boundary into 2D,
    /// filling using 2D algorithms, and then mapping back to 3D. This allows us to properly handle cases like
    /// nested holes (eg from slicing a torus in half). 
    /// 
    /// PlanarComplex is used to sort the input 2D polyons. 
    /// 
    /// Each planar solid is filled with the ConstrainedDelaunayMesh2 triangulation of its loops, whose points are kept.
    /// The resolution of the fill is controlled by .FillTargetEdgeLen: it adds points of a grid with about that spacing.
    /// 
    /// A loop that does not bound the fill edge for edge, eg because it crosses or touches itself, is counted in
    /// .FailedInsertions and Fill() returns false.
    ///
    /// Usage: construct, AddFillLoop(s), SetPlane, Fill() (or construct from a MeshPlaneCut, which sets loops
    /// and plane). The loop vertices must lie in the plane (within about 1e-6 times the larger side of the loops' bounds in the plane, the merge tolerance), otherwise
    /// the fill cannot be merged and cracks remain. The fill is appended to the mesh in place, as a new
    /// triangle group, even when Fill() returns false, except in one case: the mesh would not take every fill triangle
    /// (it would be the third at an edge, also with other diagonals). Then the mesh is left as it was.
    ///
    /// The sign of PlaneNormal does not matter: the fill of each outer loop is oriented like the triangles at its
    /// rim. Fill() returns false if the rims of that fill disagree, eg a hole loop that runs like its outer loop.
    /// </summary>
    public class PlanarHoleFiller
    {
        public DMesh3 Mesh;

        /// <summary> plane of the holes (set with SetPlane) </summary>
        public Vector3d PlaneOrigin;
        /// <summary> plane normal (set with SetPlane) </summary>
        public Vector3d PlaneNormal;

        /// <summary>
        /// fill mesh will be tessellated to this length, set to
        /// double.MaxValue to use zero-length tessellation
        /// </summary>
        public double FillTargetEdgeLen = double.MaxValue;

        /// <summary>
        /// in some cases fill can succeed but we can't merge w/o creating holes. In
        /// such cases it might be better to not merge at all...
        /// </summary>
        public bool MergeFillBoundary = true;


        /*
         * Error feedback
         */
        /// <summary> true if some fill boundary vertices could not be merged with the hole loops, or a hole loop was dropped </summary>
        public bool OutputHasCracks = false;
        /// <summary> number of polygons that do not bound the fill edge for edge, eg because they cross themselves </summary>
        public int FailedInsertions = 0;
        /// <summary> number of polygons whose fill boundary could not be fully merged with the hole loop </summary>
        public int FailedMerges = 0;
        /// <summary>
        /// number of hole loops that are not cut out of the fill, so that the fill covers area it should not: they cross or
        /// touch another hole of their outer loop or lie in it (SolidRegionInfo.DroppedHoles), or they were filled as pieces of their own
        /// over area of another piece (HolesAsSolids, without the loops that only touch a piece from outside). Fill() returns
        /// false then. Not counted: hole loops that cross each other outside every outer loop
        /// </summary>
        public int DroppedHoleLoops = 0;

        // these will be computed if you don't set them
        Vector3d PlaneX, PlaneY;

        class FillLoop
        {
            public EdgeLoop edgeLoop;
            public Polygon2d poly;
        }
        List<FillLoop> Loops = new List<FillLoop>();
        AxisAlignedBox2d Bounds;

        /// <summary> the fill is appended to mesh; add loops and set the plane before Fill() </summary>
        public PlanarHoleFiller(DMesh3 mesh)
        {
            Mesh = mesh;
            Bounds = AxisAlignedBox2d.Empty;
        }

        /// <summary> fill the cut loops of a MeshPlaneCut (uses its mesh, loops and plane) </summary>
        public PlanarHoleFiller(MeshPlaneCut cut)
        {
            Mesh = cut.Mesh;
            AddFillLoops(cut.CutLoops);
            SetPlane(cut.PlaneOrigin, cut.PlaneNormal);
        }


        /// <summary> set the plane of the holes; the in-plane axes are computed from the normal </summary>
        public void SetPlane(Vector3d origin, Vector3d normal)
        {
            PlaneOrigin = origin;
            PlaneNormal = normal;
            Vector3d.ComputeOrthogonalComplement(1, PlaneNormal, ref PlaneX, ref PlaneY);
        }
        public void SetPlane(Vector3d origin, Vector3d normal, Vector3d planeX, Vector3d planeY)
        {
            PlaneOrigin = origin;
            PlaneNormal = normal;
            PlaneX = planeX;
            PlaneY = planeY;
        }


        /// <summary> add a boundary loop to fill; nested loops (eg an annulus) are sorted into outer and hole polygons </summary>
        public void AddFillLoop(EdgeLoop loop)
        {
            Loops.Add(new FillLoop() { edgeLoop = loop });
        }

        public void AddFillLoops(IEnumerable<EdgeLoop> loops)
        {
            foreach (var loop in loops)
                AddFillLoop(loop);
        }


        /// <summary>
        /// Compute the fill mesh and append it.
        /// This returns false if anything went wrong, eg a hole loop that is not cut out (DroppedHoleLoops). A loop vertex with a
        /// coordinate that is NaN or infinite is refused, and the mesh is not changed.
        /// The Error Feedback properties (.OutputHasCracks, etc) will provide more info.
        /// </summary>
        public bool Fill()
        {
            OutputHasCracks = false;
            foreach (FillLoop loop in Loops) {
                foreach (int vid in loop.edgeLoop.Vertices) {
                    if (Mesh.IsVertex(vid) && Mesh.GetVertex(vid).IsFinite == false)
                        return false;
                }
            }
            compute_polygons();

            // translate/scale fill loops to unit box. This will improve
            // accuracy in the calcs below...
            Vector2d shiftOrigin = Bounds.Center;
            double scale = 1.0 / Bounds.MaxDim;
            // the merge distance of fill and loop vertices: relative to the loops, at least 16 rounding units of the
            // largest loop coordinate (a small hole far from the origin)
            double magnitude = 0;
            foreach (var floop in Loops)
                foreach (int vid in floop.edgeLoop.Vertices)
                    magnitude = Math.Max(magnitude, Mesh.GetVertex(vid).MaxAbs);
            double merge_tol = Math.Max(MathUtil.ZeroTolerancef * Bounds.MaxDim, 16 * MathUtil.Epsilon * magnitude);
            foreach ( var floop in Loops ) {
                floop.poly.Translate(-shiftOrigin);
                floop.poly.Scale(scale * Vector2d.One, Vector2d.Zero);
            }

            Dictionary<PlanarComplex.Element, int> ElemToLoopMap = new Dictionary<PlanarComplex.Element, int>();

            // [TODO] if we have multiple components in input mesh, we could do this per-component.
            // This also helps avoid nested shells creating holes.
            // *However*, we shouldn't *have* to because FindSolidRegions will do the right thing if
            // the polygons have the same orientation

            // add all loops to planar complex
            PlanarComplex complex = new PlanarComplex();
            for (int i = 0; i < Loops.Count; ++i) {
                var elem = complex.Add(Loops[i].poly);
                ElemToLoopMap[elem] = i;
            }

            // sort into separate 2d solids
            PlanarComplex.SolidRegionInfo solids =
                complex.FindSolidRegions(PlanarComplex.FindSolidsOptions.SortPolygons);
            DroppedHoleLoops = solids.DroppedHoles.Count;
            if (DroppedHoleLoops > 0)
                OutputHasCracks = true;      // a dropped loop belongs to no fill and stays open
            foreach (PlanarComplex.Element hole in solids.HolesAsSolids) {
                Polygon2d p = Loops[ElemToLoopMap[hole]].poly;
                for (int i = 0; i < solids.Polygons.Count; ++i) {
                    if (solids.PolygonsSources[i].Outer != hole && share_area(p, solids.Polygons[i])) {
                        DroppedHoleLoops++;
                        break;
                    }
                }
            }

            // fill each 2d solid
            List<Index2i> failed_inserts = new List<Index2i>();
            List<Index2i> failed_merges = new List<Index2i>();
            // appended after all are built, so that nothing is appended if one does not fit
            var fills = new List<(DMesh3 mesh, IndexMap merge)>();
            bool rimsDisagree = false;
            for ( int fi = 0; fi < solids.Polygons.Count; ++fi ) {
                var gpoly = solids.Polygons[fi];
                PlanarComplex.GeneralSolid gsolid = solids.PolygonsSources[fi];

                // [TODO] could do scale/translate here, per-polygon would be more precise

                float planeW = 1.5f;
                int nDivisions = 0;
                if ( FillTargetEdgeLen < double.MaxValue && FillTargetEdgeLen > 0) {
                    int n = MathUtil.ToIntSaturating((planeW / (float)scale) / FillTargetEdgeLen) + 1;
                    nDivisions = (n <= 1) ? 0 : n;
                }

                // convenient list
                List<Polygon2d> polys = new List<Polygon2d>() { gpoly.Outer };
                polys.AddRange(gpoly.Holes);

                // triangulate the region; for each poly we track its vertices in the fill mesh
                int[][] polyVertices;
                bool[] cut;
                DMesh3 FillMesh = PlanarFillMesher.Mesh(polys, gpoly.Contains, planeW, nDivisions,
                    out polyVertices, out cut);
                for ( int pi = 0; pi < polys.Count; ++pi ) {
                    if (cut[pi] == false)
                        failed_inserts.Add(new Index2i(fi, pi));
                }

                //Util.WriteDebugMesh(FillMesh, "c:\\scratch\\CLIPPED_MESH.obj");

                // transform fill mesh back to 3d
                MeshTransforms.PerVertexTransform(FillMesh, (v) => {
                    Vector2d v2 = v.xy;
                    v2 /= scale;
                    v2 += shiftOrigin;
                    return to3D(v2);
                });


                //Util.WriteDebugMesh(FillMesh, "c:\\scratch\\PLANAR_MESH_WITH_LOOPS.obj");
                //Util.WriteDebugMesh(MeshEditor.Combine(FillMesh, Mesh), "c:\\scratch\\FILLED_MESH.obj");

                if (MergeFillBoundary)
                    split_pinches(FillMesh, polyVertices);

                // figure out map between new mesh and original edge loops
                // [TODO] should check that edges (ie sequential verts) are boundary edges on fill mesh
                //    if not, can try to delete nbr tris to repair
                // (without the merge the map only says how the rims run)
                IndexMap mergeMapV = new IndexMap(true);
                var mergedTo = new Dictionary<int, int>();
                {
                    for (int pi = 0; pi < polys.Count; ++pi) {
                        if (polyVertices[pi] == null)
                            continue;
                        int[] fillLoopVerts = polyVertices[pi];
                        int NV = fillLoopVerts.Length;

                        PlanarComplex.Element sourceElem = (pi == 0) ? gsolid.Outer : gsolid.Holes[pi - 1];
                        int loopi = ElemToLoopMap[sourceElem];
                        EdgeLoop sourceLoop = Loops[loopi].edgeLoop;

                        // construct vertex-merge map for this loop
                        List<int> bad_indices = build_merge_map(FillMesh, fillLoopVerts, Mesh, sourceLoop.Vertices,
                            merge_tol, mergeMapV);

                        // (one vertex of the fill for two of the loops, which split_pinches could not divide: the map holds one of them only, the other stays open)
                        bool shared = false;
                        for (int k = 0; k < NV && NV == sourceLoop.Vertices.Length; ++k) {
                            int f = fillLoopVerts[k], to = sourceLoop.Vertices[k];
                            if (mergedTo.TryGetValue(f, out int other) == false)
                                mergedTo[f] = to;
                            else
                                shared |= other != to;
                        }
                        bool errors = shared || (bad_indices != null && bad_indices.Count > 0);
                        if (errors && MergeFillBoundary) {
                            failed_merges.Add(new Index2i(fi, pi));
                            OutputHasCracks = true;
                        }
                    }
                }

                // (without the merge nothing is joined that could run the wrong way: no failure, as before)
                bool reversed = false;
                rimsDisagree |= (orient_like_rim(FillMesh, mergeMapV, out reversed) == false && MergeFillBoundary);
                if (MergeFillBoundary)
                    flip_taken_diagonals(FillMesh, mergeMapV);
                else
                    mergeMapV = new IndexMap(true);
                Vector3d planeNormalHint = PlaneX.Cross(PlaneY);
                if (reversed)
                    planeNormalHint = -planeNormalHint;
                HoleFillNormals.SetNewVertexNormals(FillMesh, FillMesh.VertexIndices(), FillMesh.TriangleIndices(), planeNormalHint);
                fills.Add((FillMesh, mergeMapV));

                // [TODO] should verify that we actually merged all the loops. If there are bad_indices
                // we could fill them
            }

            FailedInsertions = failed_inserts.Count;
            FailedMerges = failed_merges.Count;
            if (all_triangles_fit(fills) == false)
                return false;

            // append the fills to the input mesh
            MeshEditor editor = new MeshEditor(Mesh);
            foreach (var fill in fills)
                editor.AppendMesh(fill.mesh, fill.merge, out _, Mesh.AllocateTriangleGroup());

            if (failed_inserts.Count > 0 || failed_merges.Count > 0 || DroppedHoleLoops > 0 || rimsDisagree)
                return false;

            return true;
        }




        // Where the loops touch themselves or each other, the triangulation has one vertex for several loop vertices. If the fill has a fan of triangles of
        // its own for each of them, each gets a vertex of its own, so that every fan can be merged with its loop vertex
        static void split_pinches(DMesh3 fill, int[][] loops)
        {
            var seen = new HashSet<int>();
            foreach (int[] loop in loops) {
                for (int k = 0; loop != null && k < loop.Length; ++k) {
                    int v = loop[k], next = loop[(k + 1) % loop.Length], prev = loop[(k + loop.Length - 1) % loop.Length];
                    if (fill.IsVertex(v) == false || seen.Add(v) || fill.IsVertex(next) == false || fill.IsVertex(prev) == false)
                        continue;
                    int eid = fill.FindEdge(v, next), last = fill.FindEdge(prev, v);
                    if (eid == DMesh3.InvalidID || last == DMesh3.InvalidID || eid == last
                        || fill.IsBoundaryEdge(eid) == false || fill.IsBoundaryEdge(last) == false)
                        continue;
                    // the fan from the edge to the next vertex round to the one from the previous
                    var fan = new List<int>();
                    for (int tid = fill.GetEdgeT(eid).a; tid != DMesh3.InvalidID; ) {
                        fan.Add(tid);
                        Index3i te = fill.GetTriEdges(tid);
                        int across = DMesh3.InvalidID;
                        for (int j = 0; j < 3; ++j) {
                            Index2i ev = fill.GetEdgeV(te[j]);
                            if (te[j] != eid && (ev.a == v || ev.b == v))
                                across = te[j];
                        }
                        eid = across;
                        Index2i et = fill.GetEdgeT(eid);
                        tid = et.a == tid ? et.b : et.a;
                    }
                    if (eid != last || fan.Count == fill.GetVtxTriangleCount(v))
                        continue;
                    int copy = fill.AppendVertex(fill, v);
                    foreach (int tid in fan) {
                        Index3i t = fill.GetTriangle(tid);
                        for (int j = 0; j < 3; ++j)
                            if (t[j] == v) t[j] = copy;
                        fill.SetTriangle(tid, t);
                    }
                    loop[k] = copy;
                    seen.Add(copy);
                }
            }
        }

        // Turns the fill if it runs like the rim triangles (two neighbours run their shared edge in opposite
        // directions). False if some rim edges say turn and others do not.
        bool orient_like_rim(DMesh3 fill, IndexMap merge, out bool reversed)
        {
            reversed = false;
            int like = 0, against = 0;
            foreach (int eid in fill.BoundaryEdgeIndices()) {
                Index2i e = fill.GetOrientedBoundaryEdgeV(eid);
                if (merge.Contains(e.a) == false || merge.Contains(e.b) == false)
                    continue;
                int rim = Mesh.FindEdge(merge[e.a], merge[e.b]);
                if (rim == DMesh3.InvalidID || Mesh.IsBoundaryEdge(rim) == false)
                    continue;
                if (Mesh.GetOrientedBoundaryEdgeV(rim).a == merge[e.a])
                    like++;
                else
                    against++;
            }
            if (like > 0 && against == 0) {
                fill.ReverseOrientation();
                reversed = true;
            }
            return like == 0 || against == 0;
        }

        // an inner edge of the fill that the mesh already has would get a third triangle: take the other diagonal of
        // its two triangles, if the mesh does not have that one and neither triangle turns over
        void flip_taken_diagonals(DMesh3 fill, IndexMap merge)
        {
            foreach (int eid in new List<int>(fill.EdgeIndices())) {
                Index2i e = fill.GetEdgeV(eid);
                if (fill.IsBoundaryEdge(eid) || mesh_has_edge(merge, e.a, e.b) == false)
                    continue;
                Index2i tris = fill.GetEdgeT(eid), other = fill.GetEdgeOpposingV(eid);
                if (other.a == other.b || mesh_has_edge(merge, other.a, other.b))
                    continue;
                Vector3d normal = area_normal(fill, tris.a) + area_normal(fill, tris.b);
                if (fill.FlipEdge(eid, out _) != MeshResult.Ok)
                    continue;
                if (area_normal(fill, tris.a).Dot(normal) <= 0 || area_normal(fill, tris.b).Dot(normal) <= 0)
                    fill.FlipEdge(eid, out _);
            }
        }

        bool mesh_has_edge(IndexMap merge, int a, int b)
        {
            return merge.Contains(a) && merge.Contains(b) && Mesh.FindEdge(merge[a], merge[b]) != DMesh3.InvalidID;
        }

        static Vector3d area_normal(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            return (mesh.GetVertex(t.b) - a).Cross(mesh.GetVertex(t.c) - a);
        }

        // false if AppendMesh would leave a triangle out because one of its edges already has two
        bool all_triangles_fit(List<(DMesh3 mesh, IndexMap merge)> fills)
        {
            var added = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            foreach (var fill in fills) {
                foreach (int tid in fill.mesh.TriangleIndices()) {
                    Index3i t = fill.mesh.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        int a = t[k], b = t[(k + 1) % 3];
                        // (an edge with a new vertex gets only fill triangles)
                        if (fill.merge.Contains(a) == false || fill.merge.Contains(b) == false)
                            continue;
                        a = fill.merge[a];
                        b = fill.merge[b];
                        long key = ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
                        added.TryGetValue(key, out int count);
                        added[key] = ++count;
                        int eid = Mesh.FindEdge(a, b);
                        int present = (eid == DMesh3.InvalidID) ? 0 : (Mesh.IsBoundaryEdge(eid) ? 1 : 2);
                        if (present + count > 2)
                            return false;
                    }
                }
            }
            return true;
        }

        // (in the unit box of Fill())
        const double OnRing = 1e-9;

        // is there area inside both? true if part of one boundary runs inside the other region, or p is the outer ring of other
        static bool share_area(Polygon2d p, GeneralPolygon2d other)
        {
            var own = new GeneralPolygon2d(p);
            bool allOnOuter = true;
            foreach (Vector2d m in boundary_midpoints(p, other)) {
                if (on_ring(m, other.Outer) == false)
                    allOnOuter = false;
                if (inside_region(m, other))
                    return true;
            }
            foreach (Vector2d m in boundary_midpoints(other.Outer, own)) {
                if (inside_region(m, own))
                    return true;
            }
            return allOnOuter;
        }

        // the midpoints of the pieces into which the rings of 'by' cut the edges of p
        static IEnumerable<Vector2d> boundary_midpoints(Polygon2d p, GeneralPolygon2d by)
        {
            var rings = new List<Polygon2d>(by.Holes) { by.Outer };
            var cuts = new List<double>();
            for (int i = 0; i < p.VertexCount; ++i) {
                Segment2d edge = p.Segment(i);
                Vector2d d = edge.P1 - edge.P0;
                double lengthSqr = d.LengthSquared;
                if (lengthSqr <= OnRing * OnRing)
                    continue;
                cuts.Clear();
                cuts.Add(0);
                cuts.Add(1);
                foreach (Polygon2d ring in rings) {
                    for (int j = 0; j < ring.VertexCount; ++j) {
                        Segment2d cut = ring.Segment(j);
                        Vector2d e = cut.P1 - cut.P0, w = cut.P0 - edge.P0;
                        if (edge.DistanceSquared(cut.P0) <= OnRing * OnRing)
                            cuts.Add(w.Dot(d) / lengthSqr);
                        double cross = d.x * e.y - d.y * e.x;
                        if (cross == 0)
                            continue;
                        double t = (w.x * e.y - w.y * e.x) / cross, u = (w.x * d.y - w.y * d.x) / cross;
                        if (t > 0 && t < 1 && u >= 0 && u <= 1)
                            cuts.Add(t);
                    }
                }
                cuts.Sort();
                for (int k = 1; k < cuts.Count; ++k) {
                    double a = MathUtil.Clamp(cuts[k - 1], 0, 1), b = MathUtil.Clamp(cuts[k], 0, 1);
                    if ((b - a) * (b - a) * lengthSqr > 4 * OnRing * OnRing)
                        yield return edge.P0 + 0.5 * (a + b) * d;
                }
            }
        }

        static bool on_ring(Vector2d v, Polygon2d ring)
        {
            return ring.DistanceSquared(v) <= OnRing * OnRing;
        }

        static bool inside_region(Vector2d v, GeneralPolygon2d region)
        {
            if (on_ring(v, region.Outer) || region.Outer.Contains(v) == false)
                return false;
            foreach (Polygon2d hole in region.Holes) {
                if (on_ring(v, hole) || hole.Contains(v))
                    return false;
            }
            return true;
        }


        /// <summary>
        /// Construct vertex correspondences between fill mesh boundary loop
        /// and input mesh boundary loop. In ideal case there is an easy 1-1 
        /// correspondence. If that is not true, then do a brute-force search
        /// to find the best correspondences we can.
        /// 
        /// Currently only returns unique correspondences. If any vertex
        /// matches with multiple input vertices it is not merged. 
        /// [TODO] we could do better in many cases...
        /// 
        /// Return value is list of indices into fillLoopV that were not merged
        /// </summary>
        List<int> build_merge_map(DMesh3 fillMesh, int[] fillLoopV,
                             DMesh3 targetMesh, int[] targetLoopV,
                             double tol, IndexMap mergeMapV)
        {
            if (fillLoopV.Length == targetLoopV.Length) {
                if (build_merge_map_simple(fillMesh, fillLoopV, targetMesh, targetLoopV, tol, mergeMapV))
                    return null;
            }

            int NF = fillLoopV.Length, NT = targetLoopV.Length;
            bool[] doneF = new bool[NF], doneT = new bool[NT];
            int[] countF = new int[NF], countT = new int[NT];
            List<int> errorV = new List<int>();

            SmallListSet matchF = new SmallListSet(); matchF.Resize(NF);

            // find correspondences
            double tol_sqr = tol*tol;
            for (int i = 0; i < NF; ++i ) {
                if ( fillMesh.IsVertex(fillLoopV[i]) == false ) {
                    doneF[i] = true;
                    errorV.Add(i);
                    continue;
                }
                matchF.AllocateAt(i);
                Vector3d v = fillMesh.GetVertex(fillLoopV[i]);
                for ( int j = 0; j < NT; ++j ) {
                    Vector3d v2 = targetMesh.GetVertex(targetLoopV[j]);
                    if ( v.DistanceSquared(ref v2) < tol_sqr ) {
                        matchF.Insert(i, j);
                    }
                }
            }

            for ( int i = 0; i < NF; ++i ) {
                if (doneF[i]) continue;
                if ( matchF.Count(i) == 1 ) {
                    int j = matchF.First(i);
                    mergeMapV[fillLoopV[i]] = targetLoopV[j];
                    doneF[i] = true;
                }
            }

            for ( int i = 0; i < NF; ++i ) {
                if (doneF[i] == false)
                    errorV.Add(i);
            }

            return errorV;
        }




        /// <summary>
        /// verifies that there is a 1-1 correspondence between the fill and target loops.
        /// If so, adds to mergeMapV and returns true;
        /// </summary>
        bool build_merge_map_simple(DMesh3 fillMesh, int[] fillLoopV, 
                                    DMesh3 targetMesh, int[] targetLoopV, 
                                    double tol, IndexMap mergeMapV )
        {
            if (fillLoopV.Length != targetLoopV.Length)
                return false;
            int NV = fillLoopV.Length;
            for (int k = 0; k < NV; ++k) {
                if (!fillMesh.IsVertex(fillLoopV[k]))
                    return false;
                Vector3d fillV = fillMesh.GetVertex(fillLoopV[k]);
                Vector3d sourceV = Mesh.GetVertex(targetLoopV[k]);
                if (fillV.Distance(sourceV) > tol)
                    return false;
            }
            for (int k = 0; k < NV; ++k)
                mergeMapV[fillLoopV[k]] = targetLoopV[k];
            return true;
        }





        void compute_polygons()
        {
            Bounds = AxisAlignedBox2d.Empty;
            for ( int i = 0; i < Loops.Count; ++i ) {
                EdgeLoop loop = Loops[i].edgeLoop;
                Polygon2d poly = new Polygon2d();

                foreach (int vid in loop.Vertices) {
                    Vector2d v = to2D(Mesh.GetVertex(vid));
                    poly.AppendVertex(v);
                }

                Loops[i].poly = poly;
                Bounds.Contain(poly.Bounds);
            }
        }



        Vector2d to2D(Vector3d v)
        {
            Vector3d dv = v - PlaneOrigin;
            dv -= dv.Dot(PlaneNormal) * PlaneNormal;
            return new Vector2d(PlaneX.Dot(dv), PlaneY.Dot(dv));
        }

        Vector3d to3D(Vector2d v)
        {
            return PlaneOrigin + PlaneX * v.x + PlaneY * v.y;
        }

    }
}

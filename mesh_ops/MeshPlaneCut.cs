using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace g3
{

	/// <summary>
	/// Cut the Mesh with the Plane, in place. The *positive* side, ie (p-o).n &gt; 0, is removed.
    /// If possible, Cut() returns the boundary loop(s) along the cut in CutLoops, and open boundary
	/// pieces in CutSpans (this happens if the cut intersects holes in the mesh; FoundOpenSpans is set).
	/// Also FillHoles() to fill the closed loops (fans, or a planar triangulation where a fan would cross itself). Or use CutLoops and fill yourself.
	///
	/// Cut() returns true (it throws if an edge split fails); check CutLoopsFailed for the loop extraction.
	/// Vertices within 16 * MathUtil.Epsilon times the largest coordinate (of the mesh bounds and the plane origin)
	/// of the plane count as on the plane, ie within the rounding of (p-o).n (use a unit-length normal). Crossing edges are split at the exact plane intersection.
	/// On a plane across an axis (one component of the normal is not 0) the new points have the coordinate of the plane exactly.
	/// Use MeshPlaneCut to trim a mesh or open it along a plane; to cut a mesh with another mesh see
	/// <see cref="MeshMeshCut"/> and <see cref="ExactMeshBoolean"/>.
	///
	/// True from Cut() and FillHoles() does not mean a clean mesh. A plane a tiny distance beside a vertex or a face leaves wall triangles
	/// that are nearly degenerate, and a few cuts cross themselves or touch at one vertex: CutDefects names that. To cut a closed solid
	/// into halves that are checked, or get a failure, use <see cref="gs.SolidPlaneCut"/>.
	/// 
	/// Algorithm is:
	///    1) find all edge crossings
	///    2) Do edge splits at crossings
	///    3) delete all vertices on positive side
    ///    4) (optionally) collapse any degenerate boundary edges 
	///    5) find loops through valid boundary edges (ie connected to splits, or on-plane edges)
	/// 
	/// [TODO] could run into trouble w/ on-plane degenerate triangles. Should optionally
	///   discard any triangles with all vertex distances &lt; epsilon. But this complicates
	///   boundary edge tracking...
	/// 
	/// </summary>
	public class MeshPlaneCut
	{
        // Inputs
		/// <summary> the mesh to cut (modified in place) </summary>
		public DMesh3 Mesh;
		/// <summary> a point on the plane </summary>
		public Vector3d PlaneOrigin;
		/// <summary> plane normal; the side it points to is removed </summary>
		public Vector3d PlaneNormal;

        /// <summary>
        /// a plane cut very near a vertex can result in degenerate edges on the open loops/spans, which 
        /// can cause problems downstream (eg if hole-filling). It is easy for us to collapse these before
        /// we construct the loops. Default true
        /// </summary>
        public bool CollapseDegenerateEdgesOnCut = true;

        /// <summary>
        /// the min-edge-length if we are collapsing degenerate edges, in absolute units. Left at its default
        /// (MathUtil.ZeroTolerancef, about 1e-6), RelativeDegenerateEdgeTol is used instead (upstream used the absolute 1e-6, which collapsed real cut edges
        /// of small meshes, docs/ROBUSTNESS_SWEEP.md R5); any other value is used as given.
        /// </summary>
        public double DegenerateEdgeTol = MathUtil.ZeroTolerancef;

        /// <summary> the min-edge-length of the collapse as a fraction of the diagonal of the mesh bounds (used while DegenerateEdgeTol has its default) </summary>
        public double RelativeDegenerateEdgeTol = 1e-6;

        /// <summary>
        /// the min-edge-length the last Cut() used (DegenerateEdgeTol, or RelativeDegenerateEdgeTol times the diagonal of
        /// the bounds of the vertices that have edges); NaN before the first Cut()
        /// </summary>
        public double EffectiveDegenerateEdgeTol { get; private set; } = double.NaN;

        /// <summary> if non-null, we will only cut the edges of these triangles and remove their vertices </summary>
        public MeshFaceSelection CutFaceSet = null;

        // Outputs
		/// <summary> closed boundary loops along the cut, after Cut() (empty if CutLoopsFailed) </summary>
		public List<EdgeLoop> CutLoops;
        /// <summary> open boundary spans along the cut (where the cut meets holes), after Cut(); not set if CutLoopsFailed </summary>
        public List<EdgeSpan> CutSpans;
        /// <summary> set to true if we could not compute cut loops/spans </summary>
        public bool CutLoopsFailed = false;
        /// <summary> set to true if we found open spans in cut </summary>
        public bool FoundOpenSpans = false;

		/// <summary> after FillHoles(): the new triangles of each loop in CutLoops (null where filling failed) </summary>
		public List<int[]> LoopFillTriangles;

		/// <summary>
		/// after FillHoles(): a triangle of a cap is degenerate (as in MeshRobustRepair.NotCleanReason) or crosses another triangle of Mesh, eg the
		/// caps of nested shells that face the same way. FillHoles() then returns false; the caps stay in Mesh. Only the caps are checked, not the
		/// rest of the cut mesh: use MeshRobustRepair.NotCleanReason for that
		/// </summary>
		public bool CapNotClean { get; private set; }

		/// <summary>
		/// after FillHoles(): what is not clean at the cut, also where FillHoles() returns true. Flags of MeshRobustRepair.FindDefects:
		/// DegenerateTriangles (a triangle at the plane, often from a plane a tiny distance beside a vertex), Bowties (two sheets that meet in one
		/// vertex on the plane) and SelfIntersections (a cap crosses or touches another triangle, or a triangle that the collapse of short cut
		/// edges moved does; not looked for among the caps when one of their triangles is degenerate). None says nothing about the rest of the
		/// mesh: defects of the input, or a hole that is still open, are not reported. For halves that are checked as a whole use <see cref="gs.SolidPlaneCut"/>
		/// </summary>
		public gs.MeshRobustRepair.Defects CutDefects { get; private set; }

		/// <summary> on a plane across an axis, vertices of Mesh that count as on the plane are moved onto it (by the rounding of their distance) </summary>
		internal bool SnapVerticesOnPlane = false;

		/// <summary> (after Cut) SnapVerticesOnPlane changed a vertex </summary>
		internal bool SnappedVertices { get; private set; }

		// from Cut(): a vertex whose signed distance is below it counts as on the plane
		double on_plane_tol = 0;

		// from Cut() for CutDefects: the vertices on the plane, and those that the collapse of short edges kept
		Func<int, bool> on_plane;
		HashSet<int> collapsed_vertices = new HashSet<int>();

		/// <summary>
		/// Cut mesh with the plane through origin with the given normal (any direction; the side the normal
		/// points to is removed). Call Cut() to run.
		/// </summary>
		public MeshPlaneCut(DMesh3 mesh, Vector3d origin, Vector3d normal)
		{
			Mesh = mesh;
			PlaneOrigin = origin;
			PlaneNormal = normal;
		}


		public virtual ValidationStatus Validate()
		{
			// [TODO]
			return ValidationStatus.Ok;
		}


		// rel times the diagonal of the bounds. Where the diagonal overflows (corners finite, extent beyond about 1e308), from the half
		// extent scaled by its largest component, rel applied first, so that the relative tolerance stays finite (before, Vector3d.IsFinite
		// tested the sum of the components, which kept most such bounds out and used the absolute tolerance)
		static double relative_to_diagonal(AxisAlignedBox3d bounds, double rel)
		{
			double d = bounds.DiagonalLength;
			if (double.IsInfinity(d) == false)
				return rel * d;
			Vector3d h = 0.5 * bounds.Max - 0.5 * bounds.Min;
			double m = h.MaxAbs;
			return (rel * m) * 2 * Math.Sqrt((h.x / m) * (h.x / m) + (h.y / m) * (h.y / m) + (h.z / m) * (h.z / m));
		}

		/// <summary>
		/// Split the edges that cross the plane, remove the triangles on the positive side, and find the cut
		/// boundary loops/spans (CutLoops, CutSpans, CutLoopsFailed, FoundOpenSpans). Modifies Mesh in place.
		/// A triangle that lies in the plane is kept, except on a closed mesh (without CutFaceSet) where its normal points
		/// against PlaneNormal: the solid it bounds is on the removed side, so it would be left as a sheet without a volume.
		/// Returns true; throws an Exception if an edge split fails.
		/// </summary>
		public virtual bool Cut()
		{
			double invalidDist = double.MinValue;
			bool closedInput = CutFaceSet == null && Mesh.IsClosed();
			collapsed_vertices.Clear();
			// (the results of an earlier cut and fill of this instance)
			CutLoops = null;
			CutSpans = null;
			CutLoopsFailed = FoundOpenSpans = false;
			LoopFillTriangles = null;
			CapNotClean = false;
			CutDefects = gs.MeshRobustRepair.Defects.None;

            MeshEdgeSelection CutEdgeSet = null;
            MeshVertexSelection CutVertexSet = null;
            if (CutFaceSet != null) {
                CutEdgeSet = new MeshEdgeSelection(Mesh, CutFaceSet);
                CutVertexSet = new MeshVertexSelection(Mesh, CutEdgeSet);
            }

			// tolerances relative to the mesh (the bounds of the vertices that have edges: an unused far vertex must not
			// widen them): the degenerate-edge length to the bounds diagonal, the on-plane test to the rounding of the
			// signed distances. fl((v-o).n) with |v|,|o| <= M and a unit n is off by at most about 7 eps M (the subtraction
			// and the dot product); 16 eps M also covers the rounding of a transformed plane origin and normal. Upstream
			// used MathUtil.Epsilon absolute, below that rounding at UTM coordinates (slivers at t ~ 1e-10).
			AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
			foreach (int vid in Mesh.VertexIndices())
				if (Mesh.GetVtxEdgeCount(vid) > 0)
					bounds.Contain(Mesh.GetVertex(vid));
			EffectiveDegenerateEdgeTol = DegenerateEdgeTol;
			double zeroTol = MathUtil.Epsilon;
			if (bounds.Max.x >= bounds.Min.x && bounds.Min.IsFinite && bounds.Max.IsFinite && PlaneOrigin.IsFinite) {
				if (DegenerateEdgeTol == MathUtil.ZeroTolerancef)
					EffectiveDegenerateEdgeTol = relative_to_diagonal(bounds, RelativeDegenerateEdgeTol);
				double maxAbs = Math.Max(bounds.Min.MaxAbs, Math.Max(bounds.Max.MaxAbs, PlaneOrigin.MaxAbs));
				zeroTol = 16 * MathUtil.Epsilon * maxAbs;
			}
			on_plane_tol = zeroTol;

			// compute signs; a vertex within zeroTol of the plane gets sign 0 exactly, so that the on-plane test below
			// and the removal of the positive side (sign > 0) agree (a vertex with a positive noise sign was removed with
			// its whole one-ring, and the cut boundary missed the cut edges)
			int MaxVID = Mesh.MaxVertexID;
			double[] signs = new double[MaxVID];
			gParallel.ForEach(Interval1i.Range(MaxVID), (vid) => {
				if (Mesh.IsVertex(vid)) {
					Vector3d v = Mesh.GetVertex(vid);
					double f = (v - PlaneOrigin).Dot(PlaneNormal);
					signs[vid] = (Math.Abs(f) < zeroTol) ? 0 : f;
				} else
					signs[vid] = invalidDist;
			});

			int axis = plane_axis();
			SnappedVertices = false;
			if (SnapVerticesOnPlane && axis >= 0) {
				foreach (int vid in Mesh.VertexIndices()) {
					if (signs[vid] == 0) {
						Vector3d v = Mesh.GetVertex(vid);
						SnappedVertices |= v[axis] != PlaneOrigin[axis];
						v[axis] = PlaneOrigin[axis];
						Mesh.SetVertex(vid, v);
					}
				}
			}

			// a closed piece of two triangles on both sides of the plane is clipped first: its edges cannot be split
			clip_two_triangle_pieces(ref signs);

			HashSet<int> ZeroEdges = new HashSet<int>();
			HashSet<int> ZeroVertices = new HashSet<int>();
			HashSet<int> OnCutEdges = new HashSet<int>();

			// have to skip processing of new edges. If edge id
			// is > max at start, is new. Otherwise if in NewEdges list, also new.
			int MaxEID = Mesh.MaxEdgeID;
			HashSet<int> NewEdges = new HashSet<int>();

            IEnumerable<int> edgeItr = Interval1i.Range(MaxEID);
            if (CutEdgeSet != null)
                edgeItr = CutEdgeSet;

            // cut existing edges with plane, using edge split
            foreach (int eid in edgeItr) { 
				if (Mesh.IsEdge(eid) == false)
					continue;
				if (eid >= MaxEID || NewEdges.Contains(eid))
					continue;

				Index2i ev = Mesh.GetEdgeV(eid);
				double f0 = signs[ev.a];
				double f1 = signs[ev.b];

				// If both signs are 0, this edge is on-contour
				// If one sign is 0, that vertex is on-contour
				int n0 = (f0 == 0) ? 1 : 0;
				int n1 = (f1 == 0) ? 1 : 0;
				if (n0 + n1 > 0) {
					if (n0 + n1 == 2)
						ZeroEdges.Add(eid);
					else
						ZeroVertices.Add((n0 == 1) ? ev[0] : ev[1]);
					continue;
				}

				// no crossing
				if (f0 * f1 > 0)
					continue;
				// (no point on the plane: the plane or a corner is not finite)
				if (!MathUtil.IsFinite(f0) || !MathUtil.IsFinite(f1))
					continue;

				DMesh3.EdgeSplitInfo splitInfo;
				// split at the plane intersection, so that the attributes of the new vertex are those of that point
				double t = f0 / (f0 - f1);
				MeshResult result = Mesh.SplitEdge(eid, out splitInfo, t);
				if (result != MeshResult.Ok) {
					throw new Exception("MeshPlaneCut.Cut: failed in SplitEdge");
					//return false;
				}

				Vector3d newPos = point_on_plane(Mesh.GetVertex(ev.a), Mesh.GetVertex(ev.b), t);
				Mesh.SetVertex(splitInfo.vNew, newPos);
				if (splitInfo.vNew < MaxVID)       // (a free id of the mesh was used again)
					signs[splitInfo.vNew] = 0;

				NewEdges.Add(splitInfo.eNewBN);
				NewEdges.Add(splitInfo.eNewCN);  OnCutEdges.Add(splitInfo.eNewCN);
				if (splitInfo.eNewDN != DMesh3.InvalidID) {
					NewEdges.Add(splitInfo.eNewDN);
					OnCutEdges.Add(splitInfo.eNewDN);
				}
			}

            bool OnPlane(int vid) => vid >= MaxVID || signs[vid] == 0;    // (a new vertex of an edge split is on the plane)
            on_plane = OnPlane;
            bool inward = closedInput && faces_inward(bounds);

            // remove one-rings of all positive-side vertices. 
            IEnumerable<int> vertexSet = Interval1i.Range(MaxVID);
            if (CutVertexSet != null)
                vertexSet = CutVertexSet;
            foreach ( int vid in vertexSet ) { 
				if (signs[vid] > 0 && Mesh.IsVertex(vid))
					Mesh.RemoveVertex(vid, true, false);
			}

            // (#3325) on a closed mesh, a triangle in the plane that faces the kept side has the solid on the removed side:
            // kept, it stays as a sheet that FillHoles caps a second time
            if (closedInput)
                remove_faces_in_plane(OnPlane, bounds, inward ? -PlaneNormal : PlaneNormal);

            // collapse degenerate edges if we got em
            // (OnCutEdges also has the edge from a new vertex to the corner of the triangle that is beside the plane. Collapsed, it would take that corner to the
            // plane, and the walls there could close the loop before the cap does)
            HashSet<int> InPlane(HashSet<int> edges) => new HashSet<int>(edges.Where(eid => Mesh.IsEdge(eid) && OnPlane(Mesh.GetEdgeV(eid).a) && OnPlane(Mesh.GetEdgeV(eid).b)));
            HashSet<int> cutInPlane = InPlane(OnCutEdges), zeroInPlane = InPlane(ZeroEdges);
            HasShortCutEdges = cutInPlane.Any(is_short) || zeroInPlane.Any(is_short);
            LargestCollapseMove = 0;
            if (CollapseDegenerateEdgesOnCut) {
                collapse_degenerate_edges(cutInPlane, zeroInPlane);
            }


			// ok now we extract boundary loops, but restricted
			// to either the zero-edges we found, or the edges we created! bang!!
			Func<int, bool> CutEdgeFilterF = (eid) => {
				if (OnCutEdges.Contains(eid) || ZeroEdges.Contains(eid))
					return true;
				return false;
			};
			try {
				MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh, false);
				loops.EdgeFilterF = CutEdgeFilterF;
				loops.Compute();

				CutLoops = loops.Loops;
                CutSpans = loops.Spans;
				CutLoopsFailed = false;
                FoundOpenSpans = CutSpans.Count > 0;

			} catch {
				CutLoops = new List<EdgeLoop>();
				CutSpans = new List<EdgeSpan>();
				CutLoopsFailed = true;
			}

            return true;

		} // Cut()



        // Two triangles on the same three vertices (a closed piece without volume): splitting one of their edges would leave two
        // edges between the new vertex and the third one, so SplitEdge refuses. Where such a piece crosses the plane, both
        // triangles are replaced by its part on the kept side, again closed, so it adds no cut loop. The new vertices are on the
        // plane: their entries in signs are 0.
        void clip_two_triangle_pieces(ref double[] signs)
        {
            var pieces = new List<Index2i>();
            foreach (int tid in Mesh.TriangleIndices()) {
                // (two shared edges mean the same three vertices, so the third edge is shared too)
                Index3i nb = Mesh.GetTriNeighbourTris(tid);
                if (nb.a > tid && nb.a == nb.b
                        && (CutFaceSet == null || CutFaceSet.IsSelected(tid) || CutFaceSet.IsSelected(nb.a)))
                    pieces.Add(new Index2i(tid, nb.a));
            }

            foreach (Index2i piece in pieces) {
                Index3i t = Mesh.GetTriangle(piece.a);
                Vector3d f = new Vector3d(signs[t.a], signs[t.b], signs[t.c]);
                if (!(Math.Min(f.x, Math.Min(f.y, f.z)) < 0 && Math.Max(f.x, Math.Max(f.y, f.z)) > 0))
                    continue;

                // the polygon on the kept side, 3 or 4 corners in the order of the first triangle
                var p = new List<int>(4);
                for (int j = 0; j < 3; ++j) {
                    int k = (j + 1) % 3;
                    if (f[j] <= 0)
                        p.Add(t[j]);
                    if ((f[j] < 0 && f[k] > 0) || (f[j] > 0 && f[k] < 0)) {
                        int vid = append_between(t[j], t[k], f[j] / (f[j] - f[k]));
                        if (vid >= signs.Length)
                            Array.Resize(ref signs, Mesh.MaxVertexID);
                        signs[vid] = 0;
                        p.Add(vid);
                    }
                }

                int g0 = Mesh.GetTriangleGroup(piece.a), g1 = Mesh.GetTriangleGroup(piece.b);
                Mesh.RemoveTriangle(piece.a, false, false);
                Mesh.RemoveTriangle(piece.b, false, false);
                if (p.Count == 3) {
                    Mesh.AppendTriangle(p[0], p[1], p[2], g0);
                    Mesh.AppendTriangle(p[0], p[2], p[1], g1);
                } else {
                    // the other diagonal on the back, so that no edge gets more than two triangles
                    Mesh.AppendTriangle(p[0], p[1], p[2], g0);
                    Mesh.AppendTriangle(p[0], p[2], p[3], g0);
                    Mesh.AppendTriangle(p[1], p[0], p[3], g1);
                    Mesh.AppendTriangle(p[1], p[3], p[2], g1);
                }
            }
        }

        // The crossing of the segment ab with the plane, at parameter t. A coordinate that a and b share stays as it is (its rounded interpolation can be
        // off by a unit in the last place), and on a plane across an axis that coordinate is the plane's: so a flat face of an earlier cut
        // across an axis stays flat in later cuts, and the points of this cut are in the plane exactly.
        Vector3d point_on_plane(Vector3d a, Vector3d b, double t)
        {
            Vector3d p = (1 - t) * a + (t) * b;
            int axis = plane_axis();
            for (int j = 0; j < 3; ++j) {
                if (j == axis)
                    p[j] = PlaneOrigin[j];
                else if (a[j] == b[j])
                    p[j] = a[j];
            }
            return p;
        }

        // the axis the plane is across (0, 1, 2), if its normal has only that component, else -1
        int plane_axis()
        {
            int axis = -1;
            for (int j = 0; j < 3; ++j) {
                if (PlaneNormal[j] == 0)
                    continue;
                if (axis >= 0)
                    return -1;
                axis = j;
            }
            return axis;
        }

        // a new vertex at parameter t between the vertices a and b, with their attributes
        int append_between(int a, int b, double t)
        {
            NewVertexInfo u = Mesh.GetVertexAll(a), w = Mesh.GetVertexAll(b);
            float s = (float)t;
            u.v = point_on_plane(u.v, w.v, t);
            if (u.bHaveN)
                u.n = ((1 - s) * u.n + s * w.n).Normalized;
            if (u.bHaveC)
                u.c = (1 - s) * u.c + s * w.c;
            if (u.bHaveUV)
                u.uv = (1 - s) * u.uv + s * w.uv;
            return Mesh.AppendVertex(u);
        }

        // the triangles with all corners on the plane that face against n. The normal of a triangle below the degenerate area
        // (1e-12 of the squared diagonal) can be rounding noise: it goes only with a neighbour in the plane, after the larger ones.
        void remove_faces_in_plane(Func<int, bool> onPlane, AxisAlignedBox3d bounds, Vector3d n)
        {
            double diag = relative_to_diagonal(bounds, 1);
            var remove = new HashSet<int>();
            var small = new List<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                if (!(onPlane(t.a) && onPlane(t.b) && onPlane(t.c)))
                    continue;
                if (scaled_area_vector(t.a, t.b, t.c, diag).Length < SliverArea)
                    small.Add(tid);
                else if (faces_against(tid, n))
                    remove.Add(tid);
            }
            bool grew = remove.Count > 0;
            while (grew) {
                grew = false;
                foreach (int tid in small) {
                    Index3i nb = Mesh.GetTriNeighbourTris(tid);
                    if (!remove.Contains(tid) && (remove.Contains(nb.a) || remove.Contains(nb.b) || remove.Contains(nb.c))) {
                        remove.Add(tid);
                        grew = true;
                    }
                }
            }
            foreach (int tid in remove)
                Mesh.RemoveTriangle(tid, true, false);
        }

        // the closed mesh encloses a negative volume: its normals point into the solid
        bool faces_inward(AxisAlignedBox3d bounds)
        {
            double diag = relative_to_diagonal(bounds, 1);
            Vector3d o = 0.5 * bounds.Min + 0.5 * bounds.Max;
            double volume = 0;
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector3d a = Mesh.GetVertex(t.a) - o;
                volume += new Vector3d(a.x / diag, a.y / diag, a.z / diag).Dot(scaled_area_vector(t.a, t.b, t.c, diag));
            }
            return volume < 0;
        }

        // twice the area below which a triangle is degenerate, for scaled_area_vector (NotCleanReason: area below 1e-12 diag^2)
        const double SliverArea = 2e-12;

        // twice the area vector of the vertices a, b, c in units of diag
        Vector3d scaled_area_vector(int a, int b, int c, double diag)
        {
            return scaled_area_vector(Mesh.GetVertex(a), Mesh.GetVertex(b), Mesh.GetVertex(c), diag);
        }

        static Vector3d scaled_area_vector(Vector3d o, Vector3d b, Vector3d c, double diag)
        {
            Vector3d u = b - o, v = c - o;
            return new Vector3d(u.x / diag, u.y / diag, u.z / diag).Cross(new Vector3d(v.x / diag, v.y / diag, v.z / diag));
        }

        // the triangle's normal points against n. The edges are scaled to about 1 first: GetTriNormal is zero for edges below
        // 2.2e-16 (its normalize threshold) or above 1e154 (overflow). A triangle without area faces nowhere (false).
        bool faces_against(int tid, Vector3d n)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            Mesh.GetTriVertices(tid, ref a, ref b, ref c);
            Vector3d u = b - a, v = c - a;
            double mu = u.MaxAbs, mv = v.MaxAbs;
            if (mu == 0 || mv == 0)
                return false;
            return new Vector3d(u.x / mu, u.y / mu, u.z / mu).Cross(new Vector3d(v.x / mv, v.y / mv, v.z / mv)).Dot(n) < 0;
        }

        // |a - b| > tol. In squares where neither overflows (as upstream); else from the half difference scaled by its largest component
        // (coordinates beyond about 1e154: tol2 or the squared length is infinite, and every edge was collapsed)
        static bool longer_than(Vector3d a, Vector3d b, double tol, double tol2)
        {
            double d2 = a.DistanceSquared(b);
            if (double.IsInfinity(d2) == false && double.IsInfinity(tol2) == false)
                return d2 > tol2;
            Vector3d h = 0.5 * a - 0.5 * b;
            double m = h.MaxAbs;
            if (m == 0)
                return false;
            return m * Math.Sqrt((h.x / m) * (h.x / m) + (h.y / m) * (h.y / m) + (h.z / m) * (h.z / m)) > 0.5 * tol;
        }

        // after Cut(): an edge on the plane was not longer than EffectiveDegenerateEdgeTol, so CollapseDegenerateEdgesOnCut makes a difference
        internal bool HasShortCutEdges { get; private set; }

        // after Cut(): the largest distance from a point of the cut or a corner in the plane to the vertex that the collapse of short edges left for it
        internal double LargestCollapseMove { get; private set; }

        bool is_short(int eid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
            Mesh.GetEdgeV(eid, ref a, ref b);
            return !longer_than(a, b, EffectiveDegenerateEdgeTol, EffectiveDegenerateEdgeTol * EffectiveDegenerateEdgeTol);
        }

        protected void collapse_degenerate_edges(HashSet<int> OnCutEdges, HashSet<int> ZeroEdges)
        {
            HashSet<int>[] sets = new HashSet<int>[2] { OnCutEdges, ZeroEdges };

            // (a subclass whose own Cut() calls this before the base Cut() ever ran: the upstream absolute tolerance)
            double tol = double.IsNaN(EffectiveDegenerateEdgeTol) ? DegenerateEdgeTol : EffectiveDegenerateEdgeTol;
            double tol2 = tol * tol;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
            int collapsed = 0;
            var moved = new Dictionary<int, List<Vector3d>>();       // (where the points that a vertex stands for were)
            do {
                collapsed = 0;
                foreach (var edge_set in sets) {
                    foreach (int eid in edge_set) {
                        if (Mesh.IsEdge(eid) == false)
                            continue;
                        Mesh.GetEdgeV(eid, ref a, ref b);
                        if (longer_than(a, b, tol, tol2))
                            continue;

                        Index2i ev = Mesh.GetEdgeV(eid);
                        DMesh3.EdgeCollapseInfo collapseInfo;
                        MeshResult result = Mesh.CollapseEdge(ev.a, ev.b, out collapseInfo);
                        if (result == MeshResult.Ok) {
                            collapsed++;
                            collapsed_vertices.Add(collapseInfo.vKept);
                            int kept = collapseInfo.vKept, gone = collapseInfo.vRemoved;
                            Vector3d at = Mesh.GetVertex(kept);
                            List<Vector3d> points;
                            if (!moved.TryGetValue(kept, out points))
                                moved.Add(kept, points = new List<Vector3d>());
                            points.Add(kept == ev.a ? b : a);
                            if (moved.TryGetValue(gone, out List<Vector3d> before))
                                points.AddRange(before);
                            moved.Remove(gone);
                            foreach (Vector3d q in points)
                                LargestCollapseMove = Math.Max(LargestCollapseMove, at.Distance(q));
                        }
                    }
                }
            } while (collapsed != 0);
        }





		/// <summary>
		/// Fill the closed loops in CutLoops. A loop gets a fan to its centroid where the fan cannot cross itself and has no triangle without area. The others are
		/// triangulated in the plane (ConstrainedDelaunayMesh2, no new vertices): a loop that is not star-shaped seen from its
		/// centroid or has an edge in line with it, and nested loops of alternating orientation (a cut through a torus or a tube), where the outer loop and its
		/// holes are filled together. The triangles of such a fill are in the LoopFillTriangles entry of the outer loop (the
		/// holes' entries are empty). Where it fails (eg a section that crosses itself), and for nested loops of equal
		/// orientation, the loops get fans. CutSpans are not filled. Returns false if any loop could not be filled (see
		/// LoopFillTriangles), or if a cap is degenerate or crosses the mesh or another cap (see CapNotClean).
		/// </summary>
		public bool FillHoles(int constantGroupID = -1)
		{
			bool bAllOk = true;

			int n = CutLoops.Count;
			Polygon2d[] polys = project_loops();
			List<int>[] groups = find_planar_groups(polys);
			var planar = new int[n][];
			var tried = new bool[n];

			fill_diagonal = double.NaN;
			if (groups != null) {
				AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
				foreach (int vid in Mesh.VertexIndices())
					bounds.Contain(Mesh.GetVertex(vid));
				fill_diagonal = relative_to_diagonal(bounds, 1);
			}

			// in loop order, so that the fans before the first planar fill are as they always were
			LoopFillTriangles = new List<int[]>(n);
			for ( int i = 0; i < n; ++i ) {
				List<int> group = groups?[i];
				if ( group != null && !tried[group[0]] ) {
					tried[group[0]] = true;
					int[] tids = fill_group(group, polys, constantGroupID);
					if ( tids != null ) {
						foreach (int j in group)
							planar[j] = new int[0];
						planar[group[0]] = tids;
					}
				}
				if ( planar[i] != null ) {
					LoopFillTriangles.Add(planar[i]);
					continue;
				}
				SimpleHoleFiller filler = new SimpleHoleFiller(Mesh, CutLoops[i]);
				int gid = (constantGroupID >= 0) ? constantGroupID : Mesh.AllocateTriangleGroup();
				if ( filler.Fill(gid) ) {
					if ( filler.NewVertex != DMesh3.InvalidID ) {
						Mesh.SetVertex(filler.NewVertex, middle_on_plane(CutLoops[i], Mesh.GetVertex(filler.NewVertex)));
						HoleFillNormals.SetNewVertexNormal(Mesh, filler.NewVertex, filler.NewTriangles);
					}
					LoopFillTriangles.Add(filler.NewTriangles);
				} else {
					bAllOk = false;
					LoopFillTriangles.Add(null);
				}
			}

			CapNotClean = has_bad_cap(out bool touches);
			CutDefects = find_cut_defects(touches);
			return bAllOk && !CapNotClean;

		} // FillHoles


		// all corners of the loop are on the plane as Cut() decides it. Not so where the loop goes around a part that was not cut (CutFaceSet), or where the
		// mesh was moved after Cut()
		bool is_on_plane(EdgeLoop loop)
		{
			foreach (int vid in loop.Vertices)
				if (!(Math.Abs((Mesh.GetVertex(vid) - PlaneOrigin).Dot(PlaneNormal)) < on_plane_tol))
					return false;
			return true;
		}


		// where FillHoles() puts the middle of a fan: on a plane across an axis exactly, if its loop is there
		Vector3d middle_on_plane(EdgeLoop loop, Vector3d mean)
		{
			int axis = plane_axis();
			if (axis >= 0 && is_on_plane(loop))
				mean[axis] = PlaneOrigin[axis];
			return mean;
		}


		/// <summary>
		/// Fill the loops with the caps of other, reversed, so that the two cut faces are the same triangles with the same corners bit for bit. other is the cut,
		/// filled by FillHoles(), of a copy of the same mesh (with the same ids) with the same plane from the other side. The ids of both cuts agree but for
		/// what each removed, so a corner keeps its id. Returns false as FillHoles() does, and where the caps do not fit
		/// (the collapse of short cut edges went another way here); Mesh then has a part of them.
		/// </summary>
		internal bool FillHolesLike(MeshPlaneCut other, int constantGroupID)
		{
			// (a cap has the corners of its loops, and only a fan one more, in the middle)
			var corners = new HashSet<int>();
			foreach (EdgeLoop loop in other.CutLoops)
				corners.UnionWith(loop.Vertices);
			var added = new List<int>();
			var centers = new Dictionary<int, int>();
			foreach (int[] tids in other.LoopFillTriangles) {
				foreach (int tid in tids) {
					Index3i t = other.Mesh.GetTriangle(tid);
					for (int j = 0; j < 3; ++j) {
						Vector3d v = other.Mesh.GetVertex(t[j]);
						if (!corners.Contains(t[j])) {
							int center;
							if (!centers.TryGetValue(t[j], out center))
								centers.Add(t[j], center = Mesh.AppendVertex(v));
							t[j] = center;
						} else if (!Mesh.IsVertex(t[j]) || !Mesh.GetVertex(t[j]).Equals(v))
							return false;
					}
					int copy = Mesh.AppendTriangle(new Index3i(t.a, t.c, t.b), constantGroupID);
					if (copy < 0)
						return false;
					added.Add(copy);
				}
			}
			if (centers.Count > 0)
				HoleFillNormals.SetNewVertexNormals(Mesh, centers.Values, added);
			// (all in the first entry: which loop a triangle fills is not needed here)
			LoopFillTriangles = new List<int[]>();
			for (int i = 0; i < CutLoops.Count; ++i)
				LoopFillTriangles.Add(i == 0 ? added.ToArray() : new int[0]);
			foreach (EdgeLoop loop in CutLoops)
				foreach (int eid in loop.Edges)
					if (Mesh.IsBoundaryEdge(eid))
						return false;
			CapNotClean = has_bad_cap(out bool touches);
			CutDefects = find_cut_defects(touches);
			return !CapNotClean;
		}


		// the bounds of the triangles whose corners are finite
		AxisAlignedBox3d finite_bounds()
		{
			AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
			foreach (int tid in Mesh.TriangleIndices()) {
				Index3i t = Mesh.GetTriangle(tid);
				Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
				if (!a.IsFinite || !b.IsFinite || !c.IsFinite)       // (a bad corner elsewhere does not switch the check off)
					continue;
				bounds.Contain(a);
				bounds.Contain(b);
				bounds.Contain(c);
			}
			return bounds;
		}


		// (tests) has_bad_cap compares all pairs with overlapping boxes; the pairs of a cap triangle and a wall that it compared otherwise, or -1
		internal bool CapCheckAllPairs;
		internal long CapWallPairs = -1;

		// a cap triangle below the degenerate area, one that lies on another cap triangle, or one that another triangle of the mesh crosses. Two caps can be
		// a rounding apart, so they are compared as they lie in the plane (projected); a crossing wall is possible only where a part of the mesh
		// was not cut (CutFaceSet). Only triangles that reach the caps' range of distances from the plane can cross a cap, the others are left out
		// (touches: a triangle crosses or only touches a cap; false if a cap was found bad before that test)
		bool has_bad_cap(out bool touches)
		{
			touches = false;
			var cap = new HashSet<int>();
			foreach (int[] tids in LoopFillTriangles)
				if (tids != null)
					cap.UnionWith(tids);
			if (cap.Count == 0)
				return false;
			AxisAlignedBox3d bounds = finite_bounds();
			double diag = relative_to_diagonal(bounds, 1);
			if (!(diag > 0 && diag <= double.MaxValue))
				return false;
			Vector3d normal = PlaneNormal.Normalized, axisX = Vector3d.Zero, axisY = Vector3d.Zero;
			Vector3d.ComputeOrthogonalComplement(1, normal, ref axisX, ref axisY);
			double Height(int vid) => (Mesh.GetVertex(vid) - PlaneOrigin).Dot(normal);
			Interval1d range = Interval1d.Empty;
			Vector3d first = Vector3d.Zero;
			foreach (int tid in cap) {
				Index3i t = Mesh.GetTriangle(tid);
				if (!(scaled_area_vector(t.a, t.b, t.c, diag).Length >= SliverArea))      // (also a corner that is not finite)
					return true;
				first = Mesh.GetVertex(t.a);
				for (int j = 0; j < 3; ++j)
					range.Contain(Height(t[j]));
			}
			double rounding = 8 * MathUtil.Epsilon * Math.Max(PlaneOrigin.MaxAbs, Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs));

			bool Reaches(Index3i t)
			{
				double a = Height(t.a), b = Height(t.b), c = Height(t.c);
				if (double.IsNaN(a + b + c) || double.IsInfinity(a + b + c))      // (the exact tests need finite corners)
					return false;
				return Math.Min(a, Math.Min(b, c)) <= range.b + 4 * rounding && Math.Max(a, Math.Max(b, c)) >= range.a - 4 * rounding;
			}
			// (nearly always: then only the pairs of a cap and another triangle are left. The joins below are quadratic in the corners of straight sides)
			CapWallPairs = -1;
			if (!CapCheckAllPairs && caps_are_apart(cap, normal, axisX, axisY, first)) {
				bool? crossing = any_wall_crossing(cap, new Matrix3d(axisX, axisY, normal, true), Reaches, rounding, out touches);
				if (crossing != null)
					return crossing.Value;
			}

			DMesh3 near = DMesh3.WithoutNormals(), flat = DMesh3.WithoutNormals();
			Dictionary<int, int> nearVertex = new Dictionary<int, int>(), flatVertex = new Dictionary<int, int>();
			var nearCap = new HashSet<int>();
			foreach (int tid in Mesh.TriangleIndices()) {
				Index3i t = Mesh.GetTriangle(tid);
				if (!Reaches(t))
					continue;
				int added = copy_triangle(t, near, nearVertex, p => p);
				if (cap.Contains(tid)) {
					nearCap.Add(added);
					copy_triangle(t, flat, flatVertex, p => new Vector3d((p - first).Dot(axisX), (p - first).Dot(axisY), 0));
				}
			}
			if (any_crossing(flat, t => true, rounding, out _))
				return touches = true;
			return any_crossing(near, nearCap.Contains, rounding, out touches);
		}

		// the cap triangles are proved to meet only in corners and edges that they share: in space (projected along a coordinate axis, which is exact), and as
		// they lie in the plane, as has_bad_cap compares them. Not proved for a corner that is not finite (its triangle can have an infinite area)
		bool caps_are_apart(HashSet<int> cap, Vector3d normal, Vector3d axisX, Vector3d axisY, Vector3d first)
		{
			Vector2d flat(Vector3d p) => new Vector2d((p - first).Dot(axisX), (p - first).Dot(axisY));
			var triangles = new List<Index3i>(cap.Count);
			var index = new Dictionary<int, int>();
			var corners = new List<Vector3d>();
			foreach (int tid in cap) {
				Index3i t = Mesh.GetTriangle(tid);
				for (int j = 0; j < 3; ++j) {
					int v;
					if (!index.TryGetValue(t[j], out v)) {
						index.Add(t[j], v = corners.Count);
						corners.Add(Mesh.GetVertex(t[j]));
						if (!corners[v].IsFinite || !flat(corners[v]).IsFinite)
							return false;
					}
					t[j] = v;
				}
				triangles.Add(t);
			}
			int drop = Math.Abs(normal.x) >= Math.Abs(normal.y) && Math.Abs(normal.x) >= Math.Abs(normal.z) ? 0 : (Math.Abs(normal.y) >= Math.Abs(normal.z) ? 1 : 2);
			var projected = new Vector2d[corners.Count];
			for (int i = 0; i < projected.Length; ++i)
				projected[i] = new Vector2d(corners[i][(drop + 1) % 3], corners[i][(drop + 2) % 3]);
			if (!ExactMeshCapCheck.CoversOnce(triangles, projected))
				return false;
			for (int i = 0; i < projected.Length; ++i)
				projected[i] = flat(corners[i]);
			return ExactMeshCapCheck.CoversOnce(triangles, projected);
		}

		// any_crossing for the pairs of a cap triangle and another one (of those that reach the caps), or null if there are too many to compare
		// (ExactMeshCapCheck.Limit)
		bool? any_wall_crossing(HashSet<int> cap, Matrix3d frame, Func<Index3i, bool> reaches, double rounding, out bool touches)
		{
			touches = false;
			var walls = new ExactMeshCapCheck.Walls(frame, cap.Select(triangle));
			foreach (int tid in Mesh.TriangleIndices()) {
				if (cap.Contains(tid) || !reaches(Mesh.GetTriangle(tid)))
					continue;
				Triangle3d t = triangle(tid);
				if (!ExactTriangleIntersection.IsDegenerate(ref t))
					walls.Add(tid, t.V0, t.V1, t.V2);
			}
			var hits = new List<int>();
			CapWallPairs = 0;
			foreach (int tid in cap) {
				Triangle3d t = triangle(tid);
				hits.Clear();
				walls.Near(t.V0, t.V1, t.V2, hits);
				CapWallPairs += hits.Count;
				if (CapWallPairs > ExactMeshCapCheck.Limit(cap.Count)) {
					CapWallPairs = -1;
					return null;
				}
				foreach (int hit in hits) {
					Triangle3d wall = triangle(hit);
					if (!Remesher.pair_intersects(Mesh.GetTriangle(tid), ref t, Mesh.GetTriangle(hit), ref wall))
						continue;
					touches = true;
					if (more_than_a_touch(t, wall, rounding))
						return true;
				}
			}
			return false;
		}

		// the defects at the cut (CutDefects). All other triangles are as they were in the input
		gs.MeshRobustRepair.Defects find_cut_defects(bool capTouches)
		{
			var defects = gs.MeshRobustRepair.Defects.None;
			if (capTouches)
				defects |= gs.MeshRobustRepair.Defects.SelfIntersections;
			if (on_plane == null)
				return defects;
			double diag = relative_to_diagonal(gs.MeshRepairMetrics.TriangleBounds(Mesh), 1);
			bool sliver = false, bowtie = false;
			foreach (int vid in Mesh.VertexIndices()) {
				if (!on_plane(vid))
					continue;
				bowtie = bowtie || Mesh.IsBowtieVertex(vid);
				if (sliver)
					continue;
				foreach (int tid in Mesh.VtxTrianglesItr(vid)) {
					Index3i t = Mesh.GetTriangle(tid);
					if (!(scaled_area_vector(t.a, t.b, t.c, diag).Length >= SliverArea))
						sliver = true;
				}
			}
			if (sliver)
				defects |= gs.MeshRobustRepair.Defects.DegenerateTriangles;
			if (bowtie)
				defects |= gs.MeshRobustRepair.Defects.Bowties;
			if ((defects & gs.MeshRobustRepair.Defects.SelfIntersections) == 0 && moved_triangle_crosses())
				defects |= gs.MeshRobustRepair.Defects.SelfIntersections;
			return defects;
		}

		// a triangle around a vertex that the collapse of short edges kept crosses or touches another one, as MeshRepairMetrics.HasSelfIntersections
		// decides. Usually these are few, so a tree of their boxes is enough. The caps are left out: has_bad_cap compared them with all others
		bool moved_triangle_crosses()
		{
			if (collapsed_vertices.Count == 0)
				return false;
			var cap = new HashSet<int>();
			foreach (int[] tids in LoopFillTriangles)
				if (tids != null)
					cap.UnionWith(tids);
			bool Tested(int tid)
			{
				Triangle3d t = triangle(tid);
				return !cap.Contains(tid) && t.V0.IsFinite && t.V1.IsFinite && t.V2.IsFinite && !ExactTriangleIntersection.IsDegenerate(ref t);
			}
			var moved = new List<int>();
			var place = new Dictionary<int, int>();
			var boxes = new List<AxisAlignedBox3d>();
			foreach (int vid in collapsed_vertices) {
				if (!Mesh.IsVertex(vid))
					continue;
				foreach (int tid in Mesh.VtxTrianglesItr(vid)) {
					if (place.ContainsKey(tid) || !Tested(tid))
						continue;
					place.Add(tid, moved.Count);
					moved.Add(tid);
					boxes.Add(Mesh.GetTriBounds(tid));
				}
			}
			if (moved.Count == 0)
				return false;
			var tree = new TriangleBoxTree(boxes);
			var hits = new List<int>();
			foreach (int tid in Mesh.TriangleIndices()) {
				hits.Clear();
				tree.Query(Mesh.GetTriBounds(tid), hits);
				if (hits.Count == 0 || !Tested(tid))
					continue;
				int own = place.TryGetValue(tid, out int k) ? k : -1;
				Triangle3d a = triangle(tid);
				foreach (int hit in hits) {
					if (hit <= own)       // (itself, or a pair of two moved ones for the second time)
						continue;
					Triangle3d b = triangle(moved[hit]);
					if (Remesher.pair_intersects(Mesh.GetTriangle(tid), ref a, Mesh.GetTriangle(moved[hit]), ref b))
						return true;
				}
			}
			return false;
		}

		Triangle3d triangle(int tid)
		{
			var t = new Triangle3d();
			Mesh.GetTriVertices(tid, ref t.V0, ref t.V1, ref t.V2);
			return t;
		}

		int copy_triangle(Index3i t, DMesh3 to, Dictionary<int, int> vertex, Func<Vector3d, Vector3d> map)
		{
			for (int j = 0; j < 3; ++j) {
				int v;
				if (!vertex.TryGetValue(t[j], out v))
					vertex.Add(t[j], v = to.AppendVertex(map(Mesh.GetVertex(t[j]))));
				t[j] = v;
			}
			return to.AppendTriangle(t);
		}

		// two triangles of mesh, one of them with counts(), cross by more than a touch
		// (touches: such a pair crosses or touches as it is)
		static bool any_crossing(DMesh3 mesh, Func<int, bool> counts, double rounding, out bool touches)
		{
			// (stops at the first such pair: a part that is stored twice has very many)
			int touched = 0;        // (set from several threads, always to 1)
			bool crosses = gs.MeshRepairMetrics.HasIntersectionWith(mesh, counts, (ta, tb) => {
				System.Threading.Volatile.Write(ref touched, 1);
				Triangle3d a = new Triangle3d(), b = new Triangle3d();
				mesh.GetTriVertices(ta, ref a.V0, ref a.V1, ref a.V2);
				mesh.GetTriVertices(tb, ref b.V0, ref b.V1, ref b.V2);
				return more_than_a_touch(a, b, rounding);
			});
			touches = touched != 0;
			return crosses;
		}

		// the triangles intersect also with both shrunk by a millionth, or by the rounding of their
		// corners if that is more. So two boxes side by side, or a hollow with a corner in the plane, do not count
		static bool more_than_a_touch(Triangle3d a, Triangle3d b, double rounding)
		{
			bool Shrink(ref Triangle3d t)
			{
				Vector3d u = t.V1 - t.V0, v = t.V2 - t.V0, o = t.V0;
				double longest = Math.Max(u.MaxAbs, Math.Max(v.MaxAbs, (v - u).MaxAbs));
				double height = longest * (u / longest).Cross(v / longest).Length / 2;      // (at most the smallest height)
				double f = Math.Max(1e-6, 4 * rounding / height);
				if (!(f < 0.1))
					return false;       // (as thin as the rounding: no evidence)
				t.V0 = o + f * (u + v);
				t.V1 = o + (1 - 2 * f) * u + f * v;
				t.V2 = o + f * u + (1 - 2 * f) * v;
				return true;
			}
			return Shrink(ref a) && Shrink(ref b) && ExactTriangleIntersection.Intersects(ref a, ref b);
		}

		// the diagonal of the mesh bounds, set by FillHoles() before the planar fills
		double fill_diagonal;

		// (#3325) Points of a loop that lie on one line up to their rounding (a straight CAD edge) give the triangulation in
		// the plane a triangle below the degenerate area. Its longest edge is flipped where the neighbour across it is in the
		// fill too and both new triangles keep the fill's orientation and are above that area. The vertices and the covered
		// region stay the same, a fill without slivers too. It ends: every flip lowers the number of slivers (the margin of
		// 0.1 % covers the rounding of an area computed from another corner).
		void flip_slivers(List<int> tids)
		{
			double diag = fill_diagonal;
			if (!(diag > 0 && diag <= double.MaxValue))
				return;
			Vector3d AreaVector(int a, int b, int c) => scaled_area_vector(a, b, c, diag);
			Vector3d normal = Vector3d.Zero;
			foreach (int tid in tids) {
				Index3i t = Mesh.GetTriangle(tid);
				normal += AreaVector(t.a, t.b, t.c);
			}
			var fill = new HashSet<int>(tids);
			bool flipped = true;
			while (flipped) {
				flipped = false;
				foreach (int tid in tids) {
					Index3i t = Mesh.GetTriangle(tid);
					double area = AreaVector(t.a, t.b, t.c).Length;
					if (area >= SliverArea)
						continue;
					int longest = 0;
					double max = -1;
					for (int j = 0; j < 3; ++j) {
						double len = (Mesh.GetVertex(t[j]) - Mesh.GetVertex(t[(j + 1) % 3])).MaxAbs;
						if (len > max) { max = len; longest = j; }
					}
					int a = t[longest], b = t[(longest + 1) % 3], c = t[(longest + 2) % 3];
					int eid = Mesh.FindEdge(a, b);
					Index2i et = Mesh.GetEdgeT(eid);
					int other = (et.a == tid) ? et.b : et.a;
					if (other == DMesh3.InvalidID || !fill.Contains(other))
						continue;
					int d = IndexUtil.find_tri_other_vtx(a, b, Mesh.GetTriangle(other).array);
					Vector3d n0 = AreaVector(a, d, c), n1 = AreaVector(d, b, c);
					if (n0.Dot(normal) > 0 && n1.Dot(normal) > 0 && Math.Min(n0.Length, n1.Length) > 1.001 * SliverArea
							&& Mesh.FlipEdge(eid, out _) == MeshResult.Ok)
						flipped = true;
				}
			}
		}


		// the loops in plane coordinates, scaled by one power of two to about 1, so that 2^k sizes are treated alike
		Polygon2d[] project_loops()
		{
			int n = CutLoops.Count;
			Vector3d normal = PlaneNormal.Normalized, axisX = Vector3d.Zero, axisY = Vector3d.Zero;
			Vector3d.ComputeOrthogonalComplement(1, normal, ref axisX, ref axisY);
			var points = new Vector2d[n][];
			double max = 0;
			for (int i = 0; i < n; ++i) {
				int[] loop = CutLoops[i].Vertices;
				points[i] = new Vector2d[loop.Length];
				for (int j = 0; j < loop.Length; ++j) {
					Vector3d d = Mesh.GetVertex(loop[j]) - PlaneOrigin;
					var p = new Vector2d(axisX.Dot(d), axisY.Dot(d));
					points[i][j] = p;
					max = Math.Max(max, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
				}
			}
			int exponent = 0;
			if (max > 0 && !double.IsInfinity(max)) {
				int biased = (int)((BitConverter.DoubleToInt64Bits(max) >> 52) & 0x7FF);
				exponent = biased - 1023;
			}
			var polys = new Polygon2d[n];
			for (int i = 0; i < n; ++i) {
				polys[i] = new Polygon2d();
				foreach (Vector2d p in points[i])
					polys[i].AppendVertex(new Vector2d(ExactPoint3.ScaleB(p.x, -exponent), ExactPoint3.ScaleB(p.y, -exponent)));
			}
			return polys;
		}


		// by loop, the group a planar fill takes it in (the outer loop first, then its holes), or null for a fan
		List<int>[] find_planar_groups(Polygon2d[] polys)
		{
			int n = polys.Length;
			var area = new double[n];
			var parent = new int[n];
			var depth = new int[n];
			var firstX = new double[n];
			var order = new int[n];
			for (int i = 0; i < n; ++i) {
				area[i] = polys[i].SignedArea;
				parent[i] = -1;
				firstX[i] = polys[i][0].x;
				order[i] = i;
			}
			Array.Sort(firstX, order);

			// the parent of a loop is the smallest loop around it (cut loops do not cross, so one vertex decides); only the loops
			// whose first vertex is within the x range of a loop are tested against it
			for (int j = 0; j < n; ++j) {
				AxisAlignedBox2d box = polys[j].Bounds;
				int k = Array.BinarySearch(firstX, box.Min.x);
				if (k < 0)
					k = ~k;
				while (k > 0 && firstX[k - 1] >= box.Min.x)
					--k;
				for (; k < n && firstX[k] <= box.Max.x; ++k) {
					int i = order[k];
					Vector2d v = polys[i][0];
					if (i == j || v.y < box.Min.y || v.y > box.Max.y || Math.Abs(area[j]) <= Math.Abs(area[i]) || !polys[j].Contains(v))
						continue;
					depth[i]++;
					// (equal areas: the lower index, whatever the order of the search)
					if (parent[i] < 0 || Math.Abs(area[j]) < Math.Abs(area[parent[i]]))
						parent[i] = j;
				}
			}
			// a solid with a hole has loops of opposite orientation; equal ones are overlapping or nested shells, left as fans
			for (int i = 0; i < n; ++i) {
				if (parent[i] >= 0 && (area[i] > 0) == (area[parent[i]] > 0))
					return null;
			}

			var holes = new List<int>[n];
			for (int i = 0; i < n; ++i) {
				if (parent[i] >= 0 && depth[i] % 2 != 0)
					(holes[parent[i]] = holes[parent[i]] ?? new List<int>()).Add(i);
			}
			double diag = relative_to_diagonal(finite_bounds(), 1);
			var groups = new List<int>[n];
			for (int outer = 0; outer < n; ++outer) {
				if (depth[outer] % 2 != 0 || (holes[outer] == null && is_fan_safe(polys[outer], area[outer]) && !has_flat_fan(CutLoops[outer], diag)))
					continue;
				var group = new List<int>() { outer };
				if (holes[outer] != null)
					group.AddRange(holes[outer]);
				foreach (int i in group)
					groups[i] = group;
			}
			return groups;
		}


		// no triangle of the fan to the centroid turns against the loop (a triangle without area does not), and a mesh vertex can have
		// that many triangles (DMesh3.vertex_refs_fit)
		static bool is_fan_safe(Polygon2d poly, double area)
		{
			int n = poly.VertexCount;
			if (n >= short.MaxValue)
				return false;
			Vector2d center = Vector2d.Zero;
			for (int i = 0; i < n; ++i)
				center += poly[i];
			center /= n;
			double tolerance = 1e-12 * Math.Abs(area);
			for (int i = 0; i < n; ++i) {
				Vector2d a = poly[i] - center, b = poly[(i + 1) % n] - center;
				double turn = a.x * b.y - a.y * b.x;
				if (area > 0 ? turn < -tolerance : turn > tolerance)
					return false;
			}
			return true;
		}


		// has_bad_cap would refuse the fan of FillHoles() for a triangle below the degenerate area, as where the centroid lies in line with an edge of the
		// loop. The same points and the same numbers as there, so that a fan it accepts stays one
		bool has_flat_fan(EdgeLoop cutLoop, double diag)
		{
			int[] loop = cutLoop.Vertices;
			int n = loop.Length;
			if (n <= 3 || !(diag > 0 && diag <= double.MaxValue))
				return false;
			Vector3d center = Vector3d.Zero;
			foreach (int vid in loop)
				center += Mesh.GetVertex(vid);
			center = middle_on_plane(cutLoop, center * (1.0 / n));
			for (int i = 0; i < n; ++i) {
				if (scaled_area_vector(center, Mesh.GetVertex(loop[(i + 1) % n]), Mesh.GetVertex(loop[i]), diag).Length < SliverArea)
					return true;
			}
			return false;
		}


		// the constrained triangulation of the group's first loop without the others. Returns the added triangles, or null and
		// leaves Mesh as it was
		int[] fill_group(List<int> group, Polygon2d[] polys, int constantGroupID)
		{
			var input = new ConstrainedMesh2Input();
			var vids = new List<int>();
			for (int k = 0; k < group.Count; ++k) {
				int i = group[k];
				var ring = new int[polys[i].VertexCount];
				for (int j = 0; j < ring.Length; ++j) {
					ring[j] = input.Points.Count;
					input.Points.Add(polys[i][j]);
					vids.Add(CutLoops[i].Vertices[j]);
				}
				input.Rings.Add(new Mesh2Ring(ring, hole: k > 0));
			}
			foreach (Vector2d p in input.Points) {
				if (!(Math.Abs(p.x) <= DelaunayMesh2.CoordinateLimit && Math.Abs(p.y) <= DelaunayMesh2.CoordinateLimit))
					return null;
			}

			ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2() { ResolveCrossings = false }.Compute(input);
			if (cdt.Status != Triangulation2Status.Success || cdt.Mesh.Vertices.Count != input.Points.Count || cdt.Mesh.Triangles.Count == 0)
				return null;
			var vertex = new int[input.Points.Count];
			for (int i = 0; i < vertex.Length; ++i)
				vertex[i] = DMesh3.InvalidID;
			for (int i = 0; i < vertex.Length; ++i) {
				int v = cdt.Mesh.InputToVertex[i];
				if (v < 0 || vertex[v] != DMesh3.InvalidID)
					return null;
				vertex[v] = vids[i];
			}
			var triangles = new List<Index3i>(cdt.Mesh.Triangles.Count);
			foreach (Index3i t in cdt.Mesh.Triangles)
				triangles.Add(new Index3i(vertex[t.a], vertex[t.b], vertex[t.c]));

			// orient against the mesh: an edge of the loop is traversed the other way than by its triangle
			bool flip = false, found = false;
			foreach (Index3i t in triangles) {
				for (int j = 0; j < 3 && !found; ++j) {
					int eid = Mesh.FindEdge(t[j], t[(j + 1) % 3]);
					if (eid != DMesh3.InvalidID && Mesh.IsBoundaryEdge(eid)) {
						flip = Mesh.GetOrientedBoundaryEdgeV(eid).a == t[j];
						found = true;
					}
				}
				if (found)
					break;
			}

			var tids = new List<int>(triangles.Count);
			foreach (Index3i t in triangles) {
				int tid = Mesh.AppendTriangle(flip ? new Index3i(t.a, t.c, t.b) : t);
				if (tid < 0)
					break;
				tids.Add(tid);
			}
			if (tids.Count == triangles.Count && closes_loops(Mesh, group, tids)) {
				// (the group id is taken only for a fill that stays)
				int gid = (constantGroupID >= 0) ? constantGroupID : Mesh.AllocateTriangleGroup();
				if (Mesh.HasTriangleGroups) {
					foreach (int tid in tids)
						Mesh.SetTriangleGroup(tid, gid);
				}
				flip_slivers(tids);
				return tids.ToArray();
			}
			foreach (int tid in tids)
				Mesh.RemoveTriangle(tid, false);
			return null;
		}


		// every edge of the loops has its second triangle, and no added triangle turns against a neighbour
		bool closes_loops(DMesh3 mesh, List<int> group, List<int> added)
		{
			foreach (int i in group) {
				foreach (int eid in CutLoops[i].Edges) {
					if (mesh.IsBoundaryEdge(eid))
						return false;
				}
			}
			foreach (int tid in added) {
				Index3i tri = mesh.GetTriangle(tid), edges = mesh.GetTriEdges(tid);
				for (int j = 0; j < 3; ++j) {
					Index2i et = mesh.GetEdgeT(edges[j]);
					int other = et.a == tid ? et.b : et.a;
					if (other == DMesh3.InvalidID)
						return false;
					Index3i o = mesh.GetTriangle(other);
					if (IndexUtil.find_tri_ordered_edge(tri[j], tri[(j + 1) % 3], ref o) != DMesh3.InvalidID)
						return false;
				}
			}
			return true;
		}




	}
}

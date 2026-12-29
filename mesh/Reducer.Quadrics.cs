using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        /// <summary>
        /// Quadrics are relative to this point (the mesh bounds center, set by InitializeVertexQuadrics): in
        /// absolute coordinates far from the origin (eg UTM, 5e6) the constant term is ~1e13 and errors drown
        /// in rounding. Subclasses that build or evaluate quadrics (vertQuadrics, OnEdgeCollapse) must use
        /// plane_quadric / evaluate or subtract quadricOrigin (unlike 1.0.324, where they were absolute).
        /// </summary>
        protected Vector3d quadricOrigin = Vector3d.Zero;

        /// <summary>
        /// A power of two (1 for a mesh of extent in [2^-32, 2^32], which is the unchanged arithmetic): the quadrics are built and
        /// evaluated on (p - quadricOrigin) * quadricScale, so that a mesh of any extent has a frame extent of about 1. An area weighted
        /// quadric error is of the size of the extent to the 4th, which overflows a double above an extent of about 1e77 and underflows
        /// below about 2^-268 (every priority was then the same and the order was that of the ids; the result for a 2^k scaled copy was not the
        /// scaled result); the errors, weights and positions in the frame are the old ones times exact powers of two. Subclasses that seed
        /// quadrics (PartitionedReduction) must give the sub-reducers the origin and the scale of the quadrics they seed.
        /// </summary>
        protected double quadricScale = 1;

        // the scale of the frame for a mesh of this bounding box: 1 within [2^-32, 2^32], else the power of two that gives an extent in [1, 2)
        internal static double frame_scale_for(AxisAlignedBox3d bounds)
        {
            double ext = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
            if (!(ext > 0 && ext <= double.MaxValue) || (ext >= 2.3283064365386963e-10 && ext <= 4294967296.0))
                return 1;
            int e = exponent_of(ext);
            if (e < -1000 || e > 1000)
                return 1;           // (the scale and its reciprocal must be normal doubles: a subnormal extent or one near the top of the range stays unscaled)
            return pow2(-e);
        }

        // a limit on an error in the units of the mesh as a limit on the frame error (area weighted: length^4, else length^2)
        double frame_error_limit(double limit)
        {
            // (no limit stays no limit: MaxValue multiplied by a small scale four times would become 0)
            if (quadricScale == 1 || !(limit < double.MaxValue))
                return limit;
            int powers = AreaWeightedQuadrics ? 4 : 2;
            for (int i = 0; i < powers; i++)
                limit *= quadricScale;
            return limit;
        }

        protected QuadricError plane_quadric(Vector3d n, Vector3d p)
        {
            Vector3d local = (p - quadricOrigin) * quadricScale;
            return new QuadricError(ref n, ref local);
        }
        protected double evaluate(ref QuadricError q, Vector3d p)
        {
            Vector3d local = (p - quadricOrigin) * quadricScale;
            return q.Evaluate(ref local);
        }

        // The unit normal and the area of a triangle, without the absolute thresholds of DMesh3.GetTriInfo / GetTriNormal / Vector3d.Normalize
        // (a length of 2.2e-16 or less counts as zero there): those give a zero normal and a zero area for a triangle of edge length below
        // about 1.5e-8, so the quadrics of a small mesh were empty (R14). The threshold is relative: a cross product of at most 2.2e-16 times the
        // squared longest edge is rounding noise (a collinear triangle), and has no normal and no area, as before at a unit size.
        void tri_info(int tid, out Vector3d normal, out double area, out Vector3d centroid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            centroid = (1.0 / 3.0) * (a + b + c);
            // (in the frame of the quadrics: the cross product and the squares of an edge of length below 1e-154 underflow in the mesh's units)
            Vector3d e1 = (b - a) * quadricScale, e2 = (c - a) * quadricScale;
            normal = e1.Cross(e2);
            double longest = Math.Max(e1.LengthSquared, Math.Max(e2.LengthSquared, ((c - b) * quadricScale).LengthSquared));
            double len = unit_direction(ref normal, MathUtil.Epsilon * longest);
            area = 0.5 * len;
        }

        // as MathUtil.Normal (DMesh3.GetTriNormal), the same arithmetic where it is defined, without its absolute thresholds
        // (the edges are normalized first, so the threshold on the cross product of two unit vectors is relative)
        Vector3d tri_normal(int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            Vector3d edge1 = b - a;
            Vector3d edge2 = c - b;
            unit_direction(ref edge1, 0);
            unit_direction(ref edge2, 0);
            Vector3d cross = edge1.Cross(edge2);
            unit_direction(ref cross, MathUtil.Epsilon);
            return cross;
        }

        // Normalizes v in place and returns its length; (0, v zero) for a vector of length 0 or at most minLength, or one that is not finite.
        // The same arithmetic as Vector3d.Normalize for lengths in [1e-150, 1e150]; beyond, the vector is scaled by a power of two first
        // (the squares of its components under- or overflow in Length, and 1/length is infinite for a subnormal length).
        static double unit_direction(ref Vector3d v, double minLength)
        {
            double len = v.Length;
            if (len >= 1e-150 && len <= 1e150) {
                if (!(len > minLength)) {
                    v = Vector3d.Zero;
                    return 0;
                }
                v *= 1.0 / len;
                return len;
            }
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0 && m <= double.MaxValue)) {
                v = Vector3d.Zero;
                return 0;
            }
            int e = exponent_of(m);
            Vector3d w = v * pow2(-e);          // (exact, unless a subnormal component is shifted: then it is only more exact)
            double l = w.Length;
            double result = l * pow2(e);        // (may underflow to 0 or overflow, for a vector at the bottom or top of the double range)
            if (!(result > minLength) || !(result <= double.MaxValue)) {
                v = Vector3d.Zero;
                return 0;
            }
            v = w * (1.0 / l);
            return result;
        }

        // exponent of x > 0 (finite): x in [2^e, 2^(e+1))
        internal static int exponent_of(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e != 0)
                return e - 1023;
            bits = BitConverter.DoubleToInt64Bits(x * 18446744073709551616.0);      // 2^64 (exact)
            return (int)((bits >> 52) & 0x7FF) - 1023 - 64;
        }

        // 2^e exactly for e in [-1022, 1023], else 0 or infinity
        internal static double pow2(int e)
        {
            if (e < -1022) return 0;
            if (e > 1023) return double.PositiveInfinity;
            return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52);
        }

		protected virtual void InitializeVertexQuadrics()
		{
            quadricOrigin = mesh.CachedBounds.Center;
            quadricScale = frame_scale_for(mesh.CachedBounds);
            Vector3d size = mesh.CachedBounds.Diagonal * quadricScale;
            farthestPoint = 0.5 * size + 0.05 * size.Length * Vector3d.One;

			int NT = mesh.MaxTriangleID;
			int NV = mesh.MaxVertexID;
			QuadricError[] triQuadrics = new QuadricError[NT];
			double[] triAreas = new double[NT];
			StageProgressReporter rep = activeProgress;
			int total = NT + NV;
			int done = 0;
			if (rep != null) {
				rep.BeginStage("quadrics", total);
				if (Cancelled())
					return;
			}

            gParallel.BlockStartEndSmall(0, mesh.MaxTriangleID-1, (start_tid, end_tid) => {
                if (rep != null && Cancelled())
                    return;
                Vector3d c, n;
                for (int tid = start_tid; tid <= end_tid; tid++) {
                    if (mesh.IsTriangle(tid)) {
                        tri_info(tid, out n, out triAreas[tid], out c);
                        triQuadrics[tid] = plane_quadric(n, c);
                    }
                }
                if (rep != null)
                    rep.ReportParallelAdd("quadrics", ref done, end_tid - start_tid + 1, total);
			});
            if (rep != null && Cancelled())
                return;

			vertQuadrics = new QuadricError[NV];
            gParallel.BlockStartEndSmall(0, mesh.MaxVertexID-1, (start_vid, end_vid) => {
                if (rep != null && Cancelled())
                    return;
                for (int vid = start_vid; vid <= end_vid; vid++) {
                    vertQuadrics[vid] = QuadricError.Zero;
                    if (mesh.IsVertex(vid)) {
                        foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                            vertQuadrics[vid].Add(AreaWeightedQuadrics ? triAreas[tid] : 1.0, ref triQuadrics[tid]);
                        }
                        //Util.gDevAssert(MathUtil.EpsilonEqual(0, vertQuadrics[i].Evaluate(mesh.GetVertex(i)), MathUtil.Epsilon * 10));
                    }
                }
                if (rep != null)
                    rep.ReportParallelAdd("quadrics", ref done, end_vid - start_vid + 1, total);
			});
            if (rep != null && Cancelled())
                return;

            add_boundary_and_feature_quadrics(triAreas);
            if (rep != null)
                rep.CompleteStage("quadrics", total);
		}


        // do these triangles lie back to back? (most pairs end at the sign, without a square root)
        bool is_rim(int t0, int t1)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero, d = Vector3d.Zero, e = Vector3d.Zero, f = Vector3d.Zero;
            mesh.GetTriVertices(t0, ref a, ref b, ref c);
            mesh.GetTriVertices(t1, ref d, ref e, ref f);
            Vector3d n0 = ((b - a) * quadricScale).Cross((c - a) * quadricScale), n1 = ((e - d) * quadricScale).Cross((f - d) * quadricScale);
            return n0.Dot(n1) < 0 && tri_normal(t0).Dot(tri_normal(t1)) < RimDot;
        }

        // Two vertices count as the two sides of one place of a sheet if they are nearer to each other than this share of their distance from the rim (the
        // sides meet at less than 0.6 degrees)
        const double RimGap = 0.01;

        // The rims of sheets with two sides: edges whose triangles lie back to back and belong to two sides of the same sheet. That a triangle has a double is
        // seen at its third vertex: another vertex, not joined to it by an edge, lies at its place (the sides may be cut into triangles differently; a third vertex
        // that is on the rim itself has none, so the one of the other triangle counts as well). Without this, folds in closed meshes (noise, scans) and thin edges of solids would be held as well, and the surface around
        // them would give way instead
        internal List<int> find_rims()
        {
            var rims = new List<int>();
            // the third vertices whose double is looked for: in cells of a power of two about as large as the search distance, listed in each cell that they reach
            var searched = new List<(int v, double r, int rim)>();
            var cells = new Dictionary<(double size, double x, double y, double z), List<int>>();
            var sizes = new List<double>();
            var held = new List<bool>();
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID || is_rim(et.a, et.b) == false)
                    continue;
                rims.Add(eid);
                Index2i other = mesh.GetEdgeOpposingV(eid);
                held.Add(false);
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d a = in_frame(ev.a), along = in_frame(ev.b) - a;
                double length = along.Length;
                foreach (int v in new[] { other.a, other.b }) {
                    double r = RimGap * (along.Cross(in_frame(v) - a).Length / length);
                    if (MathUtil.IsFinite(r))
                        search(v, r, rims.Count - 1);
                }
            }
            if (searched.Count > 0) {
                foreach (int vid in mesh.VertexIndices()) {
                    if (mesh.GetVtxEdgeCount(vid) == 0)
                        continue;
                    Vector3d p = in_frame(vid);
                    foreach (double size in sizes) {
                        if (cells.TryGetValue((size, cell(p.x, size), cell(p.y, size), cell(p.z, size)), out List<int> near) == false)
                            continue;
                        for (int k = near.Count - 1; k >= 0; --k) {
                            var (v, r, rim) = searched[near[k]];
                            if (held[rim])
                                near.RemoveAt(k);       // (many copies of a sheet at one place: each is asked for once)
                            else if (v != vid && p.DistanceSquared(in_frame(v)) <= r * r && mesh.FindEdge(v, vid) == DMesh3.InvalidID)
                                held[rim] = true;
                        }
                    }
                }
            }
            var result = new List<int>();
            for (int i = 0; i < rims.Count; ++i) {
                if (held[i])
                    result.Add(rims[i]);
            }
            return result;

            Vector3d in_frame(int vid) => (mesh.GetVertex(vid) - quadricOrigin) * quadricScale;
            double cell(double x, double size) => Math.Floor(x / size) + 0.0;        // (+ 0.0: no -0, which has another hash code)

            void search(int v, double r, int rim)
            {
                double size = 1;
                while (size < 2 * r) size *= 2;
                while (size > 4 * r && size > 1e-300) size *= 0.5;
                if (sizes.Contains(size) == false)
                    sizes.Add(size);
                searched.Add((v, r, rim));
                Vector3d p = in_frame(v);
                Vector3d lo = new Vector3d(cell(p.x - r, size), cell(p.y - r, size), cell(p.z - r, size)), hi = new Vector3d(cell(p.x + r, size), cell(p.y + r, size), cell(p.z + r, size));
                foreach (double x in ends(lo.x, hi.x))
                    foreach (double y in ends(lo.y, hi.y))
                        foreach (double z in ends(lo.z, hi.z)) {
                            if (cells.TryGetValue((size, x, y, z), out List<int> list) == false)
                                cells[(size, x, y, z)] = list = new List<int>();
                            list.Add(searched.Count - 1);
                        }
            }

            // (a cell is at least twice the search distance wide, so the search reaches at most two)
            IEnumerable<double> ends(double lo, double hi)
            {
                yield return lo;
                if (hi != lo) yield return hi;
            }
        }

        // the plane through an edge, perpendicular to its triangle t, at both ends
        void add_edge_plane(int eid, int t)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            Vector3d a = mesh.GetVertex(ev.a), fe = (mesh.GetVertex(ev.b) - a) * quadricScale;     // (in the frame: an edge length above 1e154 or below 1e-154 over- or underflows in Length)
            Vector3d m = fe.Cross(tri_normal(t));
            if (unit_direction(ref m, MathUtil.Epsilon * fe.Length) == 0)
                return;
            QuadricError q = plane_quadric(m, a);
            double w = BoundaryQuadricWeight * (AreaWeightedQuadrics ? fe.LengthSquared : 1.0);
            vertQuadrics[ev.a].Add(w, ref q);
            vertQuadrics[ev.b].Add(w, ref q);
        }

        // see BoundaryQuadricWeight and FeatureAngle
        protected virtual void add_boundary_and_feature_quadrics(double[] triAreas)
        {
            bool doBoundary = (PreserveBoundaryShape || HoldBoundaryByPlanes) && BoundaryQuadricWeight > 0;
            bool doFeatures = FeatureAngle > 0 && FeatureQuadricWeight > 0;
            // (the rim of a sheet that has the same triangles on both sides has no boundary edge, but the planes of the triangles leave it as free as a
            // boundary. It is held whatever PreserveBoundaryShape says: it is no boundary, and its vertices can still move)
            bool doRims = BoundaryQuadricWeight > 0 && RimDot > -1;
            if (doRims) {
                foreach (int eid in find_rims())
                    add_edge_plane(eid, mesh.GetEdgeT(eid).a);
            }
            if (doBoundary == false && doFeatures == false)
                return;
            double featureDot = Math.Cos(FeatureAngle * MathUtil.Deg2Rad);
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                // weight comparable to a triangle plane: area-like (edge length^2) or 1
                double w = AreaWeightedQuadrics ? ((b - a) * quadricScale).LengthSquared : 1.0;

                if (doBoundary && et.b == DMesh3.InvalidID)
                    add_edge_plane(eid, et.a);
                if (doFeatures && et.b != DMesh3.InvalidID) {
                    Vector3d n0 = tri_normal(et.a), n1 = tri_normal(et.b);
                    if (n0.Dot(n1) >= featureDot)
                        continue;
                    QuadricError q0 = plane_quadric(n0, a);
                    QuadricError q1 = plane_quadric(n1, a);
                    vertQuadrics[ev.a].Add(FeatureQuadricWeight * w, ref q0);
                    vertQuadrics[ev.a].Add(FeatureQuadricWeight * w, ref q1);
                    vertQuadrics[ev.b].Add(FeatureQuadricWeight * w, ref q0);
                    vertQuadrics[ev.b].Add(FeatureQuadricWeight * w, ref q1);
                }
            }
        }
	}
}

using System;
using System.Collections;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using System.Text;

namespace g3
{
	public class Polygon2d : IDuplicatable<Polygon2d>
    {
        protected List<Vector2d> vertices;
		public int Timestamp;

        public Polygon2d() {
            vertices = new List<Vector2d>();
			Timestamp = 0;
        }

        public Polygon2d(Polygon2d copy)
        {
            vertices = new List<Vector2d>(copy.vertices);
			Timestamp = 0;
        }

        public Polygon2d(IList<Vector2d> copy)
        {
            vertices = new List<Vector2d>(copy);
			Timestamp = 0;
        }

        public Polygon2d(IEnumerable<Vector2d> copy)
        {
            vertices = new List<Vector2d>(copy);
            Timestamp = 0;
        }

        public Polygon2d(Vector2d[] v)
        {
            vertices = new List<Vector2d>(v);
			Timestamp = 0;
        }
        public Polygon2d(VectorArray2d v)
        {
            vertices = new List<Vector2d>(v.AsVector2d());
			Timestamp = 0;
        }


        public Polygon2d(double[] values)
        {
            int N = values.Length / 2;
            vertices = new List<Vector2d>(N);
            for (int k = 0; k < N; ++k)
                vertices.Add(new Vector2d(values[2 * k], values[2 * k + 1]));
            Timestamp = 0;
        }

        public Polygon2d(Func<int,Vector2d> SourceF, int N) 
        {
            vertices = new List<Vector2d>();
            for (int k = 0; k < N; ++k)
                vertices.Add(SourceF(k));
            Timestamp = 0;
        }

        public virtual Polygon2d Duplicate() {
			Polygon2d p = new Polygon2d(this);
			p.Timestamp = this.Timestamp;
			return p;
		}


		public Vector2d this[int key]
		{
			get { return vertices[key]; }
			set { vertices[key] = value; Timestamp++; }
		}

		public Vector2d Start {
			get { return vertices[0]; }
		}

        public ReadOnlyCollection<Vector2d> Vertices {
            get { return vertices.AsReadOnly(); }
        }

        public int VertexCount
        {
            get { return vertices.Count; }
        }

        public void AppendVertex(Vector2d v)
        {
            vertices.Add(v);
			Timestamp++; 
        }
        public void AppendVertices(IEnumerable<Vector2d> v)
        {
            // (read first: v may run over this polygon itself, which cannot grow while it is read)
            vertices.AddRange(v as ICollection<Vector2d> ?? new List<Vector2d>(v));
            Timestamp++;
        }

        public void RemoveVertex(int idx)
        {
            vertices.RemoveAt(idx);
            Timestamp++;
        }


        public void SetVertices(List<Vector2d> newVertices, bool bTakeOwnership)
        {
            if ( bTakeOwnership) {
                vertices = newVertices;
            } else if (ReferenceEquals(vertices, newVertices) == false) {
                // (its own list, handed over before: nothing to copy, and clearing it would lose the points)
                vertices.Clear();
                int N = newVertices.Count;
                for (int i = 0; i < N; ++i)
                    vertices.Add(newVertices[i]);
            }
            Timestamp++;
        }

        internal void ClearVertices()
        {
            vertices.Clear();
            Timestamp++;
        }


        public void Reverse()
		{
			vertices.Reverse();
			Timestamp++;
		}


        public Vector2d GetTangent(int i)
        {
			Vector2d next = vertices[(i+1)%vertices.Count];
			Vector2d prev = vertices[i==0 ? vertices.Count-1 : i-1];
			return (next-prev).Normalized;
        }

        /// <summary>
        /// Normal at vertex i, which is perp to tangent direction, which is not so 
        /// intuitive if edges have very different lengths. 
        /// Points "inward" for clockwise polygon, outward for counter-clockwise
        /// </summary>
		public Vector2d GetNormal(int i)
		{
			return GetTangent(i).Perp;
		}

        /// <summary>
        /// Construct normal at poly vertex by averaging face normals. This is
        /// equivalent (?) to angle-based normal, ie is local/independent of segment lengths.
        /// Points "inward" for clockwise polygon, outward for counter-clockwise
        /// </summary>
        public Vector2d GetNormal_FaceAvg(int i)
        {
            Vector2d next = vertices[(i + 1) % vertices.Count];
            Vector2d prev = vertices[i == 0 ? vertices.Count - 1 : i - 1];
            return face_avg_normal(prev, vertices[i], next);
        }

        static Vector2d face_avg_normal(Vector2d prev, Vector2d v, Vector2d next)
        {
            next -= v; next.Normalize();
            prev -= v; prev.Normalize();

            Vector2d n = (next.Perp - prev.Perp);
            double len = n.Normalize();
            if ( len == 0 ) {
                return (next + prev).Normalized;   // this gives right direction for degenerate angle
            } else {
                return n;
            }
        }

        public AxisAlignedBox2d GetBounds() {
			AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
			box.Contain(vertices);
			return box;
		}
        public AxisAlignedBox2d Bounds {
            get { return GetBounds(); }
        }



        public IEnumerable<Segment2d> SegmentItr() {
			for ( int i = 0; i < vertices.Count; ++i )
				yield return new Segment2d( vertices[i], vertices[ (i+1) % vertices.Count ] );
		}

        public IEnumerable<Vector2d> VerticesItr(bool bRepeatFirstAtEnd)
        {
            int N = vertices.Count;
            for (int i = 0; i < N; ++i)
                yield return vertices[i];
            if (bRepeatFirstAtEnd)
                yield return vertices[0];
        }

        // [RMS] have removed IEnumerable interface because these are ambiguous - should
        //  first vertex be repeated? Has caused too many bugs!
		//public IEnumerator<Vector2d> GetEnumerator() {
		//	for ( int i = 0; i < vertices.Count; ++i )
		//		yield return vertices[i];
		//	yield return vertices[0];
		//}
		//IEnumerator IEnumerable.GetEnumerator() {
		//	for ( int i = 0; i < vertices.Count; ++i )
		//		yield return vertices[i];
		//	yield return vertices[0];
		//}


        public bool IsClockwise {
			get { return SignedArea < 0; }
		}
		public double SignedArea {
			get {
				double fArea = 0;
				int N = vertices.Count;
				if (N == 0)
					return 0;
				// sum relative to the first vertex: the shoelace terms of far-from-origin coordinates
				// cancel catastrophically (a small loop at a large translation loses all digits)
				Vector2d o = vertices[0];
				for (int i = 1; i + 1 < N; ++i) {
					Vector2d v1 = vertices[i] - o;
					Vector2d v2 = vertices[i + 1] - o;
					fArea += v1.x * v2.y - v1.y * v2.x;
				}
				return fArea * 0.5;	
			}
		}
        public double Area {
            get { return Math.Abs(SignedArea); }
        }



        public double Perimeter
        {
            get {
                double fPerim = 0;
				int N = vertices.Count;
				for (int i = 0; i < N; ++i) 
                    fPerim += vertices[i].Distance( vertices[(i+1) % N] );
                return fPerim;
            }
        }
        public double ArcLength { get { return Perimeter; } }



        public void NeighboursP(int iVertex, ref Vector2d p0, ref Vector2d p1)
        {
            int N = vertices.Count;
            p0 = vertices[(iVertex == 0) ? N - 1 : iVertex - 1];
            p1 = vertices[(iVertex + 1) % N];
        }
        public void NeighboursV(int iVertex, ref Vector2d v0, ref Vector2d v1, bool bNormalize = false)
        {
            int N = vertices.Count;
            v0 = vertices[(iVertex == 0) ? N - 1 : iVertex - 1] - vertices[iVertex];
            v1 = vertices[(iVertex + 1) % N] - vertices[iVertex];
            if ( bNormalize ) {
                v0.Normalize();
                v1.Normalize();
            }
        }

        public double OpeningAngleDeg(int iVertex)
        {
            Vector2d e0 = Vector2d.Zero, e1 = Vector2d.Zero;
            NeighboursV(iVertex, ref e0, ref e1, true);
            return Vector2d.AngleD(e0, e1);
        }


		/// <summary>
		/// Compute winding integral at point P
		/// </summary>
		public double WindingIntegral(Vector2d P)
		{
			double sum = 0;
			int N = vertices.Count;
			Vector2d a = vertices[0] - P, b = Vector2d.Zero;
			for (int i = 0; i < N; ++i) {
				b = vertices[(i + 1) % N] - P;
				sum += Math.Atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y);
				a = b;
			}
			return sum / MathUtil.TwoPI;
		}



		/// <summary>
		/// Returns true if point inside polygon, using fast winding-number computation
		/// </summary>
		public bool Contains(Vector2d P)
		{
			// based on http://geomalgorithms.com/a03-_inclusion.html
			// Copyright 2000 softSurfer, 2012 Dan Sunday
			// This code may be freely used and modified for any purpose
			// providing that this copyright notice is included with it.
			// SoftSurfer makes no warranty for this code, and cannot be held
			// liable for any real or imagined damage resulting from its use.
			// Users of this code must verify correctness for their application.
			int nWindingNumber = 0;

			int N = vertices.Count;
			Vector2d a = vertices[0], b = Vector2d.Zero;
			for (int i = 0; i < N; ++i) {
				b = vertices[(i + 1) % N];

				if (a.y <= P.y) {   // y <= P.y (below)
					if (b.y > P.y) {                         // an upward crossing
						if (MathUtil.IsLeft(ref a, ref b, ref P) > 0)  // P left of edge
							++nWindingNumber;                                      // have a valid up intersect
					}
				} else {    // y > P.y  (above)
					if (b.y <= P.y) {                        // a downward crossing
						if (MathUtil.IsLeft(ref a, ref b, ref P) < 0)  // P right of edge
							--nWindingNumber;                                      // have a valid down intersect
					}
				}
				a = b;
			}
			return nWindingNumber != 0;
		}



		public bool Contains(Polygon2d o) {

			// [TODO] fast bbox check?

			int N = o.VertexCount;
			for ( int i = 0; i < N; ++i ) {
				if ( Contains(o[i]) == false )
					return false;
			}

			if ( Intersects(o) )
				return false;

			return true;
		}

        /// <summary>
        /// Checks that all points on a segment are within the area defined by the Polygon2d.
        /// </summary>
        public bool Contains(Segment2d o)
        {
            // [TODO] Add bbox check
            if (Contains(o.P0) == false || Contains(o.P1) == false)
                return false;

            foreach (Segment2d seg in SegmentItr())
            {
                if (seg.Intersects(o))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// True if the boundaries of the two polygons cross or touch. A polygon that lies completely
        /// inside the other gives false; use Contains() for that.
        /// </summary>
        public bool Intersects(Polygon2d o) {
			if ( ! this.GetBounds().Intersects( o.GetBounds() ) )
				return false;

			// on the corners themselves, with the exact predicate: a shared corner or a corner on an edge is not lost in
			// the rounded centre and direction of a Segment2d
			for (int i = 0, N = vertices.Count; i < N; ++i) {
				Vector2d a = vertices[i], b = vertices[(i + 1) % N];
				for (int j = 0, M = o.vertices.Count; j < M; ++j) {
					if (edges_meet(a, b, o.vertices[j], o.vertices[(j + 1) % M]))
						return true;
				}
			}
			return false;
		}

		// do the closed segments ab and cd have a point in common
		static bool edges_meet(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
		{
			// (separate boxes: nothing to decide)
			if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x)
				|| Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
				return false;
			int sc = ExactPredicates.Orient2d(a, b, c), sd = ExactPredicates.Orient2d(a, b, d);
			if (sc * sd > 0)
				return false;
			int sa = ExactPredicates.Orient2d(c, d, a), sb = ExactPredicates.Orient2d(c, d, b);
			// (all four on one line, with boxes that meet: they overlap)
			return sa * sb <= 0;
		}

        /// <summary>
        /// Checks if any point on a segment is within the area defined by the Polygon2d.
        /// A Segment2d holds centre, direction and length, so its ends lie within rounding of the points it was built from:
        /// a segment that only touches the outline, or runs along it, can be missed.
        /// </summary>
        public bool Intersects(Segment2d o)
        {
            // [TODO] Add bbox check
            if (Contains(o.P0) == true || Contains(o.P1) == true)
                return true;

            // [TODO] Add bbox check
            foreach (Segment2d seg in SegmentItr())
            {
                if (seg.Intersects(o))
                    return true;
            }
            return false;
        }



        public List<Vector2d> FindIntersections(Polygon2d o) {
			List<Vector2d> v = new List<Vector2d>();
			if ( ! this.GetBounds().Intersects( o.GetBounds() ) )
				return v;

			foreach ( Segment2d seg in SegmentItr() ) {
				foreach ( Segment2d oseg in o.SegmentItr() ) {
                    // this computes test twice for intersections, but seg.intersects doesn't
                    // create any new objects so it should be much faster for majority of segments (should profile!)
                    if (seg.Intersects(oseg)) {
                        // (the tolerance route, like the prefilter Segment2d.Intersects above, which Find() must agree with)
                        // (IntervalThreshold = double.Epsilon selects the tolerance route, here only as the selector: upstream used 0, which now means the exact route)
                        IntrSegment2Segment2 intr = new IntrSegment2Segment2(seg, oseg) { IntervalThreshold = double.Epsilon };
                        if (intr.Find()) {
                            v.Add(intr.Point0);
                            if (intr.Quantity == 2)
                                v.Add(intr.Point1);
                        }
                    }
				}
			}
			return v;
		}


		public Segment2d Segment(int iSegment)
		{
			return new Segment2d(vertices[iSegment], vertices[(iSegment + 1) % vertices.Count]);
		}

		public Vector2d PointAt(int iSegment, double fSegT) {
			Segment2d seg = new Segment2d(vertices[iSegment], vertices[(iSegment + 1) % vertices.Count]);
			return seg.PointAt(fSegT);
		}

		public Vector2d GetNormal(int iSeg, double segT)
		{
			Segment2d seg = new Segment2d(vertices[iSeg], vertices[(iSeg + 1) % vertices.Count]);
			// an edge of no length (a repeated point) has no normal of its own: that of the next edge with a length
			if (seg.Extent == 0) {
				for (int k = 1; k < vertices.Count; ++k) {
					Vector2d a = vertices[(iSeg + k) % vertices.Count], d = vertices[(iSeg + k + 1) % vertices.Count] - a;
					if (d != Vector2d.Zero)
						return d.Normalized.Perp;
				}
				return Vector2d.Zero;
			}
			double t = ( (segT / seg.Extent) + 1.0) / 2.0;

			Vector2d n0 = GetNormal(iSeg);
			Vector2d n1 = GetNormal((iSeg + 1) % vertices.Count);
			return ((1.0 - t) * n0 + t * n1).Normalized;
		}



		public double DistanceSquared(Vector2d p, out int iNearSeg, out double fNearSegT) 
		{
			iNearSeg = -1;
			fNearSegT = double.MaxValue;
			double dist = double.MaxValue;
			int N = vertices.Count;
			for (int vi = 0; vi < N; ++vi) {
				Segment2d seg = new Segment2d(vertices[vi], vertices[(vi + 1) % N]);
				double t = (p - seg.Center).Dot(seg.Direction);
				double d = double.MaxValue;
				if (t >= seg.Extent)
					d = seg.P1.DistanceSquared(p);
				else if (t <= -seg.Extent)
					d = seg.P0.DistanceSquared(p);
				else
					d = (seg.PointAt(t) - p).LengthSquared;	
				if ( d < dist ) {
					dist = d;
					iNearSeg = vi;
					// (the position of the nearest point: PointAt(iNearSeg, fNearSegT) is at this distance)
					fNearSegT = MathUtil.Clamp(t, -seg.Extent, seg.Extent);
				}
			}
			return dist;
		}
        public double DistanceSquared(Vector2d p) {
            int seg; double segt;
            return DistanceSquared(p, out seg, out segt);
        }


        public double AverageEdgeLength
        {
            get {
                double avg = 0; int N = vertices.Count;
                for (int i = 1; i < N; ++i)
                    avg += vertices[i].Distance(vertices[i - 1]);
                avg += vertices[N - 1].Distance(vertices[0]);
                return avg / N;
            }
        }


		public Polygon2d Translate(Vector2d translate) {
			int N = vertices.Count;
			for (int i = 0; i < N; ++i)
				vertices[i] += translate;
            Timestamp++;
            return this;
		}

        public Polygon2d Rotate(Matrix2d rotation, Vector2d origin) {
            int N = vertices.Count;
            for (int i = 0; i < N; ++i)
                vertices[i] = rotation * (vertices[i] - origin) + origin;
            Timestamp++;
            return this;
        }

        public Polygon2d Scale(Vector2d scale, Vector2d origin) {
			int N = vertices.Count;
			for (int i = 0; i < N; ++i)
				vertices[i] = scale * (vertices[i] - origin) + origin;
            Timestamp++;
            return this;
        }

        public Polygon2d Transform(Func<Vector2d, Vector2d> transformF)
        {
            int N = vertices.Count;
            for (int i = 0; i < N; ++i)
                vertices[i] = transformF(vertices[i]);
            Timestamp++;
            return this;
        }

        public Polygon2d Transform(ITransform2 xform)
        {
            int N = vertices.Count;
            for (int k = 0; k < N; ++k)
                vertices[k] = xform.TransformP(vertices[k]);
            Timestamp++;
            return this;
        }


        /// <summary>
        /// Offset each point by dist along vertex normal direction (ie tangent-perp)
        /// CCW polygon offsets "outwards", CW "inwards".
        /// </summary>
        public void VtxNormalOffset(double dist, bool bUseFaceAvg = false)
        {
            Vector2d[] newv = new Vector2d[vertices.Count];
            if (bUseFaceAvg) {
                for (int k = 0; k < vertices.Count; ++k)
                    newv[k] = vertices[k] + dist * GetNormal_FaceAvg(k);
            } else {
                for (int k = 0; k < vertices.Count; ++k)
                    newv[k] = vertices[k] + dist * GetNormal(k);
            }
            for (int k = 0; k < vertices.Count; ++k)
                vertices[k] = newv[k];

            Timestamp++;
        }


        /// <summary>
        /// offset polygon by fixed distance, by offsetting and intersecting edges.
        /// CCW polygon offsets "outwards", CW "inwards".
        /// </summary>
        public void PolyOffset(double dist)
        {
            // [TODO] possibly can do with half as many normalizes if we do w/ sequential edges,
            //  rather than centering on each v?
            Vector2d[] newv = new Vector2d[vertices.Count];
            // the nearest neighbours that differ from each vertex (a repeated vertex gives no edge direction), in two
            // rounds so that a run of equal vertices across the start is complete
            int N = vertices.Count;
            Vector2d[] nexts = vertices.ToArray(), prevs = vertices.ToArray();
            for (int i = 2 * N - 1; i >= 0; --i) {
                int k = i % N, j = (k + 1) % N;
                nexts[k] = (vertices[j] != vertices[k]) ? vertices[j] : nexts[j];
            }
            for (int i = 0; i < 2 * N; ++i) {
                int k = i % N, j = (k + N - 1) % N;
                prevs[k] = (vertices[j] != vertices[k]) ? vertices[j] : prevs[j];
            }
            for ( int k = 0; k < vertices.Count; ++k ) {
                Vector2d v = vertices[k], next = nexts[k], prev = prevs[k];
                Vector2d dn = (next - v).Normalized;
                Vector2d dp = (prev - v).Normalized;
                // (the two lines relative to the corner: in map coordinates their intersection loses the small offset)
                Line2d ln = new Line2d(dist * dn.Perp, dn);
                Line2d lp = new Line2d(-dist * dp.Perp, dp);

                Vector2d offset = ln.IntersectionPoint(ref lp);
                if (offset == Vector2d.MaxValue) {
                    offset = dist * face_avg_normal(prev, v, next);
                }
                newv[k] = v + offset;
            }
            for (int k = 0; k < vertices.Count; ++k)
                vertices[k] = newv[k];

            Timestamp++;
        }



        // Polygon simplification
        // code adapted from: http://softsurfer.com/Archive/algorithm_0205/algorithm_0205.htm
        // Copyright 2002, softSurfer (www.softsurfer.com)
        // This code may be freely used and modified for any purpose
        // providing that this copyright notice is included with it.
        // SoftSurfer makes no warranty for this code, and cannot be held
        // liable for any real or imagined damage resulting from its use.
        // Users of this code must verify correctness for their application.
        // simplifyDP():
        //  This is the Douglas-Peucker recursive simplification routine
        //  It just marks vertices that are part of the simplified polyline
        //  for approximating the polyline subchain v[j] to v[k].
        //    Input:  tol = approximation tolerance
        //            v[] = polyline array of vertex points
        //            j,k = indices for the subchain v[j] to v[k]
        //    Output: mk[] = array of markers matching vertex array v[]
        static void simplifyDP( double tol, Vector2d[] v, int j, int k, bool[] mk )
		{
			if (k <= j+1) // there is nothing to simplify
				return;

			// check for adequate approximation by segment S from v[j] to v[k]
			int maxi = j;          // index of vertex farthest from S
			double maxd2 = 0;         // distance squared of farthest vertex
			double tol2 = tol * tol;  // tolerance squared
			Segment2d S = new Segment2d(v[j], v[k]);    // segment from v[j] to v[k]

			// test each vertex v[i] for max distance from S
			// Note: this works in any dimension (2D, 3D, ...)
			for (int i = j+1; i < k; i++) {
				double dv2 = S.DistanceSquared(v[i]);
				if (dv2 <= maxd2)
					continue;
				// v[i] is a new max vertex
				maxi = i;
				maxd2 = dv2;
			}
			if (maxd2 > tol2) {       // error is worse than the tolerance
				// split the polyline at the farthest vertex from S
				mk[maxi] = true;      // mark v[maxi] for the simplified polyline
				// recursively simplify the two subpolylines at v[maxi]
				simplifyDP( tol, v, j, maxi, mk );  // polyline v[j] to v[maxi]
				simplifyDP( tol, v, maxi, k, mk );  // polyline v[maxi] to v[k]
			}
			// else the approximation is OK, so ignore intermediate vertices
			return;
		}



		/// <summary>
		/// Removes vertices closer than clusterTol to the one kept before, then those that Douglas-Peucker finds within
		/// lineDeviationTol of the line. With bSimplifyStraightLines = false the points of a straight stretch (on the
		/// segment between the points before and after) are kept, the second step removes only the others.
		/// The polygon is closed, so last points closer than clusterTol to the first are removed too, as long as three stay
		/// </summary>
		public void Simplify( double clusterTol = 0.0001,
		                      double lineDeviationTol = 0.01,
							  bool bSimplifyStraightLines = true )
		{
			int n = vertices.Count;
            if (n < 3)
                return;

			int i, k, pv;            // misc counters
			Vector2d[] vt = new Vector2d[n+1];  // vertex buffer
			bool[] mk = new bool[n+1];
			for ( i = 0; i < n+1; ++i )		// marker buffer
				mk[i] = false;		 

			// STAGE 1.  Vertex Reduction within tolerance of prior vertex cluster
			double clusterTol2 = clusterTol*clusterTol;
			vt[0] = vertices[0];              // start at the beginning
			for (i = 1, k = 1, pv = 0; i < n; i++) {
				if ( (vertices[i] - vertices[pv]).LengthSquared < clusterTol2 )
					continue;
				vt[k++] = vertices[i];
				pv = i;
			}
			// the polygon is closed: last points within clusterTol of the first (eg a repeated first point) belong to it
			while (k > 3 && (vt[k - 1] - vt[0]).LengthSquared < clusterTol2)
				k--;
            bool skip_dp = false;
            if ( k == 1 ) {
                vt[k++] = vertices[1];
                vt[k++] = vertices[2];
                skip_dp = true;
            } else if ( k == 2 ) {
                vt[k++] = vertices[0];
                skip_dp = true;
            }

            // push on start vertex again, because simplifyDP is for polylines, not polygons
            vt[k++] = vertices[0];

            // STAGE 2.  Douglas-Peucker polyline simplification
            int nv = 0;
			if (skip_dp == false && lineDeviationTol > 0) {
				mk[0] = mk[k-1] = true;       // mark the first and last vertices
				simplifyDP( lineDeviationTol, vt, 0, k-1, mk );
                for (i = 0; i < k-1; ++i) {
                    if (mk[i])
                        nv++;
                }
            } else {
				for (i = 0; i < k; ++i )
					mk[i] = true;
                nv = k - 1;
			}

            // polygon requires at least 3 vertices
            if ( nv == 2 ) {
                for (i = 1; i < k-1; ++i ) {
                    if (mk[1] == false)
                        mk[1] = true;
                    else if (mk[k - 2] == false)
                        mk[k - 2] = true;
                }
                nv++;
            } else if ( nv == 1 ) {
                mk[1] = true;
                mk[2] = true;
                nv += 2;
            }

			if (bSimplifyStraightLines == false)
				PolySimplification2.keep_straight_points(vt, k - 1, mk, true);

			// copy marked vertices back to this polygon
			vertices.Clear();      // in place: the Vertices view stays valid
			for (i = 0; i < k-1; ++i) {   // last vtx is copy of first, and definitely marked
				if (mk[i])
					vertices.Add( vt[i] );
			}

			Timestamp++;
			return;
		}




        public void Chamfer(double chamfer_dist, double minConvexAngleDeg = 30, double minConcaveAngleDeg = 30)
        {
            if (IsClockwise)
                throw new Exception("must be ccw?");

            // A repeated point, or an edge shorter than 1e-9 of the polygon's size, is one corner (the first of the two
            // points): skipping both of its ends cut the corner off. Relative, so the same at every scale
            AxisAlignedBox2d box = GetBounds();
            double same = 1e-9 * Math.Max(box.Width, box.Height);
            List<Vector2d> corners = new List<Vector2d>(vertices.Count);
            foreach (Vector2d v in vertices) {
                if (corners.Count == 0 || corners[corners.Count - 1].Distance(v) > same)
                    corners.Add(v);
            }
            while (corners.Count > 1 && corners[corners.Count - 1].Distance(corners[0]) <= same)
                corners.RemoveAt(corners.Count - 1);
            if (corners.Count < 3)
                return;

            List<Vector2d> NewV = new List<Vector2d>();
            int N = corners.Count;

            int iCur = 0;
            do {
                Vector2d center = corners[iCur];

                int iPrev = (iCur == 0) ? N - 1 : iCur - 1;
                Vector2d prev = corners[iPrev];
                int iNext = (iCur + 1) % N;
                Vector2d next = corners[iNext];

                Vector2d cp = prev - center;
                double cpdist = cp.Normalize(0);
                Vector2d cn = next - center;
                double cndist = cn.Normalize(0);

                double angle = Vector2d.AngleD(cp, cn);
                // Perp = (y,-x): for the counter-clockwise polygons required here, a convex (left) turn
                // has cp.Perp.Dot(cn) > 0
                double sign = cp.Perp.Dot(cn);
                bool bConcave = (sign < 0);

                double thresh = (bConcave) ? minConcaveAngleDeg : minConvexAngleDeg;

                // ok not too sharp
                if (angle > thresh) {
                    NewV.Add(center);
                    iCur = iNext;
                    continue;
                }


                double prev_cut_dist = Math.Min(chamfer_dist, cpdist*0.5);
                Vector2d prev_cut = center + prev_cut_dist * cp;
                double next_cut_dist = Math.Min(chamfer_dist, cndist * 0.5);
                Vector2d next_cut = center + next_cut_dist * cn;

                NewV.Add(prev_cut);
                NewV.Add(next_cut);
                iCur = iNext;
            } while (iCur != 0);

            vertices.Clear();      // in place: the Vertices view stays valid
            vertices.AddRange(NewV);
            Timestamp++;
        }




		/// <summary>
		/// Return minimal bounding box of vertices, computed to epsilon tolerance
		/// </summary>
		public Box2d MinimalBoundingBox(double epsilon)
		{
			ContMinBox2 box2 = new ContMinBox2(vertices, epsilon, QueryNumberType.QT_DOUBLE, false);
			return box2.MinBox;
		}



        static public Polygon2d MakeRectangle(Vector2d center, double width, double height)
        {
            VectorArray2d vertices = new VectorArray2d(4);
            vertices.Set(0, center.x - width / 2, center.y - height / 2);
            vertices.Set(1, center.x + width / 2, center.y - height / 2);
            vertices.Set(2, center.x + width / 2, center.y + height / 2);
            vertices.Set(3, center.x - width / 2, center.y + height / 2);
            return new Polygon2d(vertices);
        }


        static public Polygon2d MakeCircle(double fRadius, int nSteps, double angleShiftRad = 0)
        {
            VectorArray2d vertices = new VectorArray2d(nSteps);

            for ( int i = 0; i < nSteps; ++i ) {
                double t = (double)i / (double)nSteps;
                double a = MathUtil.TwoPI * t + angleShiftRad;
                vertices.Set(i, fRadius * Math.Cos(a), fRadius * Math.Sin(a));
            }

            return new Polygon2d(vertices);
        }

    }





    /// <summary>
    /// Wrapper for a Polygon2d that provides minimal IParametricCurve2D interface
    /// </summary>
    public class Polygon2DCurve : IParametricCurve2d
    {
        public Polygon2d Polygon;

        public bool IsClosed { get { return true; } }

        // can call SampleT in range [0,ParamLength]. Edge i (from vertex i to i+1, the last one
        // closing the loop back to vertex 0) is the parameter interval [i,i+1].
        public double ParamLength { get { return Polygon.VertexCount; } }
        public Vector2d SampleT(double t)
        {
            int N = Polygon.VertexCount;
            int i = MathUtil.FloorToIntSaturating(t);
            if (i < 0)
                return Polygon[0];
            if (i >= N)
                return Polygon[0];
            Vector2d a = Polygon[i];
            Vector2d b = Polygon[(i + 1) % N];
            double alpha = t - (double)i;
            return (1.0 - alpha) * a + (alpha) * b;
        }
        public Vector2d TangentT(double t)
        {
            int N = Polygon.VertexCount;
            int i = MathUtil.Clamp(MathUtil.FloorToIntSaturating(t), 0, N - 1);
            return (Polygon[(i + 1) % N] - Polygon[i]).Normalized;
        }

        public bool HasArcLength { get { return true; } }
        public double ArcLength { get { return Polygon.ArcLength; } }
        public Vector2d SampleArcLength(double a)
        {
            int N = Polygon.VertexCount;
            if (a <= 0)
                return Polygon[0];
            for (int i = 0; i < N; ++i) {
                Vector2d p0 = Polygon[i], p1 = Polygon[(i + 1) % N];
                double len = p0.Distance(p1);
                if (a <= len)
                    return (len > 0) ? Vector2d.Lerp(p0, p1, a / len) : p0;
                a -= len;
            }
            return Polygon[0];
        }

        public void Reverse()
        {
            Polygon.Reverse();
        }

        public IParametricCurve2d Clone()
        {
            return new Polygon2DCurve() { Polygon = new Polygon2d(this.Polygon) };
        }

        public bool IsTransformable { get { return true; } }
        public void Transform(ITransform2 xform) {
            Polygon.Transform(xform);
        }

    }




}

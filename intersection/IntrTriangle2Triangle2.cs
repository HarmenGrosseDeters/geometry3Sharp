using System;

namespace g3 
{
	/// <summary>
	/// Legacy floating-point 2D triangle-triangle intersection, ported from WildMagic5; its floating-point clipping is
	/// unchanged. Both the decision and the clipped polygon are computed in floating point: on nearly parallel edges the
	/// corner count can be wrong and the corners off by many ulps, and a contact without area (two triangles that only touch
	/// in a point or along a segment) is not reported by <see cref="Find"/>. It is no exact predicate and gives no exact
	/// coordinates.
	/// For the exact route use <see cref="IntrTriangle3Triangle3"/> with <see cref="IntrTriangle3Triangle3.ReportCoplanarIntersection"/>
	/// for coplanar triangles (3D, exact decisions, the polygon's crossing points computed from exact determinants and
	/// rounded once), <see cref="ExactTriangleIntersection"/> for the decision alone, and the implicit points of
	/// <see cref="ExactMeshBoolean.ComputeExactVertices"/> for exact coordinates of a boolean's result.
	/// </summary>
	// ported from WildMagic5 
    // [TODO] Vector2d 6-tuple, to avoid internal arrays
	public class IntrTriangle2Triangle2
	{
		Triangle2d triangle0;
		public Triangle2d Triangle0
		{
			get { return triangle0; }
			set { triangle0 = value; Result = IntersectionResult.NotComputed; }
		}

		Triangle2d triangle1;
		public Triangle2d Triangle1
		{
			get { return triangle1; }
			set { triangle1 = value; Result = IntersectionResult.NotComputed; }
		}


		public int Quantity = 0;
		public IntersectionResult Result = IntersectionResult.NotComputed;
		public IntersectionType Type = IntersectionType.Empty;

		public bool IsSimpleIntersection {
			get { return Result == IntersectionResult.Intersects && Type == IntersectionType.Point; }
		}

		// intersection polygon - this array will always be 6 elements long,
		// however only the first Quantity vertices will be valid
		public Vector2d[] Points;

		public IntrTriangle2Triangle2(Triangle2d t0, Triangle2d t1)
		{
			triangle0 = t0;
			triangle1 = t1;
			Points = null;
		}


		public bool Test ()
		{
			if (!IsFinite(triangle0) || !IsFinite(triangle1))
				return false;

			int i0, i1;
			Vector2d dir = Vector2d.Zero;

			// edge axes below point outwards for CCW triangles, flip them for CW triangles
			// Note: area2 underflows to 0 below ~2^-540 (a 2^k invariance limit at extreme scale only).
			double area2_0 = (triangle0.V1 - triangle0.V0).DotPerp(triangle0.V2 - triangle0.V0);
			double area2_1 = (triangle1.V1 - triangle1.V0).DotPerp(triangle1.V2 - triangle1.V0);
			double orient0 = (area2_0 < 0) ? -1 : 1;
			double orient1 = (area2_1 < 0) ? -1 : 1;

			// Test edges of triangle0 for separation.
			for (i0 = 0, i1 = 2; i0 < 3; i1 = i0++)
			{
				// Test axis V0[i1] + t*perp(V0[i0]-V0[i1]), perp(x,y) = (y,-x).
				dir.x = orient0 * (triangle0[i0].y - triangle0[i1].y);
				dir.y = orient0 * (triangle0[i1].x - triangle0[i0].x);
				if (WhichSide(triangle1, triangle0[i1], dir) > 0) {
					// Triangle1 is entirely on positive side of triangle0 edge.
					return false;
				}
			}

			// Test edges of triangle1 for separation.
			for (i0 = 0, i1 = 2; i0 < 3; i1 = i0++)
			{
				// Test axis V1[i1] + t*perp(V1[i0]-V1[i1]), perp(x,y) = (y,-x).
				dir.x = orient1 * (triangle1[i0].y - triangle1[i1].y);
				dir.y = orient1 * (triangle1[i1].x - triangle1[i0].x);
				if (WhichSide(triangle0, triangle1[i1], dir) > 0) {
					// Triangle0 is entirely on positive side of triangle1 edge.
					return false;
				}
			}

			if (area2_0 == 0 || area2_1 == 0) {
				bool pt0 = IsPoint(triangle0);
				bool pt1 = IsPoint(triangle1);
				if (pt0 && pt1)
					return triangle0.V0 == triangle1.V0;
				if (area2_0 == 0 && !pt0 && SeparatedAlongSpan(triangle0, triangle1))
					return false;
				if (area2_1 == 0 && !pt1 && SeparatedAlongSpan(triangle1, triangle0))
					return false;
			}

			return true;
		}

		static bool IsFinite(Triangle2d t)
		{
			return t.V0.IsFinite && t.V1.IsFinite && t.V2.IsFinite;
		}

		static bool IsPoint(Triangle2d t)
		{
			return t.V0 == t.V1 && t.V0 == t.V2;
		}

		static bool SeparatedAlongSpan(Triangle2d deg, Triangle2d other)
		{
			Vector2d e0 = deg.V1 - deg.V0;
			Vector2d e1 = deg.V2 - deg.V1;
			Vector2d e2 = deg.V0 - deg.V2;
			double l0 = Math.Max(Math.Abs(e0.x), Math.Abs(e0.y));
			double l1 = Math.Max(Math.Abs(e1.x), Math.Abs(e1.y));
			double l2 = Math.Max(Math.Abs(e2.x), Math.Abs(e2.y));
			Vector2d u;
			double scale;
			if (l0 >= l1 && l0 >= l2) { u = e0; scale = l0; }
			else if (l1 >= l2) { u = e1; scale = l1; }
			else { u = e2; scale = l2; }
			if (scale > 0 && MathUtil.IsFinite(scale))
				u = new Vector2d(u.x / scale, u.y / scale);

			Vector2d vMin = deg.V0, vMax = deg.V0;
			double pMin = 0, pMax = 0;
			for (int k = 1; k < 3; ++k) {
				Vector2d vk = deg[k];
				double p = u.Dot(vk - deg.V0);
				if (p < pMin) { pMin = p; vMin = vk; }
				if (p > pMax) { pMax = p; vMax = vk; }
			}
			return WhichSide(other, vMax, u) > 0 || WhichSide(other, vMin, -u) > 0;
		}

			



		public IntrTriangle2Triangle2 Compute()
		{
			Find();
			return this;
		}


		public bool Find()
		{
			if (Result != IntersectionResult.NotComputed)
				return (Result == IntersectionResult.Intersects);

			// The potential intersection is initialized to triangle1.  The set of
			// vertices is refined based on clipping against each edge of triangle0.
			Quantity = 3;
			Points = new Vector2d[6];
			for (int i = 0; i < 3; ++i) {
				Points[i] = triangle1[i];
			}

			// N below points inwards for CCW triangle0, flip it for CW triangle0
			double orient0 = Orientation(triangle0);

			for (int i1 = 2, i0 = 0; i0 < 3; i1 = i0++)
			{
				// Clip against edge <V0[i1],V0[i0]>.
				Vector2d N = orient0 * new Vector2d(
					triangle0[i1].y - triangle0[i0].y,
					triangle0[i0].x - triangle0[i1].x);
				double c = N.Dot(triangle0[i1]);
				ClipConvexPolygonAgainstLine(N, c, ref Quantity, ref Points);
				if (Quantity == 0) {
					// Triangle completely clipped, no intersection occurs.
					Type = IntersectionType.Empty;
				} else if ( Quantity == 1 ) {
					Type = IntersectionType.Point;
				} else if ( Quantity == 2 ) {
					Type = IntersectionType.Segment;
				} else {
					Type = IntersectionType.Polygon;
				}
			}

			Result = (Type != IntersectionType.Empty) ?
				IntersectionResult.Intersects : IntersectionResult.NoIntersection;
			return (Result == IntersectionResult.Intersects);
		}




		// -1 for clockwise triangles, +1 otherwise
		static double Orientation(Triangle2d t)
		{
			return ((t.V1 - t.V0).DotPerp(t.V2 - t.V0) < 0) ? -1 : 1;
		}


		public static int WhichSide (Triangle2d V, Vector2d P, Vector2d D)
		{
			// Vertices are projected to the form P+t*D.  Return value is +1 if all
			// t > 0, -1 if all t < 0, 0 otherwise, in which case the line splits the
			// triangle.

			int positive = 0, negative = 0, zero = 0;
			for (int i = 0; i < 3; ++i)
			{
				double t = D.Dot(V[i] - P);
				if (t > (double)0)
				{
					++positive;
				}
				else if (t < (double)0)
				{
					++negative;
				}
				else
				{
					++zero;
				}

				if (positive > 0 && negative > 0)
				{
					return 0;
				}
			}
			return (zero == 0 ? (positive > 0 ? 1 : -1) : 0);
		}



		// Vin is input polygon vertices, returns clipped polygon, vertex count of
		//   clipped polygon is returned in quantity
		// **NOTE** returned array may have more elements than quantity!!
		public static void ClipConvexPolygonAgainstLine (
			Vector2d N, double  c, ref int quantity, ref Vector2d[] V)
		{
			// The input vertices are assumed to be in counterclockwise order.  The
			// ordering is an invariant of this function.

			// Test on which side of line the vertices are.
			int positive = 0, negative = 0, pIndex = -1;
			double[] test = new double[6];
			int i;
			for (i = 0; i < quantity; ++i)
			{
				test[i] = N.Dot(V[i]) - c;
				if (test[i] > (double)0)
				{
					positive++;
					if (pIndex < 0)
					{
						pIndex = i;
					}
				}
				else if (test[i] < (double)0)
				{
					negative++;
				}
			}

			if (positive > 0)
			{
				if (negative > 0)
				{
					// Line transversely intersects polygon.
					Vector2d[] CV = new Vector2d[6];
					int cQuantity = 0, cur, prv;
					double t;

					if (pIndex > 0) {
						// First clip vertex on line.
						cur = pIndex;
						prv = cur - 1;
						t = test[cur]/(test[cur] - test[prv]);
						CV[cQuantity++] = V[cur] + t*(V[prv] - V[cur]);

						// Vertices on positive side of line.
						while (cur < quantity && test[cur] > (double)0) {
							CV[cQuantity++] = V[cur++];
						}

						// Last clip vertex on line.
						if (cur < quantity) {
							prv = cur - 1;
						} else {
							cur = 0;
							prv = quantity - 1;
						}
						t = test[cur]/(test[cur] - test[prv]);
						CV[cQuantity++] = V[cur] + t*(V[prv]-V[cur]);
					}
					else  // pIndex is 0
					{
						// Vertices on positive side of line.
						cur = 0;
						while (cur < quantity && test[cur] > (double)0)
						{
							CV[cQuantity++] = V[cur++];
						}

						// Last clip vertex on line.
						prv = cur - 1;
						t = test[cur]/(test[cur] - test[prv]);
						CV[cQuantity++] = V[cur] + t*(V[prv] - V[cur]);

						// Skip vertices on negative side.
						while (cur < quantity && test[cur] <= (double)0)
						{
							++cur;
						}

						// First clip vertex on line.
						if (cur < quantity)
						{
							prv = cur - 1;
							t = test[cur]/(test[cur] - test[prv]);
							CV[cQuantity++] = V[cur] + t*(V[prv] - V[cur]);

							// Vertices on positive side of line.
							while (cur < quantity && test[cur] > (double)0)
							{
								CV[cQuantity++] = V[cur++];
							}
						}
						else
						{
							// cur = 0
							prv = quantity - 1;
							t = test[0]/(test[0] - test[prv]);
							CV[cQuantity++] = V[0] + t*(V[prv] - V[0]);
						}
					}

					quantity = cQuantity;
					Array.Copy(CV, V, cQuantity);
				}
				// else polygon fully on positive side of line, nothing to do.
			} else {
				// Polygon does not intersect positive side of line, clip all.
				quantity = 0;
			}
		}


	}
}

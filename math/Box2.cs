using System;

namespace g3 {

	// partially based on WildMagic5 Box2
	public struct Box2d
	{
		// A box has center C, axis directions U[0] and U[1] (perpendicular and
		// unit-length vectors), and extents e[0] and e[1] (nonnegative numbers).
		// A/ point X = C+y[0]*U[0]+y[1]*U[1] is inside or on the box whenever
		// |y[i]| <= e[i] for all i.

		public Vector2d Center;
		public Vector2d AxisX;
		public Vector2d AxisY;
		public Vector2d Extent;

		public Box2d(Vector2d center) {
			Center = center;
			AxisX = Vector2d.AxisX;
			AxisY = Vector2d.AxisY;
			Extent = Vector2d.Zero;
		}
		public Box2d(Vector2d center, Vector2d x, Vector2d y, Vector2d extent) {
			Center = center;
			AxisX = x; AxisY = y;
			Extent = extent;
		}
		public Box2d(Vector2d center, Vector2d extent) {
			Center = center;
			Extent = extent;
			AxisX = Vector2d.AxisX;
			AxisY = Vector2d.AxisY;
		}
		public Box2d(AxisAlignedBox2d aaBox) {
			if (aaBox.Max.x < aaBox.Min.x || aaBox.Max.y < aaBox.Min.y) {     // empty: no negative extents, as Box3d
				Extent = new Vector2d(aaBox.Width * 0.5, aaBox.Height * 0.5);
				Center = aaBox.Center;
			} else {
				Extent = 0.5*aaBox.Diagonal;
				Center = aaBox.Min + Extent;
			}
			AxisX = Vector2d.AxisX;
			AxisY = Vector2d.AxisY;
		}
        public Box2d(Segment2d seg)
        {
            Center = seg.Center;
            // (a segment that is a point has no direction: the standard axes, so that the box can grow)
            AxisX = (seg.Direction == Vector2d.Zero) ? Vector2d.AxisX : seg.Direction;
            AxisY = -AxisX.Perp;
            Extent = new Vector2d(seg.Extent, 0);
        }

		public static readonly Box2d Empty = new Box2d(Vector2d.Zero);


		public Vector2d Axis(int i)
		{
			return (i == 0) ? AxisX : AxisY;
		}


		public Vector2d[] ComputeVertices() {
			Vector2d[] v = new Vector2d[4];
			ComputeVertices(v);
			return v;
		}
		public void ComputeVertices (Vector2d[] vertex) {
			Vector2d extAxis0 = Extent.x*AxisX;
			Vector2d extAxis1 = Extent.y*AxisY;
			vertex[0] = Center - extAxis0 - extAxis1;
			vertex[1] = Center + extAxis0 - extAxis1;
			vertex[2] = Center + extAxis0 + extAxis1;
			vertex[3] = Center - extAxis0 + extAxis1;		
		}
        public void ComputeVertices(ref Vector2dTuple4 vertex) {
            Vector2d extAxis0 = Extent.x * AxisX;
            Vector2d extAxis1 = Extent.y * AxisY;
            vertex[0] = Center - extAxis0 - extAxis1;
            vertex[1] = Center + extAxis0 - extAxis1;
            vertex[2] = Center + extAxis0 + extAxis1;
            vertex[3] = Center - extAxis0 + extAxis1;
        }


		// g3 extensions
		public double MaxExtent {
			get { return Math.Max(Extent.x, Extent.y); }
		}
		public double MinExtent {
			get { return Math.Min(Extent.x, Extent.y); }
		}
		public Vector2d Diagonal {
			get { return (Extent.x*AxisX + Extent.y*AxisY) - 
				(-Extent.x*AxisX - Extent.y*AxisY); }
		}
		public double Area {
			get { return 2*Extent.x * 2*Extent.y; }
		}

		public void Contain( Vector2d v) {
			Vector2d lv = v - Center;
			for (int k = 0; k < 2; ++k) {
				double t = lv.Dot(Axis(k)) * CoefficientFactor(Axis(k).LengthSquared);
				if ( Math.Abs(t) > Extent[k]) {
					double min = -Extent[k], max = Extent[k];
					if ( t < min )
						min = t;
					else if ( t > max )
						max = t;
					Extent[k] = (max-min) * 0.5;
					Center = Center + ((max+min) * 0.5) * Axis(k);
				}
			}			
		}

		// I think this can be more efficient...no? At least could combine
		// all the axis-interval updates before updating Center...
		public void Contain( Box2d o ) {
			Vector2d[] v = o.ComputeVertices();
			for (int k = 0; k < 4; ++k) 
				Contain(v[k]);
		}

		// a point Center + x AxisX + y AxisY has x = (point - Center).Dot(AxisX) times this: 1 for a unit axis, and 0 for an axis
		// of length 0, which spans nothing
		static double CoefficientFactor(double sqrLength)
		{
			if (Math.Abs(sqrLength - 1) <= NearParallelDistance.UnitTolerance)
				return 1;
			return (sqrLength > 0) ? 1 / sqrLength : 0;
		}

		/// <summary> True if v is Center + x AxisX + y AxisY with |x| &lt;= Extent.x and |y| &lt;= Extent.y. The axes may have any length. </summary>
		public bool Contains( Vector2d v ) {
			if (HasUnitAxes == false)
				return DistanceSquaredAnyAxes(v, out _) == 0;
			Vector2d lv = v - Center;
			return (Math.Abs(lv.Dot(AxisX)) <= Extent.x) &&
				(Math.Abs(lv.Dot(AxisY)) <= Extent.y);
		}

		public void Expand(double f) {
			Extent += f;
		}

		public void Translate( Vector2d v ) {
			Center += v;
		}

        public void RotateAxes(Matrix2d m)
        {
            AxisX = m * AxisX;
            AxisY = m * AxisY;
        }





        // the axes have length 1 up to rounding (those of a box from the float types, or of one made from a segment
        // that is a point, do not)
        internal bool HasUnitAxes
        {
            get {
                return Math.Abs(AxisX.LengthSquared - 1) <= NearParallelDistance.UnitTolerance &&
                       Math.Abs(AxisY.LengthSquared - 1) <= NearParallelDistance.UnitTolerance;
            }
        }

        // DistanceSquared and ClosestPoint for axes of any length, 0 too: the box is Center + x AxisX + ... with |x| <= Extent.x
        // and so on, and an axis of length 0 spans nothing (#3916)
        internal double DistanceSquaredAnyAxes(Vector2d v, out Vector2d closestPoint)
        {
            Vector2d offset = v - this.Center, nearest = Vector2d.Zero;
            bool inside = true;
            for (int i = 0; i < 2; ++i) {
                Vector2d axis = (i == 0) ? AxisX : AxisY;
                double sqr = axis.LengthSquared;
                double t = (sqr > 0) ? offset.Dot(axis) / sqr : 0;
                double clamped = MathUtil.Clamp(t, -Extent[i], Extent[i]);
                inside = inside && sqr > 0 && clamped == t;
                nearest += clamped * axis;
            }
            closestPoint = inside ? v : Center + nearest;
            return inside ? 0 : (offset - nearest).LengthSquared;
        }

        /// <summary>
        /// Returns distance to box, or 0 if point is inside box.
        /// Ported from WildMagic5 Wm5DistPoint2Box2.cpp
        /// </summary>
        public double DistanceSquared(Vector2d v)
        {
            if (HasUnitAxes == false)
                return DistanceSquaredAnyAxes(v, out _);

            // Work in the box's coordinate system.
            v -= this.Center;

            // Compute squared distance and closest point on box.
            double sqrDistance = 0;
            double delta, c, extent;
            for (int i = 0; i < 2; ++i) {
                if ( i == 0 ) {
                    c = v.Dot(AxisX); extent = Extent.x;
                } else {
                    c = v.Dot(AxisY); extent = Extent.y;
                }
                if (c < -extent) {
                    delta = c + extent;
                    sqrDistance += delta * delta;
                } else if (c > extent) {
                    delta = c - extent;
                    sqrDistance += delta * delta;
                }
            }

            return sqrDistance;
        }




        public Vector2d ClosestPoint(Vector2d v)
        {
            if (HasUnitAxes == false) {
                DistanceSquaredAnyAxes(v, out Vector2d closestPoint);
                return closestPoint;
            }

            // Work in the box's coordinate system.
            Vector2d diff = v - this.Center;

            // Compute squared distance and closest point on box.
            double sqrDistance = 0;
            double delta;
            Vector2d closest = new Vector2d();
            for (int i = 0; i < 2; ++i) {
                closest[i] = diff.Dot((i == 0) ? AxisX : AxisY);
                double extent = (i == 0) ? Extent.x : Extent.y;
                if (closest[i] < -extent) {
                    delta = closest[i] + extent;
                    sqrDistance += delta * delta;
                    closest[i] = -extent;
                } else if (closest[i] > extent) {
                    delta = closest[i] - extent;
                    sqrDistance += delta * delta;
                    closest[i] = extent;
                }
            }

            return Center + closest.x*AxisX + closest.y*AxisY;
        }



        // ported from WildMagic5 Wm5ContBox2.cpp::MergeBoxes
        public static Box2d Merge(ref Box2d box0, ref Box2d box1)
        {
            // Construct a box that contains the input boxes.
            Box2d box = new Box2d();

            // The first guess at the box center.  This value will be updated later
            // after the input box vertices are projected onto axes determined by an
            // average of box axes.
            box.Center = 0.5 * (box0.Center + box1.Center);

            // The merged box axes are the averages of the input box axes.  The
            // axes of the second box are negated, if necessary, so they form acute
            // angles with the axes of the first box.
            if (box0.AxisX.Dot(box1.AxisX) >= 0) {
                box.AxisX = (0.5) * (box0.AxisX + box1.AxisX);
                box.AxisX.Normalize();
            } else {
                box.AxisX = (0.5) * (box0.AxisX - box1.AxisX);
                box.AxisX.Normalize();
            }
            box.AxisY = -box.AxisX.Perp;

            // Project the input box vertices onto the merged-box axes.  Each axis
            // D[i] containing the current center C has a minimum projected value
            // min[i] and a maximum projected value max[i].  The corresponding end
            // points on the axes are C+min[i]*D[i] and C+max[i]*D[i].  The point C
            // is not necessarily the midpoint for any of the intervals.  The actual
            // box center will be adjusted from C to a point C' that is the midpoint
            // of each interval,
            //   C' = C + sum_{i=0}^1 0.5*(min[i]+max[i])*D[i]
            // The box extents are
            //   e[i] = 0.5*(max[i]-min[i])

            int i, j;
            double dot;
            Vector2d diff = new Vector2d();
            Vector2d pmin = Vector2d.Zero;
            Vector2d pmax = Vector2d.Zero;
            Vector2dTuple4 vertex = new Vector2dTuple4();

            box0.ComputeVertices(ref vertex);
            for (i = 0; i < 4; ++i) {
                diff = vertex[i] - box.Center;
                for (j = 0; j < 2; ++j) {
                    dot = diff.Dot(box.Axis(j));
                    if (dot > pmax[j]) {
                        pmax[j] = dot;
                    } else if (dot < pmin[j]) {
                        pmin[j] = dot;
                    }
                }
            }

            box1.ComputeVertices(ref vertex);
            for (i = 0; i < 4; ++i) {
                diff = vertex[i] - box.Center;
                for (j = 0; j < 2; ++j) {
                    dot = diff.Dot(box.Axis(j));
                    if (dot > pmax[j]) {
                        pmax[j] = dot;
                    } else if (dot < pmin[j]) {
                        pmin[j] = dot;
                    }
                }
            }

            // [min,max] is the axis-aligned box in the coordinate system of the
            // merged box axes.  Update the current box center to be the center of
            // the new box.  Compute the extents based on the new center.
            box.Extent[0] = 0.5 * (pmax[0] - pmin[0]);
            box.Extent[1] = 0.5 * (pmax[1] - pmin[1]);
            box.Center += box.AxisX * (0.5 * (pmax[0] + pmin[0]));
            box.Center += box.AxisY * (0.5 * (pmax[1] + pmin[1]));

            return box;
        }










        public static implicit operator Box2d(Box2f v)
        {
            return new Box2d(v.Center, v.AxisX, v.AxisY, v.Extent);
        }
        public static explicit operator Box2f(Box2d v)
        {
            return new Box2f((Vector2f)v.Center, (Vector2f)v.AxisX, (Vector2f)v.AxisY, (Vector2f)v.Extent);
        }


	}












	// partially based on WildMagic5 Box3
	public struct Box2f
	{
		// A box has center C, axis directions U[0] and U[1] (perpendicular and
		// unit-length vectors), and extents e[0] and e[1] (nonnegative numbers).
		// A/ point X = C+y[0]*U[0]+y[1]*U[1] is inside or on the box whenever
		// |y[i]| <= e[i] for all i.

		public Vector2f Center;
		public Vector2f AxisX;
		public Vector2f AxisY;
		public Vector2f Extent;

		public Box2f(Vector2f center) {
			Center = center;
			AxisX = Vector2f.AxisX;
			AxisY = Vector2f.AxisY;
			Extent = Vector2f.Zero;
		}
		public Box2f(Vector2f center, Vector2f x, Vector2f y, Vector2f extent) {
			Center = center;
			AxisX = x; AxisY = y;
			Extent = extent;
		}
		public Box2f(Vector2f center, Vector2f extent) {
			Center = center;
			Extent = extent;
			AxisX = Vector2f.AxisX;
			AxisY = Vector2f.AxisY;
		}
		public Box2f(AxisAlignedBox2f aaBox) {
			if (aaBox.Max.x < aaBox.Min.x || aaBox.Max.y < aaBox.Min.y) {     // empty: no negative extents, as Box3f
				Extent = new Vector2f(aaBox.Width * 0.5f, aaBox.Height * 0.5f);
				Center = aaBox.Center;
			} else {
				Extent = 0.5f*aaBox.Diagonal;
				Center = aaBox.Min + Extent;
			}
			AxisX = Vector2f.AxisX;
			AxisY = Vector2f.AxisY;
		}

		public static readonly Box2f Empty = new Box2f(Vector2f.Zero);


		public Vector2f Axis(int i)
		{
			return (i == 0) ? AxisX : AxisY;
		}


		public Vector2f[] ComputeVertices() {
			Vector2f[] v = new Vector2f[4];
			ComputeVertices(v);
			return v;
		}
		public void ComputeVertices (Vector2f[] vertex) {
			Vector2f extAxis0 = Extent.x*AxisX;
			Vector2f extAxis1 = Extent.y*AxisY;
			vertex[0] = Center - extAxis0 - extAxis1;
			vertex[1] = Center + extAxis0 - extAxis1;
			vertex[2] = Center + extAxis0 + extAxis1;
			vertex[3] = Center - extAxis0 + extAxis1;
		}


		// g3 extensions
		public double MaxExtent {
			get { return Math.Max(Extent.x, Extent.y); }
		}
		public double MinExtent {
			get { return Math.Min(Extent.x, Extent.y); }
		}
		public Vector2f Diagonal {
			get { return (Extent.x*AxisX + Extent.y*AxisY) - 
				(-Extent.x*AxisX - Extent.y*AxisY); }
		}
		public double Area {
			get { return 2*Extent.x * 2*Extent.y; }
		}

		public void Contain( Vector2f v) {
			Vector2f lv = v - Center;
			for (int k = 0; k < 2; ++k) {
				double t = lv.Dot(Axis(k));
				Vector2f axis = Axis(k);
				if (IsUnit(axis) == false) {
					double sqr = (double)axis.x * axis.x + (double)axis.y * axis.y;
					t = (sqr > 0) ? t / sqr : 0;
				}
				if ( Math.Abs(t) > Extent[k]) {
					double min = -Extent[k], max = Extent[k];
					if ( t < min )
						min = t;
					else if ( t > max )
						max = t;
					Extent[k] = (float)(max-min) * 0.5f;
					Center = Center + ((float)(max+min) * 0.5f) * Axis(k);
				}
			}			
		}

		// I think this can be more efficient...no? At least could combine
		// all the axis-interval updates before updating Center...
		public void Contain( Box2f o ) {
			Vector2f[] v = o.ComputeVertices();
			for (int k = 0; k < 4; ++k) 
				Contain(v[k]);
		}

		// a unit vector up to the rounding of float
		static bool IsUnit(Vector2f axis)
		{
			return Math.Abs(axis.LengthSquared - 1) <= 1e-5f;
		}

		/// <summary> True if v is Center + x AxisX + y AxisY with |x| &lt;= Extent.x and |y| &lt;= Extent.y. The axes may have any length. </summary>
		public bool Contains( Vector2f v ) {
			if (IsUnit(AxisX) == false || IsUnit(AxisY) == false)
				return ((Box2d)this).Contains((Vector2d)v);
			Vector2f lv = v - Center;
			return (Math.Abs(lv.Dot(AxisX)) <= Extent.x) &&
				(Math.Abs(lv.Dot(AxisY)) <= Extent.y);
		}


        public void Expand(float f) {
			Extent += f;
		}

		public void Translate( Vector2f v ) {
			Center += v;
		}

	}




}

using System;
using System.Collections.Generic;

namespace g3 {

	/// <summary>
	/// Double-precision oriented 3D bounding box with <see cref="Center"/>, orthonormal axes
	/// (<see cref="AxisX"/>, <see cref="AxisY"/>, <see cref="AxisZ"/>), and nonnegative <b>half-extents</b>
	/// <see cref="Extent"/> (a box with <c>Extent = (1, 1, 1)</c> has side lengths <c>2 x 2 x 2</c>).
	/// </summary>
	public struct Box3d
	{
		// A box has center C, axis directions U[0], U[1], and U[2] (mutually
		// perpendicular unit-length vectors), and extents e[0], e[1], and e[2]
		// (all nonnegative numbers).  A point X = C+y[0]*U[0]+y[1]*U[1]+y[2]*U[2]
		// is inside or on the box whenever |y[i]| <= e[i] for all i.

		public Vector3d Center;
		public Vector3d AxisX;
		public Vector3d AxisY;
		public Vector3d AxisZ;
		public Vector3d Extent;

		public Box3d(Vector3d center) {
			Center = center;
			AxisX = Vector3d.AxisX;
			AxisY = Vector3d.AxisY;
			AxisZ = Vector3d.AxisZ;
			Extent = Vector3d.Zero;
		}
		public Box3d(Vector3d center, Vector3d x, Vector3d y, Vector3d z,
		                 Vector3d extent) {
			Center = center;
			AxisX = x; AxisY = y; AxisZ = z;
			Extent = extent;
		}
		public Box3d(Vector3d center, Vector3d extent) {
			Center = center;
			Extent = extent;
			AxisX = Vector3d.AxisX;
			AxisY = Vector3d.AxisY;
			AxisZ = Vector3d.AxisZ;
		}
		public Box3d(AxisAlignedBox3d aaBox) {
            // [RMS] this should produce Empty for aaBox.Empty...
            Extent = new Vector3d(aaBox.Width * 0.5, aaBox.Height * 0.5, aaBox.Depth * 0.5);
            Center = aaBox.Center;
            AxisX = Vector3d.AxisX;
			AxisY = Vector3d.AxisY;
			AxisZ = Vector3d.AxisZ;
		}
        public Box3d(Frame3f frame, Vector3d extent)
        {
            Center = frame.Origin;
            AxisX = frame.X;
            AxisY = frame.Y;
            AxisZ = frame.Z;
            Extent = extent;
        }
        public Box3d(Segment3d seg)
        {
            Center = seg.Center;
            // (a segment that is a point has no direction: the standard axes, so that the box can grow)
            AxisZ = (seg.Direction == Vector3d.Zero) ? Vector3d.AxisZ : seg.Direction;
            Vector3d.MakePerpVectors(ref AxisZ, out AxisX, out AxisY);
            Extent = new Vector3d(0, 0, seg.Extent);
        }

        public static readonly Box3d Empty = new Box3d(Vector3d.Zero);
        public static readonly Box3d UnitZeroCentered = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One);
        public static readonly Box3d UnitPositive = new Box3d(0.5 * Vector3d.One, 0.5 * Vector3d.One);


		public Vector3d Axis(int i)
		{
			return (i == 0) ? AxisX : (i == 1) ? AxisY : AxisZ;
		}


		public Vector3d[] ComputeVertices() {
			Vector3d[] v = new Vector3d[8];
			ComputeVertices(v);
			return v;
		}
		public void ComputeVertices (Vector3d[] vertex) {
			Vector3d extAxis0 = Extent.x*AxisX;
			Vector3d extAxis1 = Extent.y*AxisY;
			Vector3d extAxis2 = Extent.z*AxisZ;
			vertex[0] = Center - extAxis0 - extAxis1 - extAxis2;
			vertex[1] = Center + extAxis0 - extAxis1 - extAxis2;
			vertex[2] = Center + extAxis0 + extAxis1 - extAxis2;
			vertex[3] = Center - extAxis0 + extAxis1 - extAxis2;
			vertex[4] = Center - extAxis0 - extAxis1 + extAxis2;
			vertex[5] = Center + extAxis0 - extAxis1 + extAxis2;
			vertex[6] = Center + extAxis0 + extAxis1 + extAxis2;
			vertex[7] = Center - extAxis0 + extAxis1 + extAxis2;			
		}


        public IEnumerable<Vector3d> VerticesItr()
        {
            Vector3d extAxis0 = Extent.x * AxisX;
            Vector3d extAxis1 = Extent.y * AxisY;
            Vector3d extAxis2 = Extent.z * AxisZ;
            yield return Center - extAxis0 - extAxis1 - extAxis2;
            yield return Center + extAxis0 - extAxis1 - extAxis2;
            yield return Center + extAxis0 + extAxis1 - extAxis2;
            yield return Center - extAxis0 + extAxis1 - extAxis2;
            yield return Center - extAxis0 - extAxis1 + extAxis2;
            yield return Center + extAxis0 - extAxis1 + extAxis2;
            yield return Center + extAxis0 + extAxis1 + extAxis2;
            yield return Center - extAxis0 + extAxis1 + extAxis2;
        }


        public AxisAlignedBox3d ToAABB()
        {
            // [TODO] probably more efficient way to do this...at minimum can move center-shift
            // to after the containments...
 			Vector3d extAxis0 = Extent.x*AxisX;
			Vector3d extAxis1 = Extent.y*AxisY;
			Vector3d extAxis2 = Extent.z*AxisZ;
            AxisAlignedBox3d result = new AxisAlignedBox3d(Center - extAxis0 - extAxis1 - extAxis2);
			result.Contain(Center + extAxis0 - extAxis1 - extAxis2);
            result.Contain(Center + extAxis0 + extAxis1 - extAxis2);
			result.Contain(Center - extAxis0 + extAxis1 - extAxis2);
			result.Contain(Center - extAxis0 - extAxis1 + extAxis2);
			result.Contain(Center + extAxis0 - extAxis1 + extAxis2);
			result.Contain(Center + extAxis0 + extAxis1 + extAxis2);
            result.Contain(Center - extAxis0 + extAxis1 + extAxis2);
            return result;
        }



        // corners [ (-x,-y), (x,-y), (x,y), (-x,y) ], -z, then +z
        //
        //   7---6     +z       or        3---2     -z
        //   |\  |\                       |\  |\
        //   4-\-5 \                      0-\-1 \
        //    \ 3---2                      \ 7---6   
        //     \|   |                       \|   |
        //      0---1  -z                    4---5  +z
        //
        // Note that in RHS system (which is our default), +z is "forward" so -z in this diagram 
        // is actually the back of the box (!) This is odd but want to keep consistency w/ ComputeVertices(),
        // and the implementation there needs to stay consistent w/ C++ Wildmagic5
        public Vector3d Corner(int i)
        {
            Vector3d c = Center;
            c += (  ((i&1) != 0) ^ ((i&2) != 0) ) ? (Extent.x * AxisX) : (-Extent.x * AxisX);
            c += ( (i / 2) % 2 == 0 ) ? (-Extent.y * AxisY) : (Extent.y * AxisY);
            c += (i < 4) ? (-Extent.z * AxisZ) : (Extent.z * AxisZ);
            return c;
        }


		// g3 extensions
		public double MaxExtent {
			get { return Math.Max(Extent.x, Math.Max(Extent.y, Extent.z) ); }
		}
		public double MinExtent {
			get { return Math.Min(Extent.x, Math.Min(Extent.y, Extent.z) ); }
		}
		public Vector3d Diagonal {
			get { return (Extent.x*AxisX + Extent.y*AxisY + Extent.z*AxisZ) - 
				(-Extent.x*AxisX - Extent.y*AxisY - Extent.z*AxisZ); }
		}
		public double Volume {
			get { return 2*Extent.x * 2*Extent.y * 2*Extent.z; }
		}

		// a point Center + x AxisX + y AxisY + z AxisZ has x = (point - Center).Dot(AxisX) times this: 1 for a unit axis, and 0 for
		// an axis of length 0, which spans nothing
		static double CoefficientFactor(double sqrLength)
		{
			if (Math.Abs(sqrLength - 1) <= NearParallelDistance.UnitTolerance)
				return 1;
			return (sqrLength > 0) ? 1 / sqrLength : 0;
		}

		public void Contain( Vector3d v) {
			Vector3d lv = v - Center;
			for (int k = 0; k < 3; ++k) {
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


        /// <summary>
        /// Update the box to contain a set of points, and all it contained before. More efficient than calling Contain() many times.
        /// </summary>
        public void Contain(IEnumerable<Vector3d> points)
        {
            contain(points, true);
        }

        /// <summary>
        /// Keep the axes, and make the box as small as the points allow: what it contained before does not count.
        /// Without points the box stays as it is.
        /// </summary>
        public void FitExtents(IEnumerable<Vector3d> points)
        {
            contain(points, false);
        }

        // code ported from GTEngine GteContOrientedBox3.h
        void contain(IEnumerable<Vector3d> points, bool keepOld)
        {
            // Let C be the box center and let U0, U1, and U2 be the box axes.
            // Each input point is of the form X = C + y0*U0 + y1*U1 + y2*U2.
            // The following code computes min(y0), max(y0), min(y1), max(y1),
            // min(y2), and max(y2).  The box center is then adjusted to be
            //   C' = C + 0.5*(min(y0)+max(y0))*U0 + 0.5*(min(y1)+max(y1))*U1 + 0.5*(min(y2)+max(y2))*U2
            IEnumerator<Vector3d> points_itr = points.GetEnumerator();
            if (points_itr.MoveNext() == false)
                return;

            double fx = CoefficientFactor(AxisX.LengthSquared), fy = CoefficientFactor(AxisY.LengthSquared), fz = CoefficientFactor(AxisZ.LengthSquared);
            Vector3d diff = points_itr.Current - Center;
            Vector3d pmin = new Vector3d( diff.Dot(AxisX) * fx, diff.Dot(AxisY) * fy, diff.Dot(AxisZ) * fz);
            Vector3d pmax = pmin;
            for (int j = 0; j < 3 && keepOld; ++j) {
                pmin[j] = Math.Min(pmin[j], -Extent[j]);
                pmax[j] = Math.Max(pmax[j], Extent[j]);
            }
            while (points_itr.MoveNext()) {
                diff = points_itr.Current - Center;

                double dotx = diff.Dot(AxisX) * fx;
                if (dotx < pmin[0]) pmin[0] = dotx;
                else if (dotx > pmax[0]) pmax[0] = dotx;

                double doty = diff.Dot(AxisY) * fy;
                if (doty < pmin[1]) pmin[1] = doty;
                else if (doty > pmax[1]) pmax[1] = doty;

                double dotz = diff.Dot(AxisZ) * fz;
                if (dotz < pmin[2]) pmin[2] = dotz;
                else if (dotz > pmax[2]) pmax[2] = dotz;
            }
            for (int j = 0; j < 3; ++j) {
                if (keepOld && double.IsInfinity(Extent[j]))
                    continue;       // (holds every point already)
                Center += (((double)0.5) * (pmin[j] + pmax[j])) * Axis(j);
                Extent[j] = ((double)0.5) * (pmax[j] - pmin[j]);
            }
        }



		// I think this can be more efficient...no? At least could combine
		// all the axis-interval updates before updating Center...
		public void Contain( Box3d o ) {
			Vector3d[] v = o.ComputeVertices();
			for (int k = 0; k < 8; ++k) 
				Contain(v[k]);
		}

		/// <summary> True if v is Center + x AxisX + y AxisY + z AxisZ with |x| &lt;= Extent.x and so on. The axes may have any length. </summary>
		public bool Contains( Vector3d v ) {
			if (HasUnitAxes == false)
				return DistanceSquaredAnyAxes(v, out _) == 0;
			Vector3d lv = v - Center;
			return (Math.Abs(lv.Dot(AxisX)) <= Extent.x) &&
				(Math.Abs(lv.Dot(AxisY)) <= Extent.y) &&
				(Math.Abs(lv.Dot(AxisZ)) <= Extent.z);
		}

		public void Expand(double f) {
			Extent += f;
		}

		public void Translate( Vector3d v ) {
			Center += v;
		}

        /// <summary>
        /// Scale the box about the origin, along the coordinate axes. Where that keeps the edges perpendicular (a uniform factor,
        /// or a box along the coordinate axes), the result is the scaled box. Else the scaled box is a skew one, and the result
        /// is a box around it. Negative factors mirror, a factor of 0 flattens; the axes stay unit vectors and keep their handedness.
        /// </summary>
        public void Scale(Vector3d s)
        {
            Center *= s;
            if (s.x == s.y && s.y == s.z) {
                Extent = (s.x == 0) ? Vector3d.Zero : Extent * Math.Abs(s.x);      // (infinite times 0 is no number)
                return;
            }

            // the edges of the scaled box lie along scaled[i]; the new axes start at the longest edge
            Vector3d[] axes = new Vector3d[] { AxisX, AxisY, AxisZ };
            Vector3d f = s / s.MaxAbs;      // (no underflow of the squares)
            Vector3d[] scaled = new Vector3d[] { AxisX * f, AxisY * f, AxisZ * f };
            int first = 0;
            for (int i = 1; i < 3; ++i) {
                double edge = edge_length(Extent[i], scaled[i].Length), longest = edge_length(Extent[first], scaled[first].Length);
                if (edge > longest || (edge == longest && scaled[i].Length > scaled[first].Length))
                    first = i;
            }
            if (scaled[first].Length == 0) {        // (nothing is left of the axes: the box is a point)
                this = new Box3d(Center);
                return;
            }
            Vector3d u = scaled[first] / scaled[first].Length;

            // second axis: the scaled one that is further from the line of the first; if both lie on it (up to rounding, two
            // factors are 0), an old axis does as well
            int i1 = (first + 1) % 3, i2 = (first + 2) % 3;
            Vector3d r1 = scaled[i1] - scaled[i1].Dot(u) * u, r2 = scaled[i2] - scaled[i2].Dot(u) * u;
            if (Math.Max(r1.Length, r2.Length) <= 1e-12 * scaled[first].Length) {
                r1 = axes[i1] - axes[i1].Dot(u) * u;
                r2 = axes[i2] - axes[i2].Dot(u) * u;
            }
            int second = (r1.Length >= r2.Length) ? i1 : i2, third = 3 - first - second;
            Vector3d v = (second == i1) ? r1 : r2;
            if (v.Length == 0)      // (axes of length 0)
                v = (Math.Abs(u.x) < 0.9) ? u.Cross(Vector3d.AxisX) : u.Cross(Vector3d.AxisY);
            v /= v.Length;
            v -= v.Dot(u) * u;      // once more: r is short, and its rounding error not, where the scaled axes are nearly parallel
            v /= v.Length;

            // as close to the old directions as a mirror allows, and the third axis so that the handedness stays
            if (u.Dot(axes[first]) < 0)
                u = -u;
            if (v.Dot(axes[second]) < 0)
                v = -v;
            Vector3d w = u.Cross(v);
            if (axes[first].Cross(axes[second]).Dot(axes[third]) < 0)
                w = -w;

            Vector3d[] result = new Vector3d[3];
            result[first] = u; result[second] = v; result[third] = w;
            Vector3d extent = Vector3d.Zero;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    double along = (axes[j] * s).Dot(result[i]);
                    if (along != 0)             // (an infinite extent times 0 is no number)
                        extent[i] += Math.Abs(Extent[j] * along);
                }
            }
            AxisX = result[0]; AxisY = result[1]; AxisZ = result[2];
            Extent = extent;
        }

        static double edge_length(double extent, double scale) { return scale == 0 ? 0 : Math.Abs(extent) * scale; }

        public void ScaleExtents(Vector3d s)
        {
            Extent *= s;
        }




        // the axes have length 1 up to rounding (those of a box from the float types, or of one made from a segment
        // that is a point, do not)
        internal bool HasUnitAxes
        {
            get {
                return Math.Abs(AxisX.LengthSquared - 1) <= NearParallelDistance.UnitTolerance &&
                       Math.Abs(AxisY.LengthSquared - 1) <= NearParallelDistance.UnitTolerance &&
                       Math.Abs(AxisZ.LengthSquared - 1) <= NearParallelDistance.UnitTolerance;
            }
        }

        // DistanceSquared and ClosestPoint for axes of any length, 0 too: the box is Center + x AxisX + ... with |x| <= Extent.x
        // and so on, and an axis of length 0 spans nothing (#3916)
        internal double DistanceSquaredAnyAxes(Vector3d v, out Vector3d closestPoint)
        {
            Vector3d offset = v - this.Center, nearest = Vector3d.Zero;
            bool inside = true;
            for (int i = 0; i < 3; ++i) {
                Vector3d axis = Axis(i);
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
        /// Ported from WildMagic5 Wm5DistPoint3Box3.cpp
        /// </summary>
        public double DistanceSquared(Vector3d v)
        {
            if (HasUnitAxes == false)
                return DistanceSquaredAnyAxes(v, out _);

            // Work in the box's coordinate system.
            v -= this.Center;

            // Compute squared distance and closest point on box.
            double sqrDistance = 0;
            double delta;
            Vector3d closest = new Vector3d();
            int i;
            for (i = 0; i < 3; ++i) {
                closest[i] = Axis(i).Dot(ref v);
                if (closest[i] < -Extent[i]) {
                    delta = closest[i] + Extent[i];
                    sqrDistance += delta * delta;
                    closest[i] = -Extent[i];
                } else if (closest[i] > Extent[i]) {
                    delta = closest[i] - Extent[i];
                    sqrDistance += delta * delta;
                    closest[i] = Extent[i];
                }
            }

            return sqrDistance;
        }



        /// <summary>
        /// Returns the point of the box closest to v (v itself up to rounding if it is inside).
        /// Ported from WildMagic5 Wm5DistPoint3Box3.cpp
        /// </summary>
        public Vector3d ClosestPoint(Vector3d v)
        {
            if (HasUnitAxes == false) {
                DistanceSquaredAnyAxes(v, out Vector3d closestPoint);
                return closestPoint;
            }

            // Work in the box's coordinate system.
            v -= this.Center;

            // Compute squared distance and closest point on box.
            double sqrDistance = 0;
            double delta;
            Vector3d closest = new Vector3d();
            for (int i = 0; i < 3; ++i) {
                closest[i] = Axis(i).Dot(ref v);
                double extent = Extent[i];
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

            return Center + closest.x*AxisX + closest.y*AxisY + closest.z*AxisZ;
        }





        // ported from WildMagic5 Wm5ContBox3.cpp::MergeBoxes
        public static Box3d Merge(ref Box3d box0, ref Box3d box1)
        {
            // Construct a box that contains the input boxes.
            Box3d box = new Box3d();

            // The first guess at the box center.  This value will be updated later
            // after the input box vertices are projected onto axes determined by an
            // average of box axes.
            box.Center = 0.5 * (box0.Center + box1.Center);

            // A box's axes, when viewed as the columns of a matrix, form a rotation
            // matrix.  The input box axes are converted to quaternions.  The average
            // quaternion is computed, then normalized to unit length.  The result is
            // the slerp of the two input quaternions with t-value of 1/2.  The result
            // is converted back to a rotation matrix and its columns are selected as
            // the merged box axes.
            Quaterniond q0 = new Quaterniond(), q1 = new Quaterniond();
            Matrix3d rot0 = new Matrix3d(ref box0.AxisX, ref box0.AxisY, ref box0.AxisZ, false);
            q0.SetFromRotationMatrix(ref rot0);
            Matrix3d rot1 = new Matrix3d(ref box1.AxisX, ref box1.AxisY, ref box1.AxisZ, false);
            q1.SetFromRotationMatrix(ref rot1);
            if (q0.Dot(q1) < 0) {
                q1 = -q1;
            }

            Quaterniond q = q0 + q1;
            double invLength = 1.0 / Math.Sqrt(q.Dot(q));
            q = q * invLength;
            Matrix3d q_mat = q.ToRotationMatrix();
            box.AxisX = q_mat.Column(0); box.AxisY = q_mat.Column(1); box.AxisZ = q_mat.Column(2);  //q.ToRotationMatrix(box.Axis); 

            // Project the input box vertices onto the merged-box axes.  Each axis
            // D[i] containing the current center C has a minimum projected value
            // min[i] and a maximum projected value max[i].  The corresponding end
            // points on the axes are C+min[i]*D[i] and C+max[i]*D[i].  The point C
            // is not necessarily the midpoint for any of the intervals.  The actual
            // box center will be adjusted from C to a point C' that is the midpoint
            // of each interval,
            //   C' = C + sum_{i=0}^2 0.5*(min[i]+max[i])*D[i]
            // The box extents are
            //   e[i] = 0.5*(max[i]-min[i])

            int i, j;
            double dot;
            Vector3d[] vertex = new Vector3d[8];
            Vector3d pmin = Vector3d.Zero;
            Vector3d pmax = Vector3d.Zero;

            box0.ComputeVertices(vertex);
            for (i = 0; i < 8; ++i) {
                Vector3d diff = vertex[i] - box.Center;
                for (j = 0; j < 3; ++j) {
                    dot = box.Axis(j).Dot(ref diff);
                    if (dot > pmax[j]) {
                        pmax[j] = dot;
                    } else if (dot < pmin[j]) {
                        pmin[j] = dot;
                    }
                }
            }

            box1.ComputeVertices(vertex);
            for (i = 0; i < 8; ++i) {
                Vector3d diff = vertex[i] - box.Center;
                for (j = 0; j < 3; ++j) {
                    dot = box.Axis(j).Dot(ref diff);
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
            for (j = 0; j < 3; ++j) {
                box.Center += (0.5*(pmax[j] + pmin[j])) * box.Axis(j);
                box.Extent[j] = 0.5*(pmax[j] - pmin[j]);
            }

            return box;
        }








        public static implicit operator Box3d(Box3f v)
        {
            return new Box3d(v.Center, v.AxisX, v.AxisY, v.AxisZ, v.Extent);
        }
        public static explicit operator Box3f(Box3d v)
        {
            return new Box3f((Vector3f)v.Center, (Vector3f)v.AxisX, (Vector3f)v.AxisY, (Vector3f)v.AxisZ, (Vector3f)v.Extent);
        }

	}












	// partially based on WildMagic5 Box3
	/// <summary>
	/// Single-precision oriented 3D bounding box with <see cref="Center"/>, orthonormal axes
	/// (<see cref="AxisX"/>, <see cref="AxisY"/>, <see cref="AxisZ"/>), and nonnegative <b>half-extents</b>
	/// <see cref="Extent"/> (a box with <c>Extent = (1, 1, 1)</c> has side lengths <c>2 x 2 x 2</c>).
	/// </summary>
	public struct Box3f
	{
		// A box has center C, axis directions U[0], U[1], and U[2] (mutually
		// perpendicular unit-length vectors), and extents e[0], e[1], and e[2]
		// (all nonnegative numbers).  A point X = C+y[0]*U[0]+y[1]*U[1]+y[2]*U[2]
		// is inside or on the box whenever |y[i]| <= e[i] for all i.

		public Vector3f Center;
		public Vector3f AxisX;
		public Vector3f AxisY;
		public Vector3f AxisZ;
		public Vector3f Extent;

		public Box3f(Vector3f center) {
			Center = center;
			AxisX = Vector3f.AxisX;
			AxisY = Vector3f.AxisY;
			AxisZ = Vector3f.AxisZ;
			Extent = Vector3f.Zero;
		}
		public Box3f(Vector3f center, Vector3f x, Vector3f y, Vector3f z,
		             Vector3f extent) {
			Center = center;
			AxisX = x; AxisY = y; AxisZ = z;
			Extent = extent;
		}
		public Box3f(Vector3f center, Vector3f extent) {
			Center = center;
			Extent = extent;
			AxisX = Vector3f.AxisX;
			AxisY = Vector3f.AxisY;
			AxisZ = Vector3f.AxisZ;
		}
		public Box3f(AxisAlignedBox3f aaBox) {
            // [RMS] this should produce Empty for aaBox.Empty...
            Extent = new Vector3f(aaBox.Width * 0.5f, aaBox.Height * 0.5f, aaBox.Depth * 0.5f);
            Center = aaBox.Center;
			AxisX = Vector3f.AxisX;
			AxisY = Vector3f.AxisY;
			AxisZ = Vector3f.AxisZ;
		}

		public static readonly Box3f Empty = new Box3f(Vector3f.Zero);


		public Vector3f Axis(int i)
		{
			return (i == 0) ? AxisX : (i == 1) ? AxisY : AxisZ;
		}


		public Vector3f[] ComputeVertices() {
			Vector3f[] v = new Vector3f[8];
			ComputeVertices(v);
			return v;
		}
		public void ComputeVertices (Vector3f[] vertex) {
			Vector3f extAxis0 = Extent.x*AxisX;
			Vector3f extAxis1 = Extent.y*AxisY;
			Vector3f extAxis2 = Extent.z*AxisZ;
			vertex[0] = Center - extAxis0 - extAxis1 - extAxis2;
			vertex[1] = Center + extAxis0 - extAxis1 - extAxis2;
			vertex[2] = Center + extAxis0 + extAxis1 - extAxis2;
			vertex[3] = Center - extAxis0 + extAxis1 - extAxis2;
			vertex[4] = Center - extAxis0 - extAxis1 + extAxis2;
			vertex[5] = Center + extAxis0 - extAxis1 + extAxis2;
			vertex[6] = Center + extAxis0 + extAxis1 + extAxis2;
			vertex[7] = Center - extAxis0 + extAxis1 + extAxis2;			
		}


        public IEnumerable<Vector3f> VerticesItr()
        {
            Vector3f extAxis0 = Extent.x * AxisX;
            Vector3f extAxis1 = Extent.y * AxisY;
            Vector3f extAxis2 = Extent.z * AxisZ;
            yield return Center - extAxis0 - extAxis1 - extAxis2;
            yield return Center + extAxis0 - extAxis1 - extAxis2;
            yield return Center + extAxis0 + extAxis1 - extAxis2;
            yield return Center - extAxis0 + extAxis1 - extAxis2;
            yield return Center - extAxis0 - extAxis1 + extAxis2;
            yield return Center + extAxis0 - extAxis1 + extAxis2;
            yield return Center + extAxis0 + extAxis1 + extAxis2;
            yield return Center - extAxis0 + extAxis1 + extAxis2;
        }


        public AxisAlignedBox3f ToAABB()
        {
            // [TODO] probably more efficient way to do this...at minimum can move center-shift
            // to after the containments...
 			Vector3f extAxis0 = Extent.x*AxisX;
			Vector3f extAxis1 = Extent.y*AxisY;
			Vector3f extAxis2 = Extent.z*AxisZ;
            AxisAlignedBox3f result = new AxisAlignedBox3f(Center - extAxis0 - extAxis1 - extAxis2);
			result.Contain(Center + extAxis0 - extAxis1 - extAxis2);
            result.Contain(Center + extAxis0 + extAxis1 - extAxis2);
			result.Contain(Center - extAxis0 + extAxis1 - extAxis2);
			result.Contain(Center - extAxis0 - extAxis1 + extAxis2);
			result.Contain(Center + extAxis0 - extAxis1 + extAxis2);
			result.Contain(Center + extAxis0 + extAxis1 + extAxis2);
            result.Contain(Center - extAxis0 + extAxis1 + extAxis2);
            return result;
        }



		// g3 extensions
		public double MaxExtent {
			get { return Math.Max(Extent.x, Math.Max(Extent.y, Extent.z) ); }
		}
		public double MinExtent {
			get { return Math.Min(Extent.x, Math.Min(Extent.y, Extent.z) ); }
		}
		public Vector3f Diagonal {
			get { return (Extent.x*AxisX + Extent.y*AxisY + Extent.z*AxisZ) - 
				(-Extent.x*AxisX - Extent.y*AxisY - Extent.z*AxisZ); }
		}
		public double Volume {
			get { return 2*Extent.x * 2*Extent.y * 2*Extent.z; }
		}

		public void Contain( Vector3f v) {
			Vector3f lv = v - Center;
			for (int k = 0; k < 3; ++k) {
				double t = lv.Dot(Axis(k));
				Vector3f axis = Axis(k);
				if (IsUnit(axis) == false) {
					double sqr = (double)axis.x * axis.x + (double)axis.y * axis.y + (double)axis.z * axis.z;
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
		public void Contain( Box3f o ) {
			Vector3f[] v = o.ComputeVertices();
			for (int k = 0; k < 8; ++k) 
				Contain(v[k]);
		}

		// a unit vector up to the rounding of float
		static bool IsUnit(Vector3f axis)
		{
			return Math.Abs(axis.LengthSquared - 1) <= 1e-5f;
		}

		/// <summary> True if v is Center + x AxisX + y AxisY + z AxisZ with |x| &lt;= Extent.x and so on. The axes may have any length. </summary>
		public bool Contains( Vector3f v ) {
			if (IsUnit(AxisX) == false || IsUnit(AxisY) == false || IsUnit(AxisZ) == false)
				return ((Box3d)this).Contains((Vector3d)v);
			Vector3f lv = v - Center;
			return (Math.Abs(lv.Dot(AxisX)) <= Extent.x) &&
				(Math.Abs(lv.Dot(AxisY)) <= Extent.y) &&
				(Math.Abs(lv.Dot(AxisZ)) <= Extent.z);
		}

		public void Expand(float f) {
			Extent += f;
		}

		public void Translate( Vector3f v ) {
			Center += v;
		}

        /// <summary>
        /// Scale the box about the origin, along the coordinate axes. Where that keeps the edges perpendicular (a uniform factor,
        /// or a box along the coordinate axes), the result is the scaled box. Else the scaled box is a skew one, and the result
        /// is a box around it. Negative factors mirror, a factor of 0 flattens; the axes stay unit vectors and keep their handedness.
        /// </summary>
        public void Scale(Vector3f s)
        {
            Box3d box = this;
            box.Scale((Vector3d)s);
            this = (Box3f)box;
        }

        public void ScaleExtents(Vector3f s)
        {
            Extent *= s;
        }

	}




}

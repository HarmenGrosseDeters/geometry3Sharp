using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

namespace g3 
{
	public class GeneralPolygon2d : IDuplicatable<GeneralPolygon2d>
	{
		Polygon2d outer;
		// computed on use: the caller can reverse or mirror the outer polygon at any time
		bool bOuterIsCW { get { return outer.IsClockwise; } }

		List<Polygon2d> holes = new List<Polygon2d>();


		public GeneralPolygon2d() {
		}
		public GeneralPolygon2d(Polygon2d outer)
		{
			Outer = outer;
		}
		public GeneralPolygon2d(GeneralPolygon2d copy)
		{
			outer = new Polygon2d(copy.outer);
			holes = new List<Polygon2d>();
			foreach (var hole in copy.holes)
				holes.Add(new Polygon2d(hole));
		}

		public virtual GeneralPolygon2d Duplicate() {
			return new GeneralPolygon2d(this);
		}


		public Polygon2d Outer {
			get { return outer; }
			set { outer = value; }
		}


		/// <summary>
		/// Adds hole. With bCheckContainment it must lie in the outer polygon and apart from the other holes: it may not
		/// cross one, lie in one or contain one. With bCheckOrientation it must run against the outer polygon.
		/// Throws if a check fails.
		/// </summary>
		public void AddHole(Polygon2d hole, bool bCheckContainment = true, bool bCheckOrientation = true) {
			if ( outer == null )
				throw new Exception("GeneralPolygon2d.AddHole: outer polygon not set!");
			if ( bCheckContainment ) {
				if ( outer.Contains(hole) == false )
					throw new Exception("GeneralPolygon2d.AddHole: outer does not contain hole!");

				// [RMS] segment/segment intersection broken?
				foreach ( var hole2 in holes ) {
					if ( hole.Intersects(hole2) )
						throw new Exception("GeneralPolygon2D.AddHole: new hole intersects existing hole!");
					// boundaries apart does not say disjoint: one hole may lie in the other
					if ( hole.VertexCount > 0 && hole2.VertexCount > 0 && (hole2.Contains(hole) || hole.Contains(hole2)) )
						throw new Exception("GeneralPolygon2D.AddHole: new hole lies in an existing hole or contains one!");
				}
			}
            if ( bCheckOrientation ) {
                if ((bOuterIsCW && hole.IsClockwise) || (bOuterIsCW == false && hole.IsClockwise == false))
                    throw new Exception("GeneralPolygon2D.AddHole: new hole has same orientation as outer polygon!");
            }

			holes.Add(hole);
		}

        public void ClearHoles() {
            holes.Clear();
        }


		public ReadOnlyCollection<Polygon2d> Holes {
			get { return holes.AsReadOnly(); }
		}



        public double Area
        {
            get {
                // (by absolute areas: Outer.Reverse() is allowed, and then the signs no longer say what is a hole)
                double dArea = Outer.Area;
                foreach (var h in holes)
                    dArea -= h.Area;
                return dArea;
            }
        }


        public double HoleArea
        {
            get {
                double dArea = 0;
                foreach (var h in Holes)
                    dArea += Math.Abs(h.SignedArea);
                return dArea;
            }
        }


        public double Perimeter
        {
            get {
                double dPerim = outer.Perimeter;
                foreach (var h in holes)
                    dPerim += h.Perimeter;
                return dPerim;
            }
        }


        public AxisAlignedBox2d Bounds
        {
            get {
                AxisAlignedBox2d box = outer.GetBounds();
                foreach (var h in holes)
                    box.Contain(h.GetBounds());
                return box;
            }
        }

        public int VertexCount {
            get {
                int NV = outer.VertexCount;
                foreach (var h in holes)
                    NV += h.VertexCount;
                return NV;
            }
        }


		public void Translate(Vector2d translate) {
			outer.Translate(translate);
			foreach (var h in holes)
				h.Translate(translate);
		}

        public void Rotate(Matrix2d rotation, Vector2d origin) {
            outer.Rotate(rotation, origin);
            foreach (var h in holes)
                h.Rotate(rotation, origin);
        }


        public void Scale(Vector2d scale, Vector2d origin) {
			outer.Scale(scale, origin);
			foreach (var h in holes)
				h.Scale(scale, origin);
		}

        public void Transform(Func<Vector2d,Vector2d> transformF)
        {
            outer.Transform(transformF);
            foreach (var h in holes)
                h.Transform(transformF);
        }

        public void Reverse()
        {
            Outer.Reverse();
            foreach (var h in Holes)
                h.Reverse();
        }


		public bool Contains(Vector2d vTest)
		{
			if (outer.Contains(vTest) == false)
				return false;
			foreach (var h in holes) {
				if (h.Contains(vTest))
					return false;
			}
			return true;
		}


        public bool Contains(Polygon2d poly) {
            if (outer.Contains(poly) == false)
                return false;
            // poly must not overlap a hole: not lie in it, not enclose it, not cross it
            foreach (var h in holes) {
                if (h.Contains(poly) || poly.Contains(h) || h.Intersects(poly))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// Checks that all points on a segment are within the area defined by the GeneralPolygon2d;
        /// holes are included in the calculation.
        /// </summary>
        public bool Contains(Segment2d seg)
        {
            if (outer.Contains(seg) == false)
                return false;
            foreach (var h in holes)
            {
                if (h.Intersects(seg))
                    return false;
            }
            return true;
        }


        /// <summary>
        /// True if the boundary of poly crosses or touches the outer boundary or a hole. Like
        /// Polygon2d.Intersects(Polygon2d) this tests the boundaries only: a polygon that lies completely
        /// inside the area (or completely inside a hole) gives false. Use Contains() for those cases.
        /// </summary>
        public bool Intersects(Polygon2d poly)
        {
            if (outer.Intersects(poly))
                return true;
            foreach (var h in holes) {
                if (h.Intersects(poly))
                    return true;
            }
            return false;
        }


        public Vector2d PointAt(int iSegment, double fSegT, int iHoleIndex = -1)
		{
			if (iHoleIndex == -1)
				return outer.PointAt(iSegment, fSegT);
			return holes[iHoleIndex].PointAt(iSegment, fSegT);
		}

		public Segment2d Segment(int iSegment, int iHoleIndex = -1)
		{
			if (iHoleIndex == -1)
				return outer.Segment(iSegment);
			return holes[iHoleIndex].Segment(iSegment);			
		}

		public Vector2d GetNormal(int iSegment, double segT, int iHoleIndex = -1)
		{
			if (iHoleIndex == -1)
				return outer.GetNormal(iSegment, segT);
			return holes[iHoleIndex].GetNormal(iSegment, segT);
		}

		// this should be more efficient when there are holes...
		public double DistanceSquared(Vector2d p, out int iHoleIndex, out int iNearSeg, out double fNearSegT)
		{
			iNearSeg = iHoleIndex = -1;
			fNearSegT = double.MaxValue;
			double dist = outer.DistanceSquared(p, out iNearSeg, out fNearSegT);
			for (int i = 0; i < Holes.Count; ++i ) {
				int seg; double segt;
				double holedist = Holes[i].DistanceSquared(p, out seg, out segt);
				if (holedist < dist) {
					dist = holedist;
					iHoleIndex = i;
					iNearSeg = seg;
					fNearSegT = segt;
				}
			}
			return dist;
		}


		public IEnumerable<Segment2d> AllSegmentsItr()
		{
			foreach (Segment2d seg in outer.SegmentItr())
				yield return seg;
			foreach ( var hole in holes ) {
				foreach (Segment2d seg in hole.SegmentItr())
					yield return seg;
			}
		}

		public IEnumerable<Vector2d> AllVerticesItr()
		{
			foreach (Vector2d v in outer.Vertices)
				yield return v;
			foreach (var hole in holes) {
				foreach (Vector2d v in hole.Vertices)
					yield return v;
			}
		}






        /// <summary>
        /// Simplifies the outline and each hole on its own (Polygon2d.Simplify): with a large tolerance a hole can end up
        /// crossing the outline or another hole.
        /// </summary>
        public void Simplify(double clusterTol = 0.0001,
                              double lineDeviationTol = 0.01,
                              bool bSimplifyStraightLines = true)
        {
            // [TODO] should make sure that holes stay inside Outer!!
            Outer.Simplify(clusterTol, lineDeviationTol, bSimplifyStraightLines);
            foreach (var hole in holes)
                hole.Simplify(clusterTol, lineDeviationTol, bSimplifyStraightLines);
        }



    }
}

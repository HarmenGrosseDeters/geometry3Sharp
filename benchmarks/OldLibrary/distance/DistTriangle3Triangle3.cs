using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    public class DistTriangle3Triangle3
    {
        Triangle3d triangle0;
        public Triangle3d Triangle0
        {
            get { return triangle0; }
            set { triangle0 = value; DistanceSquared = -1.0; }
        }

        Triangle3d triangle1;
        public Triangle3d Triangle1
        {
            get { return triangle1; }
            set { triangle1 = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;

        public Vector3d Triangle0Closest;
        public Vector3d Triangle0BaryCoords;
        public Vector3d Triangle1Closest;
        public Vector3d Triangle1BaryCoords;


        public DistTriangle3Triangle3(Triangle3d Triangle0in, Triangle3d Triangle1in)
        {
            this.triangle0 = Triangle0in; this.triangle1 = Triangle1in;
        }

        public DistTriangle3Triangle3 Compute()
        {
            GetSquared();
            return this;
        }

        public double Get()
        {
            return Math.Sqrt(GetSquared());
        }


        public double GetSquared()
        {
            if (DistanceSquared >= 0)
                return DistanceSquared;

            // (input that is not finite sets none of them: not those of an earlier query)
            Triangle0Closest = Triangle1Closest = Triangle0BaryCoords = Triangle1BaryCoords = Vector3d.Zero;

            // Compare edges of triangle0 to the interior of triangle1.
            double sqrDist = Double.MaxValue, sqrDistTmp;
            // touching / intersecting triangles: a distance at the rounding of the coordinates, 16 eps (L + M) for edges L at
            // coordinates M (upstream used an absolute 1e-8 on the squared distance, ie distances up to 1e-4, which is 10%
            // of a model at millimetre scale). The sub-queries form squared distances as quadratic forms, whose worst-case
            // noise is larger (about sqrt(eps) L), but touching configurations (a shared vertex or edge, a vertex on a
            // face) come out exactly 0 in every placement tested, and a looser bound hides real gaps at UTM coordinates.
            double zeroSqr = zero_sqr_tolerance(ref triangle0, ref triangle1);
            Segment3d edge = new Segment3d();
            double ratio;
            int i0, i1;
            for (i0 = 2, i1 = 0; i1 < 3; i0 = i1++) {
                edge.SetEndpoints(triangle0[i0], triangle0[i1]);

                DistSegment3Triangle3 queryST = new DistSegment3Triangle3(edge, triangle1);
                sqrDistTmp = queryST.GetSquared();
                if (sqrDistTmp < sqrDist) {
                    Triangle0Closest = queryST.SegmentClosest;
                    Triangle1Closest = queryST.TriangleClosest;
                    sqrDist = sqrDistTmp;

                    ratio = (edge.Extent > 0) ? queryST.SegmentParam / edge.Extent : 0;     // (0: two corners at the same place)
                    Triangle0BaryCoords = Vector3d.Zero;
                    Triangle0BaryCoords[i0] = (0.5) * (1 - ratio);
                    Triangle0BaryCoords[i1] = 1 - Triangle0BaryCoords[i0];
                    Triangle0BaryCoords[3 - i0 - i1] = 0;
                    Triangle1BaryCoords = queryST.TriangleBaryCoords;

                    if (sqrDist <= zeroSqr) {
                        DistanceSquared = 0;
                        return 0;
                    }
                }
            }

            // Compare edges of triangle1 to the interior of triangle0.
            for (i0 = 2, i1 = 0; i1 < 3; i0 = i1++) {
                edge.SetEndpoints(triangle1[i0], triangle1[i1]);

                DistSegment3Triangle3 queryST = new DistSegment3Triangle3(edge, triangle0);
                sqrDistTmp = queryST.GetSquared();
                if (sqrDistTmp < sqrDist) {
                    Triangle0Closest = queryST.TriangleClosest;
                    Triangle1Closest = queryST.SegmentClosest;
                    sqrDist = sqrDistTmp;

                    ratio = (edge.Extent > 0) ? queryST.SegmentParam / edge.Extent : 0;     // (0: two corners at the same place)
                    Triangle1BaryCoords = Vector3d.Zero;
                    Triangle1BaryCoords[i0] = (0.5) * (1 - ratio);
                    Triangle1BaryCoords[i1] = 1 - Triangle1BaryCoords[i0];
                    Triangle1BaryCoords[3 - i0 - i1] = 0;
                    Triangle0BaryCoords = queryST.TriangleBaryCoords;

                    if (sqrDist <= zeroSqr) {
                        DistanceSquared = 0;
                        return 0;
                    }
                }
            }

            DistanceSquared = sqrDist;
            return DistanceSquared;
        }


        /// <summary> (16 eps (L + M))^2, L the largest edge, M the largest coordinate: relative, exact under power-of-two scaling </summary>
        static double zero_sqr_tolerance(ref Triangle3d t0, ref Triangle3d t1)
        {
            double maxSqr = 0, maxAbs = 0;
            for (int i = 0; i < 3; ++i) {
                maxSqr = Math.Max(maxSqr, t0[i].DistanceSquared(t0[(i + 1) % 3]));
                maxSqr = Math.Max(maxSqr, t1[i].DistanceSquared(t1[(i + 1) % 3]));
                maxAbs = Math.Max(maxAbs, Math.Max(t0[i].MaxAbs, t1[i].MaxAbs));
            }
            double tol = 16 * MathUtil.Epsilon * (Math.Sqrt(maxSqr) + maxAbs);
            return tol * tol;
        }
    }

}

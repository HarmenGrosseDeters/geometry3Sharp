using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    // ported from WildMagic 5 
    // https://www.geometrictools.com/Downloads/Downloads.html

    public class DistLine3Triangle3
    {
        Line3d line;
        public Line3d Line
        {
            get { return line; }
            set { line = value; DistanceSquared = -1.0; }
        }

        Triangle3d triangle;
        public Triangle3d Triangle
        {
            get { return triangle; }
            set { triangle = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;

        public Vector3d LineClosest;
        public double LineParam;
        public Vector3d TriangleClosest;
        public Vector3d TriangleBaryCoords;


        // squared area of the triangle seen along the line against that of its edges (2^-20, so an area of 2^-10) below
        // which the determinants are computed without cancellation; above, their error is below about 1e-12
        const double ThinDeterminantSqr = 1.0 / (1 << 20);

        public DistLine3Triangle3(Line3d LineIn, Triangle3d TriangleIn)
        {
            this.triangle = TriangleIn; this.line = LineIn;
        }

        public DistLine3Triangle3 Compute()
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
            LineClosest = TriangleClosest = TriangleBaryCoords = Vector3d.Zero;
            LineParam = 0;

            // Test if line intersects triangle.  If so, the squared distance is zero.
            Vector3d edge0 = triangle.V1 - triangle.V0;
            Vector3d edge1 = triangle.V2 - triangle.V0;
            // (normalized without UnitCross, whose absolute threshold (length 2.2e-16) on the cross product made triangles
            // with edges below about 1e-8 'parallel' to every line; a needle whose cross product is rounding noise gets an
            // arbitrary normal, and its barycentric test falls through to the edges, as before for larger slivers)
            Vector3d normal = edge0.Cross(edge1);
            double normalLength = normal.Length;
            normal = (normalLength > 0) ? normal / normalLength : Vector3d.Zero;
            double NdD = normal.Dot(line.Direction);
            if (Math.Abs(NdD) > MathUtil.ZeroTolerance) {
                // The line and triangle are not parallel, so the line intersects
                // the plane of the triangle.
                Vector3d diff = line.Origin - triangle.V0;
                Vector3d U = Vector3d.Zero, V = Vector3d.Zero;
                Vector3d.GenerateComplementBasis(ref U, ref V, line.Direction);
                double UdE0 = U.Dot(edge0);
                double UdE1 = U.Dot(edge1);
                double UdDiff = U.Dot(diff);
                double VdE0 = V.Dot(edge0);
                double VdE1 = V.Dot(edge1);
                double VdDiff = V.Dot(diff);
                double det = UdE0 * VdE1 - UdE1 * VdE0;

                // Barycentric coordinates for the point of intersection.
                double b1 = VdE1 * UdDiff - UdE1 * VdDiff;
                double b2 = UdE0 * VdDiff - VdE0 * UdDiff;
                if (!(det * det > ThinDeterminantSqr * edge0.LengthSquared * edge1.LengthSquared)) {
                    // Seen along the line the triangle is thin (or its corners are on one line): the differences above are
                    // mostly rounding, and a line far away got coordinates inside the triangle and the distance 0 (#3916).
                    // Without that rounding they are those of a triangle and a line moved by the rounding of the
                    // coordinates, so a line that counts as crossing passes within that of the triangle
                    det = NearParallelDistance.DiffProd(UdE0, VdE1, UdE1, VdE0);
                    b1 = NearParallelDistance.DiffProd(VdE1, UdDiff, UdE1, VdDiff);
                    b2 = NearParallelDistance.DiffProd(UdE0, VdDiff, VdE0, UdDiff);
                }
                double invDet = (1) / det;      // (corners exactly on one line: infinite, so no crossing below)
                b1 *= invDet;
                b2 *= invDet;
                double b0 = 1 - b1 - b2;

                if (b0 >= 0 && b1 >= 0 && b2 >= 0) {
                    // Line parameter for the point of intersection.
                    double DdE0 = line.Direction.Dot(edge0);
                    double DdE1 = line.Direction.Dot(edge1);
                    double DdDiff = line.Direction.Dot(diff);
                    LineParam = b1 * DdE0 + b2 * DdE1 - DdDiff;

                    // Barycentric coordinates for the point of intersection.
                    TriangleBaryCoords = new Vector3d(b0, b1, b2);

                    // The intersection point is inside or on the triangle.
                    LineClosest = line.Origin + LineParam * line.Direction;
                    TriangleClosest = triangle.V0 + b1 * edge0 + b2 * edge1;
                    DistanceSquared = 0;
                    return 0;
                }
            }

            // Either (1) the line is not parallel to the triangle and the point of
            // intersection of the line and the plane of the triangle is outside the
            // triangle or (2) the line and triangle are parallel.  Regardless, the
            // closest point on the triangle is on an edge of the triangle.  Compare
            // the line to all three edges of the triangle.
            double sqrDist = double.MaxValue;
            for (int i0 = 2, i1 = 0; i1 < 3; i0 = i1++) {
                Segment3d segment = new Segment3d(triangle[i0], triangle[i1]);
                DistLine3Segment3 queryLS = new DistLine3Segment3(line, segment);
                double sqrDistTmp = queryLS.GetSquared();
                if (sqrDistTmp < sqrDist) {
                    LineClosest = queryLS.LineClosest;
                    TriangleClosest = queryLS.SegmentClosest;
                    sqrDist = sqrDistTmp;
                    LineParam = queryLS.LineParameter;
                    double ratio = (segment.Extent > 0) ? queryLS.SegmentParameter / segment.Extent : 0;    // (0: two corners at the same place)
                    TriangleBaryCoords = Vector3d.Zero;
                    TriangleBaryCoords[i0] = (0.5) * (1 - ratio);
                    TriangleBaryCoords[i1] = 1 - TriangleBaryCoords[i0];
                    TriangleBaryCoords[3 - i0 - i1] = 0;
                }
            }

            DistanceSquared = sqrDist;
            return DistanceSquared;
        }
    }
}

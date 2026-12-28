using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    public class RayIntersection
    {
        private RayIntersection()
        {

        }

        // basic ray-sphere intersection
        public static bool Sphere(Vector3f vOrigin, Vector3f vDirection, Vector3f vCenter, float fRadius, out float fRayT)
        {
            bool bHit = SphereSigned(ref vOrigin, ref vDirection, ref vCenter, fRadius, out fRayT);
            // origin inside sphere: near root is behind the origin, use far root (roots sum to -2b)
            if (bHit && fRayT < 0)
                fRayT = -2 * (vOrigin - vCenter).Dot(vDirection) - fRayT;
            return bHit;
        }

        public static bool SphereSigned(ref Vector3f vOrigin, ref Vector3f vDirection, ref Vector3f vCenter, float fRadius, out float fRayT)
        {
            fRayT = 0.0f;
            Vector3f m = vOrigin - vCenter;
            float b = m.Dot(vDirection);
            float c = m.Dot(m) - fRadius * fRadius;
            double a = vDirection.LengthSquared, r = fRadius;
            // b*b - c loses all digits for an origin far from the sphere: beyond 8 radii, in double and from the distance of the
            // center to the line (a direction that is not normalized is taken as before)
            if (m.LengthSquared > 64 * fRadius * fRadius && Math.Abs(a - 1) < 1e-3) {
                Vector3d dm = (Vector3d)vOrigin - (Vector3d)vCenter, d = vDirection;
                double db = dm.Dot(d), dd = d.LengthSquared * (r * r) - dm.Cross(d).LengthSquared;
                if (db > 0 || !(dd >= 0))      // (the origin is outside: pointing away, or passing by)
                    return false;
                fRayT = (float)((-db - Math.Sqrt(dd)) / d.LengthSquared);
                return true;
            }

            // Exit if r’s origin outside s (c > 0) and r pointing away from s (b > 0) 
            if (c > 0.0f && b > 0.0f)
                return false;
            float discr = b * b - c;

            // A negative discriminant corresponds to ray missing sphere 
            if (discr < 0.0f)
                return false;

            // Ray now found to intersect sphere, compute smallest t value of intersection
            fRayT = -b - (float)Math.Sqrt(discr);

            return true;
        }



        public static bool SphereSigned(ref Vector3d vOrigin, ref Vector3d vDirection, ref Vector3d vCenter, double fRadius, out double fRayT)
        {
            fRayT = 0.0;
            Vector3d m = vOrigin - vCenter;
            double b = m.Dot(ref vDirection);
            double c = m.Dot(m) - fRadius * fRadius;

            // Exit if r’s origin outside s (c > 0) and r pointing away from s (b > 0) 
            if (c > 0.0f && b > 0.0f)
                return false;
            double discr = IntersectionUtil.SphereDiscriminant(ref m, ref vDirection, fRadius, b, c);
            // A negative discriminant corresponds to ray missing sphere 
            if (discr < 0.0)
                return false;
            // Ray now found to intersect sphere, compute smallest t value of intersection
            fRayT = -b - Math.Sqrt(discr);
            return true;
        }


        public static bool InfiniteCylinder(Vector3f vOrigin, Vector3f vDirection, Vector3f vCylOrigin, Vector3f vCylAxis, float fRadius, out float fRayT)
        {
            bool bHit = InfiniteCylinderSigned(vOrigin, vDirection, vCylOrigin, vCylAxis, fRadius, out fRayT);
            // origin inside cylinder: near root is behind the origin, use far root (roots sum to -b/a)
            if (bHit && fRayT < 0) {
                Vector3f VxAB = vDirection.Cross(vCylAxis);
                Vector3f AOxAB = (vOrigin - vCylOrigin).Cross(vCylAxis);
                Vector3d AO = (Vector3d)vOrigin - (Vector3d)vCylOrigin;
                if (AO.LengthSquared > 4096 * (double)fRadius * fRadius) {
                    // far along the axis the float sum of the roots is off by more than the far root itself
                    Vector3d AB = vCylAxis, N = ((Vector3d)vDirection).Cross(AB);
                    fRayT = (float)(-2 * N.Dot(AO.Cross(AB)) / N.LengthSquared - fRayT);
                } else {
                    fRayT = -2 * VxAB.Dot(AOxAB) / VxAB.Dot(VxAB) - fRayT;
                }
            }
            return bHit;
        }
        public static bool InfiniteCylinderSigned(Vector3f vOrigin, Vector3f vDirection, Vector3f vCylOrigin, Vector3f vCylAxis, float fRadius, out float fRayT)
        {
            fRayT = 0.0f;

            Vector3f AB = vCylAxis;
            Vector3f AO = (vOrigin - vCylOrigin);
            Vector3f AOxAB = AO.Cross(AB);
            Vector3f VxAB = vDirection.Cross(AB);
            float ab2 = AB.Dot(AB);

            // b*b - 4ac loses all digits for an origin far from the cylinder
            float r2 = fRadius * fRadius;
            if (AOxAB.LengthSquared > 64 * r2 * ab2 || AO.LengthSquared > 4096 * r2)
                return far_infinite_cylinder((Vector3d)vOrigin - (Vector3d)vCylOrigin, vDirection, vCylAxis, fRadius, out fRayT);

            float a = VxAB.Dot(VxAB);
            float b = 2 * VxAB.Dot(AOxAB);
            float c = AOxAB.Dot(AOxAB) - (fRadius * fRadius * ab2);

            // outside and pointing away
            if (c > 0 && b > 0)
                return false;

            double discrim = b * b - 4 * a * c;
            if (discrim <= 0)
                return false;
            discrim = Math.Sqrt(discrim);
            fRayT = (-b - (float)discrim) / (2 * a);
            //float t1 = (-b + (float)discrim) / (2 * a);

            return true;
        }

        // |AO x AB + t V x AB| = r |AB| in double, a t^2 + 2 h t + c = 0, with h*h - a*c from the distance between the two lines
        static bool far_infinite_cylinder(Vector3d AO, Vector3d V, Vector3d AB, double r, out float fRayT)
        {
            fRayT = 0.0f;
            double ab2 = AB.LengthSquared;
            Vector3d AOxAB = AO.Cross(AB), VxAB = V.Cross(AB);
            double a = VxAB.LengthSquared, h = VxAB.Dot(AOxAB), c = AOxAB.LengthSquared - r * r * ab2;
            if (c > 0 && h > 0)
                return false;       // outside and pointing away
            double s = AO.Dot(VxAB);
            double discr = ab2 * (a * r * r - s * s);
            if (!(discr > 0))
                return false;
            fRayT = (float)((-h - Math.Sqrt(discr)) / a);
            return true;
        }

    }
}

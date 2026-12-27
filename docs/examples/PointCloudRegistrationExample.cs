#nullable enable
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Global-to-fine rigid registration (PointCloudRegistration: FPFH + FGR + symmetric point-to-plane ICP)
    /// aligning an arbitrarily rotated 3D point cloud onto a target cloud without an initial guess.
    /// </summary>
    public static class PointCloudRegistrationExample
    {
        /// <summary> Generates an asymmetric L-bracket surface cloud with exact outward normals. </summary>
        public static void SampleLBracket(out Vector3d[] points, out Vector3d[] normals, double step = 0.11)
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.35, 0.55)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.32, 0.88, 0.55))
            };
            var pts = new List<Vector3d>();
            var nrms = new List<Vector3d>();
            double eps = 1e-6 * step;

            bool InsideOther(int self, Vector3d p)
            {
                for (int b = 0; b < boxes.Length; ++b) {
                    if (b == self) continue;
                    AxisAlignedBox3d bx = boxes[b];
                    if (p.x >= bx.Min.x - eps && p.x <= bx.Max.x + eps &&
                        p.y >= bx.Min.y - eps && p.y <= bx.Max.y + eps &&
                        p.z >= bx.Min.z - eps && p.z <= bx.Max.z + eps)
                        return true;
                }
                return false;
            }

            void EmitFace(int self, Vector3d origin, Vector3d uAxis, double uLen, Vector3d vAxis, double vLen, Vector3d n)
            {
                int nu = Math.Max(2, (int)Math.Ceiling(uLen / step) + 1);
                int nv = Math.Max(2, (int)Math.Ceiling(vLen / step) + 1);
                for (int iu = 0; iu < nu; ++iu) {
                    double u = (iu + 0.5) * uLen / nu;
                    for (int iv = 0; iv < nv; ++iv) {
                        double v = (iv + 0.5) * vLen / nv;
                        Vector3d p = origin + u * uAxis + v * vAxis;
                        if (InsideOther(self, p)) continue;
                        pts.Add(p);
                        nrms.Add(n);
                    }
                }
            }

            for (int i = 0; i < boxes.Length; ++i) {
                AxisAlignedBox3d bx = boxes[i];
                double wx = bx.Width, wy = bx.Height, wz = bx.Depth;
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisY, wy, -Vector3d.AxisZ);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Max.z), Vector3d.AxisX, wx, Vector3d.AxisY, wy, Vector3d.AxisZ);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisZ, wz, -Vector3d.AxisY);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Max.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisZ, wz, Vector3d.AxisY);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, wy, Vector3d.AxisZ, wz, -Vector3d.AxisX);
                EmitFace(i, new Vector3d(bx.Max.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, wy, Vector3d.AxisZ, wz, Vector3d.AxisX);
            }

            points = pts.ToArray();
            normals = nrms.ToArray();
        }

        /// <summary> Aligns an L-bracket scan rotated by 125 degrees and translated without an initial guess. </summary>
        public static PointCloudRegistrationResult Run(out Matrix3d trueRotation, out Vector3d trueTranslation, out double diagonal)
        {
            SampleLBracket(out Vector3d[] srcPts, out Vector3d[] srcNrm);
            trueRotation = Matrix3d.AxisAngleD(new Vector3d(0.3, 0.7, 0.5).Normalized, 125.0);
            trueTranslation = new Vector3d(1.8, -1.2, 2.5);

            var dstPts = new Vector3d[srcPts.Length];
            var dstNrm = new Vector3d[srcNrm.Length];
            var box = AxisAlignedBox3d.Empty;
            for (int i = 0; i < srcPts.Length; ++i) {
                box.Contain(srcPts[i]);
                dstPts[i] = trueRotation * srcPts[i] + trueTranslation;
                dstNrm[i] = (trueRotation * srcNrm[i]).Normalized;
            }
            diagonal = box.DiagonalLength;

            var options = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.GlobalThenFine,
                Loss = RegistrationRobustLoss.Tukey
            };
            return PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, options);
        }
    }
}

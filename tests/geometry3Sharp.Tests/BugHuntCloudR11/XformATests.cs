using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    // Promise (class comment of TransformSequence2): "if you have a hierarchy of objects with relative transformations and want
    // to "save" the nested transform sequence without having to hold references to the original objects."
    // Input: inner = move by (1,0); outer appends inner; afterwards inner gets another move by (10,0).
    // Exact: outer was saved with the move (1,0), so (0,0) -> (1,0). Expected from the code: (11,0).
    // The 3D sibling TransformSequence.Append copies the operations and passes the first assert.
    public class XformA_01_AppendKeepsReference
    {
        [Fact]
        public void AppendedSequenceIsSaved()
        {
            TransformSequence inner3 = new TransformSequence();
            inner3.AppendTranslation(1, 0, 0);
            TransformSequence outer3 = new TransformSequence();
            outer3.Append(inner3);
            inner3.AppendTranslation(10, 0, 0);
            Vector3d p3 = outer3.TransformP(Vector3d.Zero);
            Assert.True(p3.x == 1, "3D sibling: expected x = 1, got " + p3.x);

            TransformSequence2 inner = new TransformSequence2().Translation(1, 0);
            TransformSequence2 outer = new TransformSequence2().Append(inner);
            inner.Translation(10, 0);
            Vector2d p = outer.TransformP(Vector2d.Zero);
            Assert.True(p.x == 1 && p.y == 0, "2D: expected (1,0), got (" + p.x + "," + p.y + ")");
        }
    }


    // Promise (name, definition): M = R * D * R^T, the columns of R are the unit eigenvectors.
    // Input: M = [[2,1],[1,2]], diagonalized in place (diag is M itself).
    // Exact: eigenvalues 1 and 3; eigenvector of 1: (1,-1)/sqrt(2), of 3: (1,1)/sqrt(2).
    // Expected from the code: diag = (1,3), rot = NaN (diag.SetToDiagonal clears m01 before cs = m01; then 1/sqrt(0)).
    public class XformA_02_EigenInPlace
    {
        static void Check(string name, double r00, double r01, double r10, double r11, double d0, double d1)
        {
            // R * D * R^T against [[2,1],[1,2]]
            double a00 = r00 * r00 * d0 + r01 * r01 * d1;
            double a01 = r00 * r10 * d0 + r01 * r11 * d1;
            double a11 = r10 * r10 * d0 + r11 * r11 * d1;
            bool ok = Math.Abs(a00 - 2) < 1e-5 && Math.Abs(a01 - 1) < 1e-5 && Math.Abs(a11 - 2) < 1e-5;
            Assert.True(ok, name + ": expected R*D*R^T = [2 1; 1 2], got [" + a00 + " " + a01 + "; " + a01 + " " + a11 +
                "], rot = [" + r00 + " " + r01 + "; " + r10 + " " + r11 + "], diag = " + d0 + ", " + d1);
        }

        [Fact]
        public void Float()
        {
            Matrix2f m = new Matrix2f(2f, 1f, 1f, 2f);
            Matrix2f rot = new Matrix2f(false);
            m.EigenDecomposition(ref rot, ref m);
            Check("Matrix2f", rot.m00, rot.m01, rot.m10, rot.m11, m.m00, m.m11);
        }

        [Fact]
        public void Double()
        {
            Matrix2d m = new Matrix2d(2.0, 1.0, 1.0, 2.0);
            Matrix2d rot = new Matrix2d(false);
            m.EigenDecomposition(ref rot, ref m);
            Check("Matrix2d", rot.m00, rot.m01, rot.m10, rot.m11, m.m00, m.m11);
        }

        // Input: M = diag(5,3), rot is M itself. Exact: diag = (5,3), rot = identity.
        // Expected from the code: diag = (1,1) (rot.m00 = 1 is written before diag.m00 = m00).
        [Fact]
        public void DiagonalMatrixRotInPlace()
        {
            Matrix2f m = new Matrix2f(5f, 0f, 0f, 3f);
            Matrix2f diag = new Matrix2f(false);
            m.EigenDecomposition(ref m, ref diag);
            Assert.True(diag.m00 == 5 && diag.m11 == 3, "expected diag = 5, 3, got " + diag.m00 + ", " + diag.m11);
        }
    }


    // Promise (comment in Orthonormalize): "then orthonormal output matrix is Q = [q0|q1]".
    // Input: columns (3,4) and (3.01,4), 0.09 degrees apart.
    // Exact: q0 = (0.6,0.8). det = 3*4 - 3.01*4 = -0.04 < 0, so q1 = (0.8,-0.6), whatever the last digits of the input are; q0.q1 = 0.
    // Expected from the code (float): q1 = (0.799975,-0.600033), q0.q1 = -4.2e-5. Limit: 100 float rounding steps, 6e-6.
    public class XformA_03_OrthonormalizeNotOrthogonal
    {
        [Fact]
        public void Float()
        {
            Matrix2f m = new Matrix2f(3f, 3.01f, 4f, 4f);
            m.Orthonormalize();
            double dot = (double)m.m00 * m.m01 + (double)m.m10 * m.m11;
            Assert.True(Math.Abs(dot) < 6e-6, "expected q0.q1 = 0 (float rounding 6e-8), got " + dot + ", q1 = (" + m.m01 + "," + m.m11 + "), exact (0.8,-0.6)");
        }

        // Double sibling: columns (1,3) and (2.001,6), angle 3e-4. Exact q0.q1 = 0; expected from the code 7.4e-13. Limit 2.2e-14.
        [Fact]
        public void Double()
        {
            Matrix2d m = new Matrix2d(1.0, 2.001, 3.0, 6.0);
            m.Orthonormalize();
            double dot = m.m00 * m.m01 + m.m10 * m.m11;
            Assert.True(Math.Abs(dot) < 2.2e-14, "expected q0.q1 = 0 (double rounding 1e-16), got " + dot);
        }
    }


    // Promise (comment): "C = A * B"; name: Transpose3x3(M, MTranspose).
    public class XformA_04_MatrixUtilInPlace
    {
        static string Str(double[] m) { return string.Join(" ", m.Select(v => v.ToString()).ToArray()); }

        // Input: A = B = quarter turn about Z, result written to A ("A = A * B", a running product).
        // Exact: half turn, -1 0 0 0 -1 0 0 0 1. Expected from the code: -1 1 0 0 0 0 0 0 1.
        [Fact]
        public void MultiplyIntoFirstFactor()
        {
            double[] A = new double[] { 0, -1, 0, 1, 0, 0, 0, 0, 1 };
            double[] B = new double[] { 0, -1, 0, 1, 0, 0, 0, 0, 1 };
            MatrixUtil.Multiply3x3(A, B, A);
            double[] exact = new double[] { -1, 0, 0, 0, -1, 0, 0, 0, 1 };
            Assert.True(A.SequenceEqual(exact), "expected " + Str(exact) + ", got " + Str(A));
        }

        // Input: 1..9. Exact: 1 4 7 2 5 8 3 6 9 (what Transpose3x3(M) gives). Expected from the code: 1 4 7 4 5 8 7 8 9.
        [Fact]
        public void TransposeIntoItself()
        {
            double[] M = new double[] { 1, 2, 3, 4, 5, 6, 7, 8, 9 };
            MatrixUtil.Transpose3x3(M, M);
            double[] exact = new double[] { 1, 4, 7, 2, 5, 8, 3, 6, 9 };
            Assert.True(M.SequenceEqual(exact), "expected " + Str(exact) + ", got " + Str(M));
        }
    }


    // Promise (comment of the constructor): "Frame at origin with the Z axis along setZ".
    // Input: setZ almost straight down, (t,0,-1) with 32 tilts t from s*33/32 to 2*s.
    // Exact: Z = setZ / |setZ|, computed here directly (error 1 to 2 rounding steps, 2e-16).
    // Expected from the code: off by up to 2.5e-13 for s = 1e-3 and 1.5e-10 for s = 2e-6. Limit: 2.2e-14 (100 rounding steps).
    // Cause: Quaterniond.SetFromTo takes the direction of from + to, which cancels; the branch without cancellation
    // starts only at |from + to| < 1e-6.
    public class XformA_05_FrameZNearlyDown
    {
        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-4)]
        [InlineData(2e-6)]
        public void ZIsAlongSetZ(double s)
        {
            double worst = 0, worst_t = 0;
            for (int k = 1; k <= 32; ++k) {
                double t = s * k / 32 + s;
                Vector3d setZ = new Vector3d(t, 0, -1);
                double len = Math.Sqrt(t * t + 1);
                Vector3d z = new Frame3d(Vector3d.Zero, setZ).Z;
                double err = Math.Max(Math.Abs(z.x - t / len), Math.Max(Math.Abs(z.y), Math.Abs(z.z + 1 / len)));
                if (err > worst) { worst = err; worst_t = t; }
            }
            Assert.True(worst < 2.2e-14, "setZ = (" + worst_t + ",0,-1): expected Z = setZ/|setZ| up to 2e-16, off by " + worst);
        }
    }


    // Promise: ToFrameP "Map a point from world coordinates into the local coordinates of the frame", FromFrameP the way back, so the pair
    // is the identity; class comment: for results "whose origin must keep double precision (eg a point on a mesh at UTM coordinates".
    // Input: a float frame at the origin, turned by 45 degrees about Z, widened to Frame3d; point (1e6, 2e6, 0).
    // Exact: the point itself. Whatever rotation the float quaternion stands for, a rotation and its inverse cancel.
    // Expected from the code: (1000000.161, 1999999.919, 0), 0.18 off. Double rounding is 1e-9, limit 1e-6.
    // Cause: the float quaternion has length^2 = 1 - 5.7e-8, rotation * v assumes length 1.
    public class XformA_06_WidenedFrameRoundTrip
    {
        [Fact]
        public void ToFrameUndoesFromFrame()
        {
            Frame3f ff = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(Vector3f.AxisZ, 45f));
            Frame3d f = ff;
            Vector3d p = new Vector3d(1e6, 2e6, 0);
            Vector3d back = f.ToFrameP(f.FromFrameP(p));
            double err = (back - p).Length;
            Assert.True(err < 1e-6, "expected (1000000, 2000000, 0), got (" + back.x + ", " + back.y + ", " + back.z + "), off by " + err);
        }
    }
}

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.OpenContract
{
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
}

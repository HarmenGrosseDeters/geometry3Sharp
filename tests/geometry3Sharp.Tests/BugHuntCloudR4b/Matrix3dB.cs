using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    public class Matrix3B_01_InverseRefusesLongThinFrame
    {
        // Promise: Inverse() returns the inverse of an invertible matrix; the comment at the check: "relative to the Hadamard bound
        // |det| <= |Row0|*|Row1|*|Row2|, so the test is independent of the matrix scale and catches determinants that are only round-off".
        // Input: the axes of a tilted long thin box as columns: c0 = (1,2,2) * 2^20, c1 = (2,1,-2) * 2^-10, c2 = (-2,2,-1) * 2^-10.
        // Exact: the c's without scale are orthogonal, each of length 3, det(1,2,2 | 2,1,-2 | -2,2,-1) = 27, so det = 27 * 2^(20-10-10) = 27
        // (not round-off: all products and sums are exact in double). M^T M = diag(9 s_j^2), so row j of the inverse is c_j / (9 s_j).
        // The code: limit 8 * 2^-52 * (2 * 2^20)^2 * 2^20 = 8192 > 27, so it throws "matrix is not invertible".
        // The transposed matrix, with the same determinant, is inverted. Same mistake in Matrix3f.Inverse.
        [Fact]
        public void InverseOfFrameWithOneLongAxis()
        {
            double a = 1048576.0, b = 1.0 / 1024.0;
            Vector3d c0 = new Vector3d(1, 2, 2), c1 = new Vector3d(2, 1, -2), c2 = new Vector3d(-2, 2, -1);
            Matrix3d m = new Matrix3d(a * c0, b * c1, b * c2, false);
            Assert.Equal(27.0, m.Determinant);

            Matrix3d expected = new Matrix3d(c0 * (1.0 / (9 * a)), c1 * (1.0 / (9 * b)), c2 * (1.0 / (9 * b)), true);

            Matrix3d inv = Matrix3d.Zero;
            string error = null;
            try {
                inv = m.Inverse();
            } catch (Exception e) {
                error = e.Message;
            }
            Assert.True(error == null, "expected the inverse " + expected.ToString("R") + " (determinant is exactly 27), actual: exception '" + error + "'");
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    Assert.True(Math.Abs(inv[r, c] - expected[r, c]) <= 1e-12 * Math.Abs(expected[r, c]),
                        "entry " + r + "," + c + ": expected " + expected[r, c] + ", actual " + inv[r, c]);
                }
            }
        }
    }


    public class Matrix3B_02_MultiplyIntoSameVector
    {
        // Promise: the name and the siblings: Multiply(ref v, ref vOut) gives M * v, as operator * and Multiply(ref v). No comment says that
        // v and vOut must be different variables.
        // Input: M = 90 degrees about z = [0 -1 0; 1 0 0; 0 0 1], v = (1,2,3), rotated in place: Multiply(ref v, ref v).
        // Exact: (0*1 - 1*2, 1*1 + 0*2, 3) = (-2, 1, 3).
        // The code: writes x = -2 first and then computes y = 1 * x = -2, so it gives (-2, -2, 3). Same mistake in Matrix3f.Multiply.
        [Fact]
        public void RotateVectorInPlace()
        {
            Matrix3d m = new Matrix3d(0, -1, 0, 1, 0, 0, 0, 0, 1);
            Vector3d v = new Vector3d(1, 2, 3);
            m.Multiply(ref v, ref v);
            Vector3d expected = new Vector3d(-2, 1, 3);
            Assert.True(v == expected, "expected " + expected + ", actual " + v);
        }
    }
}

using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    // Everyday inputs for findings that the readers showed with unusual ones (hand calculations).
    public class Everyday_01_InverseOfPlainShift
    {
        // A plain 2D shift by (2000, 3000): det = 1 exactly, the inverse is the shift by (-2000, -3000).
        [Fact] public void Matrix3f_ShiftBy2000And3000()
        {
            var m = new Matrix3f(1, 0, 2000, 0, 1, 3000, 0, 0, 1);
            Matrix3f inv = default(Matrix3f);
            Exception e = Record.Exception(() => { inv = m.Inverse(); });
            Assert.True(e == null, "expected the shift by (-2000,-3000), actual exception: " + (e == null ? "" : e.Message));
            Assert.True(inv[0, 2] == -2000 && inv[1, 2] == -3000 && inv[0, 0] == 1 && inv[1, 1] == 1 && inv[2, 2] == 1, "actual " + inv);
        }
    }

    // Promise (comment in Matrix3d.Inverse): "relative to the Hadamard bound |det| <= |Row0|*|Row1|*|Row2|, so the test is independent
    // of the matrix scale and catches determinants that are only round-off".
    // Input: M = rows (1e7, 1/4, 0), (1e7, 0, 1/4), (1e7, 0, 0).
    // M x = y: row 2 gives x0 = y2 / 1e7, rows 0 and 1 give x1 = 4 (y0 - y2), x2 = 4 (y1 - y2).
    // Exact inverse: rows (0, 0, 1e-7), (4, 0, -4), (0, 4, -4). det = 1e7 / 16 = 625000, all products exact in double, so no round-off.
    // Returned: Exception "matrix is not invertible", because 8 * eps * |Row0||Row1||Row2| = 1.78e6 > 625000. The transposed matrix is inverted.
    // Same mistake: Matrix3f.Inverse (second test; condition number 6000).
    public class Matrix3A_01_InverseRefusesLargeColumn
    {
        [Fact]
        public void Double()
        {
            var m = new Matrix3d(1e7, 0.25, 0, 1e7, 0, 0.25, 1e7, 0, 0);
            var expected = new Matrix3d(0, 0, 1e-7, 4, 0, -4, 0, 4, -4);

            Matrix3d ofTranspose = m.Transpose().Inverse();
            Assert.True(ofTranspose.EpsilonEqual(expected.Transpose(), 1e-12),
                "inverse of the transposed matrix: expected " + expected.Transpose() + ", actual " + ofTranspose);

            Matrix3d inv = Matrix3d.Zero;
            Exception error = Record.Exception(() => { inv = m.Inverse(); });
            Assert.True(error == null,
                "expected the inverse " + expected + " (det = 625000, exact), actual exception: " + (error == null ? "" : error.Message));
            Assert.True(inv.EpsilonEqual(expected, 1e-12), "expected " + expected + ", actual " + inv);
        }

        // rows (2000, 1, 0), (2000, 0, 1), (2000, 0, 0): x0 = y2 / 2000, x1 = y0 - y2, x2 = y1 - y2, det = 2000, exact in float.
        // Returned: exception, because 8 * 1.19e-7 * 2000^3 = 7629 > 2000.
        [Fact]
        public void Float()
        {
            var m = new Matrix3f(2000f, 1f, 0f, 2000f, 0f, 1f, 2000f, 0f, 0f);
            var expected = new Matrix3f(0f, 0f, 0.0005f, 1f, 0f, -1f, 0f, 1f, -1f);
            Matrix3f inv = Matrix3f.Zero;
            Exception error = Record.Exception(() => { inv = m.Inverse(); });
            Assert.True(error == null,
                "expected the inverse " + expected + " (det = 2000, exact), actual exception: " + (error == null ? "" : error.Message));
            Assert.True(inv.EpsilonEqual(expected, 1e-5f), "expected " + expected + ", actual " + inv);
        }
    }

    // Promise: the name Multiply, and the siblings M * v and Multiply(ref v), which give the matrix-vector product.
    // Input: M = rows (0,-1,0), (1,0,0), (0,0,1) (90 degrees about Z), v = (1,2,3), result written into v itself.
    // Exact: (0*1 - 1*2, 1*1, 1*3) = (-2, 1, 3).
    // Returned: (-2, -2, 3): vOut.x = -2 overwrites v.x before the y row reads it.
    // Same mistake: Matrix3f.Multiply(ref, ref) (second test).
    public class Matrix3A_02_MultiplyInPlace
    {
        [Fact]
        public void Double()
        {
            var m = new Matrix3d(0, -1, 0, 1, 0, 0, 0, 0, 1);
            var v = new Vector3d(1, 2, 3);
            m.Multiply(ref v, ref v);
            var expected = new Vector3d(-2, 1, 3);
            Assert.True(v.EpsilonEqual(expected, 1e-12), "expected " + expected + ", actual " + v);
        }

        [Fact]
        public void Float()
        {
            var m = new Matrix3f(0f, -1f, 0f, 1f, 0f, 0f, 0f, 0f, 1f);
            var v = new Vector3f(1f, 2f, 3f);
            m.Multiply(ref v, ref v);
            var expected = new Vector3f(-2f, 1f, 3f);
            Assert.True(v.EpsilonEqual(expected, 1e-6f), "expected " + expected + ", actual " + v);
        }
    }
}

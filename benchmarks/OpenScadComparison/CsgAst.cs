// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace OpenScadComparison
{
    public enum CsgModifier
    {
        None = 0,
        Debug,       // #
        Background,  // %
        Disable,     // *
        Root         // !
    }

    public enum CsgValueKind
    {
        Undef = 0,
        Number,
        Bool,
        String,
        Array
    }

    public sealed class CsgValue
    {
        public CsgValueKind Kind;
        public double NumberValue;
        public bool BoolValue;
        public string StringValue;
        public List<CsgValue> ArrayValue;

        public static readonly CsgValue Undef = new CsgValue { Kind = CsgValueKind.Undef };
        public static CsgValue FromNumber(double v) => new CsgValue { Kind = CsgValueKind.Number, NumberValue = v };
        public static CsgValue FromBool(bool v) => new CsgValue { Kind = CsgValueKind.Bool, BoolValue = v };
        public static CsgValue FromString(string v) => new CsgValue { Kind = CsgValueKind.String, StringValue = v };
        public static CsgValue FromArray(List<CsgValue> v) => new CsgValue { Kind = CsgValueKind.Array, ArrayValue = v };
    }

    public sealed class CsgArgument
    {
        public string Name; // null for positional
        public CsgValue Value;
    }

    public sealed class CsgNode
    {
        public string Name;
        public CsgModifier Modifier = CsgModifier.None;
        public List<CsgArgument> Arguments = new List<CsgArgument>();
        public List<CsgNode> Children = new List<CsgNode>();
        public bool IsBlock; // true when written with '{ ... }', false when ';'
        public int Line;

        public CsgValue GetArg(string name, int positionalIndex = -1)
        {
            foreach (CsgArgument a in Arguments) {
                if (a.Name == name)
                    return a.Value;
            }
            if (positionalIndex >= 0) {
                int pos = 0;
                foreach (CsgArgument a in Arguments) {
                    if (a.Name == null) {
                        if (pos == positionalIndex)
                            return a.Value;
                        pos++;
                    }
                }
            }
            return null;
        }

        public double GetNumber(string name, int positionalIndex, double defaultValue)
        {
            CsgValue v = GetArg(name, positionalIndex);
            return v != null && v.Kind == CsgValueKind.Number ? v.NumberValue : defaultValue;
        }

        public bool GetBool(string name, int positionalIndex, bool defaultValue)
        {
            CsgValue v = GetArg(name, positionalIndex);
            return v != null && v.Kind == CsgValueKind.Bool ? v.BoolValue : defaultValue;
        }

        public bool TryGetNumber(string name, int positionalIndex, out double value)
        {
            CsgValue v = GetArg(name, positionalIndex);
            if (v != null && v.Kind == CsgValueKind.Number && double.IsFinite(v.NumberValue)) {
                value = v.NumberValue;
                return true;
            }
            value = 0.0;
            return false;
        }

        public bool TryGetArray(string name, int positionalIndex, out List<CsgValue> value)
        {
            CsgValue v = GetArg(name, positionalIndex);
            if (v != null && v.Kind == CsgValueKind.Array && v.ArrayValue != null) {
                value = v.ArrayValue;
                return true;
            }
            value = null;
            return false;
        }

        public bool TryGetSegments(string name, int defaultValue, int minValid, int maxAllowed, out int value, out string error)
        {
            CsgValue v = GetArg(name, -1);
            if (v == null || v.Kind == CsgValueKind.Undef) {
                value = defaultValue;
                error = null;
                return true;
            }
            if (v.Kind != CsgValueKind.Number || !double.IsFinite(v.NumberValue)) {
                value = 0;
                error = $"'{name}' must be a finite number";
                return false;
            }
            if (v.NumberValue > maxAllowed) {
                value = 0;
                error = $"'{name}' value {v.NumberValue} exceeds cap {maxAllowed}";
                return false;
            }
            if (v.NumberValue < minValid) {
                value = defaultValue;
                error = null;
                return true;
            }
            value = (int)Math.Round(v.NumberValue);
            error = null;
            return true;
        }

        public string GetString(string name, int positionalIndex, string defaultValue = null)
        {
            CsgValue v = GetArg(name, positionalIndex);
            return v != null && v.Kind == CsgValueKind.String ? v.StringValue : defaultValue;
        }
    }

    /// <summary>
    /// Row-major 4x4 affine matrix matching OpenSCAD's multmatrix([[r0],[r1],[r2],[r3]]) convention.
    /// </summary>
    public readonly struct CsgMatrix4
    {
        public readonly double M00, M01, M02, M03;
        public readonly double M10, M11, M12, M13;
        public readonly double M20, M21, M22, M23;
        public readonly double M30, M31, M32, M33;

        public CsgMatrix4(
            double m00, double m01, double m02, double m03,
            double m10, double m11, double m12, double m13,
            double m20, double m21, double m22, double m23,
            double m30, double m31, double m32, double m33)
        {
            M00 = m00; M01 = m01; M02 = m02; M03 = m03;
            M10 = m10; M11 = m11; M12 = m12; M13 = m13;
            M20 = m20; M21 = m21; M22 = m22; M23 = m23;
            M30 = m30; M31 = m31; M32 = m32; M33 = m33;
        }

        public static readonly CsgMatrix4 Identity = new CsgMatrix4(
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1);

        public bool IsFinite =>
            double.IsFinite(M00) && double.IsFinite(M01) && double.IsFinite(M02) && double.IsFinite(M03)
            && double.IsFinite(M10) && double.IsFinite(M11) && double.IsFinite(M12) && double.IsFinite(M13)
            && double.IsFinite(M20) && double.IsFinite(M21) && double.IsFinite(M22) && double.IsFinite(M23)
            && double.IsFinite(M30) && double.IsFinite(M31) && double.IsFinite(M32) && double.IsFinite(M33);

        public bool IsIdentity =>
            M00 == 1 && M01 == 0 && M02 == 0 && M03 == 0
            && M10 == 0 && M11 == 1 && M12 == 0 && M13 == 0
            && M20 == 0 && M21 == 0 && M22 == 1 && M23 == 0
            && M30 == 0 && M31 == 0 && M32 == 0 && M33 == 1;

        public double Determinant3x3 =>
            M00 * (M11 * M22 - M12 * M21)
            - M01 * (M10 * M22 - M12 * M20)
            + M02 * (M10 * M21 - M11 * M20);

        public Vector3d TransformPoint(Vector3d p)
        {
            double x = M00 * p.x + M01 * p.y + M02 * p.z + M03;
            double y = M10 * p.x + M11 * p.y + M12 * p.z + M13;
            double z = M20 * p.x + M21 * p.y + M22 * p.z + M23;
            return new Vector3d(x, y, z);
        }

        public static CsgMatrix4 Multiply(in CsgMatrix4 a, in CsgMatrix4 b)
        {
            return new CsgMatrix4(
                a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20 + a.M03 * b.M30,
                a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21 + a.M03 * b.M31,
                a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22 + a.M03 * b.M32,
                a.M00 * b.M03 + a.M01 * b.M13 + a.M02 * b.M23 + a.M03 * b.M33,

                a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20 + a.M13 * b.M30,
                a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21 + a.M13 * b.M31,
                a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22 + a.M13 * b.M32,
                a.M10 * b.M03 + a.M11 * b.M13 + a.M12 * b.M23 + a.M13 * b.M33,

                a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20 + a.M23 * b.M30,
                a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21 + a.M23 * b.M31,
                a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22 + a.M23 * b.M32,
                a.M20 * b.M03 + a.M21 * b.M13 + a.M22 * b.M23 + a.M23 * b.M33,

                a.M30 * b.M00 + a.M31 * b.M10 + a.M32 * b.M20 + a.M33 * b.M30,
                a.M30 * b.M01 + a.M31 * b.M11 + a.M32 * b.M21 + a.M33 * b.M31,
                a.M30 * b.M02 + a.M31 * b.M12 + a.M32 * b.M22 + a.M33 * b.M32,
                a.M30 * b.M03 + a.M31 * b.M13 + a.M32 * b.M23 + a.M33 * b.M33);
        }

        public static bool TryFromCsgValue(CsgValue v, out CsgMatrix4 mat)
        {
            mat = Identity;
            if (v == null || v.Kind != CsgValueKind.Array || v.ArrayValue == null || v.ArrayValue.Count < 3 || v.ArrayValue.Count > 4)
                return false;
            double[] vals = new double[16];
            vals[15] = 1.0;
            for (int r = 0; r < v.ArrayValue.Count; ++r) {
                CsgValue row = v.ArrayValue[r];
                if (row == null || row.Kind != CsgValueKind.Array || row.ArrayValue == null || row.ArrayValue.Count != 4)
                    return false;
                for (int c = 0; c < 4; ++c) {
                    CsgValue cell = row.ArrayValue[c];
                    if (cell == null || cell.Kind != CsgValueKind.Number || !double.IsFinite(cell.NumberValue))
                        return false;
                    vals[r * 4 + c] = cell.NumberValue;
                }
            }
            mat = new CsgMatrix4(
                vals[0], vals[1], vals[2], vals[3],
                vals[4], vals[5], vals[6], vals[7],
                vals[8], vals[9], vals[10], vals[11],
                vals[12], vals[13], vals[14], vals[15]);
            return mat.IsFinite;
        }
    }
}

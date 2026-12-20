// Ported from mlivesu/cinolib (include/cinolib/hex_transition_schemes.h)
// Commit: b042a267eb4d9da309e836cdad9c969cd674734d
// Coordinates are scaled by 20 into exact integers in [0, 20]^3 (GridScale = 20).
//
// Copyright(C) 2016: Marco Livesu
//
// The MIT License
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NON INFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

namespace HexMeshSpike
{
    public enum HexTransition
    {
        Flat,
        Flat_Convex,
        Convex_1,
        Convex_2,
        Convex_3,
        Edge,
        Vert_center,
        Vert_side,
        Edge_WB,
        Vert_center_WB_1,
        Vert_center_WB_2,
        Vert_center_WB_3,
        Vert_side_WB,
    }

    public readonly struct Int3 : System.IEquatable<Int3>
    {
        public readonly int X, Y, Z;
        public Int3(int x, int y, int z) { X = x; Y = y; Z = z; }
        public bool Equals(Int3 o) => X == o.X && Y == o.Y && Z == o.Z;
        public override bool Equals(object o) => o is Int3 other && Equals(other);
        public override int GetHashCode() => System.HashCode.Combine(X, Y, Z);
        public static bool operator ==(Int3 a, Int3 b) => a.Equals(b);
        public static bool operator !=(Int3 a, Int3 b) => !a.Equals(b);
        public static Int3 operator +(Int3 a, Int3 b) => new Int3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Int3 operator -(Int3 a, Int3 b) => new Int3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public override string ToString() => $"({X},{Y},{Z})";
    }

    public sealed class TransitionSchemeDef
    {
        public readonly HexTransition Kind;
        public readonly Int3[] Verts;
        public readonly int[][] Faces;
        public readonly int[][] Polys;
        public readonly bool[][] Winding;

        public TransitionSchemeDef(HexTransition kind, Int3[] verts, int[][] faces, int[][] polys, bool[][] winding)
        {
            Kind = kind;
            Verts = verts;
            Faces = faces;
            Polys = polys;
            Winding = winding;
        }
    }

    public static class TransitionSchemesData
    {
        public const int GridScale = 20;

        public static readonly TransitionSchemeDef[] All = new TransitionSchemeDef[]
        {
            new TransitionSchemeDef(
                HexTransition.Flat,
                new Int3[] { new(0,0,0), new(20,0,0), new(0,20,0), new(20,20,0), new(0,0,20), new(20,0,20), new(0,20,20), new(20,20,20), new(0,6,0), new(10,0,10), new(0,0,10), new(20,0,10), new(0,10,0), new(10,6,0), new(20,10,0), new(10,0,20), new(10,0,0), new(0,10,20) },
                new int[][] { new[] { 10, 4, 15, 9 }, new[] { 9, 15, 5, 11 }, new[] { 0, 10, 9, 16 }, new[] { 16, 9, 11, 1 }, new[] { 6, 7, 3, 2 }, new[] { 10, 0, 8 }, new[] { 9, 16, 13 }, new[] { 11, 1, 14 }, new[] { 0, 16, 13, 8 }, new[] { 16, 1, 14, 13 }, new[] { 10, 9, 13, 8 }, new[] { 9, 11, 14, 13 }, new[] { 4, 15, 17 }, new[] { 8, 13, 12 }, new[] { 17, 12, 2, 6 }, new[] { 12, 13, 14, 3, 2 }, new[] { 8, 10, 4, 17, 12 }, new[] { 13, 9, 15, 17, 12 }, new[] { 5, 15, 17, 6, 7 }, new[] { 11, 5, 7, 3, 14 } },
                new int[][] { new[] { 5, 6, 8, 10, 2 }, new[] { 6, 7, 9, 11, 3 }, new[] { 10, 13, 12, 16, 17, 0 }, new[] { 11, 17, 15, 19, 18, 14, 4, 1 } },
                new bool[][] { new[] { false, true, false, true, false }, new[] { false, true, false, true, false }, new[] { false, false, true, true, false, false }, new[] { false, true, false, false, false, false, true, false } }),
            new TransitionSchemeDef(
                HexTransition.Flat_Convex,
                new Int3[] { new(0,0,0), new(20,0,0), new(0,20,0), new(20,20,0), new(0,0,20), new(20,0,20), new(0,20,20), new(20,20,20), new(0,6,0), new(10,0,10), new(0,0,10), new(20,0,10), new(0,10,0), new(10,6,0), new(20,10,0), new(10,0,20), new(10,0,0), new(0,10,20), new(10,20,20), new(20,20,10), new(20,10,20) },
                new int[][] { new[] { 10, 4, 15, 9 }, new[] { 9, 15, 5, 11 }, new[] { 0, 10, 9, 16 }, new[] { 16, 9, 11, 1 }, new[] { 19, 3, 14, 11, 5, 20 }, new[] { 10, 0, 8 }, new[] { 9, 16, 13 }, new[] { 11, 1, 14 }, new[] { 0, 16, 13, 8 }, new[] { 16, 1, 14, 13 }, new[] { 10, 9, 13, 8 }, new[] { 9, 11, 14, 13 }, new[] { 4, 15, 17 }, new[] { 8, 13, 12 }, new[] { 17, 12, 2, 6 }, new[] { 12, 13, 14, 3, 2 }, new[] { 8, 10, 4, 17, 12 }, new[] { 13, 9, 15, 17, 12 }, new[] { 20, 5, 15, 17, 6, 18 }, new[] { 19, 3, 2, 6, 18 }, new[] { 18, 19, 20 }, new[] { 7, 19, 20 }, new[] { 18, 7, 20 }, new[] { 18, 19, 7 } },
                new int[][] { new[] { 5, 6, 8, 10, 2 }, new[] { 6, 7, 9, 11, 3 }, new[] { 10, 13, 12, 16, 17, 0 }, new[] { 11, 17, 15, 4, 18, 14, 19, 1, 20 }, new[] { 20, 21, 22, 23 } },
                new bool[][] { new[] { false, true, false, true, false }, new[] { false, true, false, true, false }, new[] { false, false, true, true, false, false }, new[] { false, true, false, false, false, false, true, false, false }, new[] { true, false, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Convex_1,
                new Int3[] { new(0,0,0), new(20,20,20), new(20,20,0), new(20,0,20), new(0,20,20), new(0,0,20), new(20,0,0), new(0,20,0), new(0,10,0), new(10,0,0), new(0,0,10) },
                new int[][] { new[] { 6, 3, 1, 2 }, new[] { 3, 5, 4, 1 }, new[] { 7, 2, 1, 4 }, new[] { 8, 0, 9 }, new[] { 8, 0, 10 }, new[] { 8, 9, 10 }, new[] { 0, 9, 10 }, new[] { 5, 3, 6, 9, 10 }, new[] { 6, 2, 7, 8, 9 }, new[] { 5, 4, 7, 8, 10 } },
                new int[][] { new[] { 6, 3, 4, 5 }, new[] { 5, 7, 8, 9, 0, 1, 2 } },
                new bool[][] { new[] { true, false, true, false }, new[] { true, false, false, true, false, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Convex_2,
                new Int3[] { new(0,0,0), new(20,20,20), new(20,20,0), new(20,0,20), new(0,20,20), new(0,0,20), new(20,0,0), new(0,20,0), new(0,10,0), new(10,0,0), new(0,0,10), new(0,10,20), new(10,20,20), new(0,20,10) },
                new int[][] { new[] { 6, 3, 1, 2 }, new[] { 13, 7, 8, 10, 5, 11 }, new[] { 12, 1, 3, 5, 11 }, new[] { 8, 0, 9 }, new[] { 8, 0, 10 }, new[] { 8, 9, 10 }, new[] { 0, 9, 10 }, new[] { 5, 3, 6, 9, 10 }, new[] { 6, 2, 7, 8, 9 }, new[] { 13, 7, 2, 1, 12 }, new[] { 11, 12, 13 }, new[] { 4, 12, 13 }, new[] { 11, 4, 13 }, new[] { 11, 12, 4 } },
                new int[][] { new[] { 6, 3, 4, 5 }, new[] { 5, 7, 8, 1, 0, 2, 9, 10 }, new[] { 10, 11, 12, 13 } },
                new bool[][] { new[] { true, false, true, false }, new[] { true, false, false, true, false, false, false, true }, new[] { false, true, true, true } }),
            new TransitionSchemeDef(
                HexTransition.Convex_3,
                new Int3[] { new(0,0,0), new(20,20,20), new(20,20,0), new(20,0,20), new(0,20,20), new(0,0,20), new(20,0,0), new(0,20,0), new(0,10,0), new(10,0,0), new(0,0,10), new(0,10,20), new(10,20,20), new(0,20,10), new(20,20,10), new(20,10,0), new(10,20,0) },
                new int[][] { new[] { 16, 7, 8, 9, 6, 15 }, new[] { 13, 7, 8, 10, 5, 11 }, new[] { 12, 1, 3, 5, 11 }, new[] { 8, 0, 9 }, new[] { 8, 0, 10 }, new[] { 8, 9, 10 }, new[] { 0, 9, 10 }, new[] { 5, 3, 6, 9, 10 }, new[] { 15, 6, 3, 1, 14 }, new[] { 14, 1, 12, 13, 7, 16 }, new[] { 11, 12, 13 }, new[] { 4, 12, 13 }, new[] { 11, 4, 13 }, new[] { 11, 12, 4 }, new[] { 14, 15, 16 }, new[] { 2, 15, 16 }, new[] { 14, 2, 16 }, new[] { 14, 15, 2 } },
                new int[][] { new[] { 6, 3, 4, 5 }, new[] { 5, 7, 0, 1, 8, 2, 9, 10, 14 }, new[] { 10, 11, 12, 13 }, new[] { 14, 15, 16, 17 } },
                new bool[][] { new[] { true, false, true, false }, new[] { true, false, false, true, false, false, false, true, true }, new[] { false, true, true, true }, new[] { false, true, true, true } }),
            new TransitionSchemeDef(
                HexTransition.Edge,
                new Int3[] { new(0,0,0), new(20,0,20), new(20,20,10), new(20,20,0), new(20,20,20), new(20,0,6), new(20,10,0), new(20,0,10), new(20,0,0), new(0,10,20), new(0,0,20), new(0,20,10), new(0,10,10), new(0,0,10), new(0,20,0), new(0,10,0), new(0,20,20), new(10,20,0), new(10,10,0), new(10,0,0), new(6,0,20), new(6,0,10), new(10,0,6), new(10,0,20), new(10,20,20) },
                new int[][] { new[] { 5, 6, 3, 2, 7 }, new[] { 6, 8, 5 }, new[] { 2, 7, 1, 4 }, new[] { 9, 12, 11, 16 }, new[] { 10, 13, 12, 9 }, new[] { 12, 15, 14, 11 }, new[] { 13, 0, 15, 12 }, new[] { 15, 18, 17, 14 }, new[] { 0, 19, 18, 15 }, new[] { 18, 6, 3, 17 }, new[] { 19, 8, 6, 18 }, new[] { 9, 10, 20 }, new[] { 12, 13, 21 }, new[] { 18, 19, 22 }, new[] { 16, 11, 24 }, new[] { 3, 17, 2 }, new[] { 10, 13, 21, 20 }, new[] { 19, 8, 5, 22 }, new[] { 9, 12, 21, 20 }, new[] { 18, 6, 5, 22 }, new[] { 20, 21, 23 }, new[] { 5, 22, 7 }, new[] { 22, 21, 13, 0, 19 }, new[] { 22, 21, 12, 15, 18 }, new[] { 22, 21, 23, 1, 7 }, new[] { 24, 11, 12, 21, 23 }, new[] { 2, 17, 18, 22, 7 }, new[] { 16, 24, 23, 20, 9 }, new[] { 23, 24, 4, 1 }, new[] { 24, 11, 14, 17, 2, 4 } },
                new int[][] { new[] { 4, 11, 12, 16, 18 }, new[] { 6, 8, 12, 13, 22, 23 }, new[] { 10, 13, 1, 17, 19 }, new[] { 3, 27, 18, 20, 14, 25 }, new[] { 9, 0, 19, 21, 15, 26 }, new[] { 5, 7, 25, 26, 28, 2, 29, 24, 23 } },
                new bool[][] { new[] { false, true, false, true, false }, new[] { false, false, true, false, true, false }, new[] { false, true, false, true, false }, new[] { false, false, true, true, false, false }, new[] { false, true, true, false, true, true }, new[] { false, false, true, false, false, false, false, false, true } }),
            new TransitionSchemeDef(
                HexTransition.Vert_center,
                new Int3[] { new(0,0,0), new(0,20,10), new(0,20,20), new(0,10,0), new(0,10,10), new(0,10,20), new(0,20,0), new(0,0,10), new(0,0,20), new(10,0,0), new(10,0,10), new(10,0,20), new(20,0,0), new(20,0,10), new(20,0,20), new(10,10,0), new(20,10,0), new(10,20,0), new(20,20,0), new(20,20,20), new(6,20,20), new(10,20,20), new(20,6,20), new(20,10,20), new(20,20,6), new(20,20,10), new(6,10,20), new(20,6,10), new(10,20,6) },
                new int[][] { new[] { 6, 1, 4, 3 }, new[] { 1, 2, 5, 4 }, new[] { 3, 4, 7, 0 }, new[] { 4, 5, 8, 7 }, new[] { 0, 7, 10, 9 }, new[] { 7, 8, 11, 10 }, new[] { 9, 10, 13, 12 }, new[] { 10, 11, 14, 13 }, new[] { 16, 18, 17, 15 }, new[] { 16, 15, 9, 12 }, new[] { 15, 3, 0, 9 }, new[] { 15, 17, 6, 3 }, new[] { 5, 26, 20, 2 }, new[] { 14, 22, 27, 13 }, new[] { 18, 24, 28, 17 }, new[] { 5, 26, 4 }, new[] { 2, 20, 1 }, new[] { 10, 27, 13 }, new[] { 14, 22, 11 }, new[] { 15, 28, 17 }, new[] { 16, 24, 18 }, new[] { 1, 20, 26, 4 }, new[] { 11, 22, 27, 10 }, new[] { 16, 24, 28, 15 }, new[] { 20, 21, 26 }, new[] { 22, 23, 27 }, new[] { 24, 25, 28 }, new[] { 21, 20, 1, 6, 17, 28 }, new[] { 23, 22, 11, 8, 5, 26 }, new[] { 25, 24, 16, 12, 13, 27 }, new[] { 21, 19, 25, 28 }, new[] { 21, 19, 23, 26 }, new[] { 23, 19, 25, 27 }, new[] { 26, 4, 7, 10, 27, 23 }, new[] { 27, 10, 9, 15, 28, 25 }, new[] { 28, 15, 3, 4, 26, 21 } },
                new int[][] { new[] { 1, 12, 15, 16, 21 }, new[] { 7, 13, 17, 18, 22 }, new[] { 8, 14, 19, 20, 23 }, new[] { 0, 11, 24, 35, 21, 19, 27 }, new[] { 3, 5, 25, 33, 22, 15, 28 }, new[] { 9, 6, 26, 34, 23, 17, 29 }, new[] { 2, 10, 4, 33, 34, 35, 30, 31, 32 } },
                new bool[][] { new[] { false, true, false, true, true }, new[] { false, false, true, true, true }, new[] { false, false, true, false, true }, new[] { false, false, false, false, false, false, false }, new[] { false, false, false, false, false, true, false }, new[] { false, false, false, false, false, false, false }, new[] { false, false, false, true, true, true, true, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Vert_side,
                new Int3[] { new(0,0,10), new(0,0,20), new(0,0,0), new(10,0,0), new(20,0,0), new(20,0,20), new(6,0,20), new(10,0,20), new(20,0,6), new(20,0,10), new(10,0,6), new(6,10,20), new(20,20,10), new(0,10,20), new(0,20,10), new(20,10,0), new(0,20,0), new(10,10,0), new(0,10,0), new(20,20,0), new(20,20,20), new(10,20,20), new(0,10,10), new(0,20,20), new(10,20,0) },
                new int[][] { new[] { 4, 8, 10, 3 }, new[] { 1, 6, 0 }, new[] { 8, 9, 10 }, new[] { 7, 6, 0, 2, 3, 10 }, new[] { 7, 5, 9, 10 }, new[] { 6, 11, 22, 0 }, new[] { 11, 13, 22 }, new[] { 8, 10, 17, 15 }, new[] { 18, 22, 14, 16 }, new[] { 12, 19, 15, 8, 9 }, new[] { 22, 13, 23, 14 }, new[] { 6, 11, 13, 1 }, new[] { 12, 24, 17, 10, 9 }, new[] { 9, 5, 20, 12 }, new[] { 4, 3, 17, 15 }, new[] { 12, 19, 24 }, new[] { 7, 6, 11 }, new[] { 21, 14, 23 }, new[] { 5, 20, 21, 11, 7 }, new[] { 0, 1, 13, 22 }, new[] { 14, 22, 11, 21 }, new[] { 13, 23, 21, 11 }, new[] { 7, 11, 22, 18, 17, 10 }, new[] { 24, 12, 20, 21, 14, 16 }, new[] { 2, 0, 22, 18 }, new[] { 15, 17, 24, 19 }, new[] { 8, 4, 15 }, new[] { 17, 18, 16, 24 }, new[] { 10, 3, 17 }, new[] { 2, 3, 17, 18 } },
                new int[][] { new[] { 11, 6, 1, 19, 5 }, new[] { 10, 21, 6, 17, 20 }, new[] { 8, 27, 20, 22, 12, 4, 13, 18, 23 }, new[] { 29, 24, 5, 16, 22, 3, 28 }, new[] { 25, 7, 9, 15, 12, 2 }, new[] { 14, 26, 28, 0, 7 } },
                new bool[][] { new[] { true, false, false, true, false }, new[] { true, false, true, true, false }, new[] { true, true, true, true, false, false, false, true, false }, new[] { false, true, true, false, false, true, true }, new[] { true, true, false, true, true, true }, new[] { true, true, false, true, false } }),
            new TransitionSchemeDef(
                HexTransition.Edge_WB,
                new Int3[] { new(0,0,0), new(20,0,20), new(20,20,10), new(20,20,0), new(20,20,20), new(20,0,6), new(20,10,0), new(20,0,10), new(20,0,0), new(0,10,20), new(0,0,20), new(0,20,10), new(0,10,10), new(0,0,10), new(0,20,0), new(0,10,0), new(0,20,20), new(10,20,0), new(10,10,0), new(10,0,0), new(6,0,20), new(6,0,10), new(10,0,6), new(10,0,20), new(10,20,20), new(0,10,5), new(0,15,0), new(0,5,0), new(5,10,0) },
                new int[][] { new[] { 5, 6, 3, 2, 7 }, new[] { 6, 8, 5 }, new[] { 2, 7, 1, 4 }, new[] { 9, 12, 11, 16 }, new[] { 10, 13, 12, 9 }, new[] { 26, 14, 11, 12, 25 }, new[] { 25, 26, 28 }, new[] { 28, 18, 17, 14, 26 }, new[] { 15, 26, 28 }, new[] { 18, 6, 3, 17 }, new[] { 19, 8, 6, 18 }, new[] { 9, 10, 20 }, new[] { 12, 13, 21 }, new[] { 18, 19, 22 }, new[] { 16, 11, 24 }, new[] { 3, 17, 2 }, new[] { 10, 13, 21, 20 }, new[] { 19, 8, 5, 22 }, new[] { 9, 12, 21, 20 }, new[] { 18, 6, 5, 22 }, new[] { 20, 21, 23 }, new[] { 5, 22, 7 }, new[] { 22, 21, 13, 0, 19 }, new[] { 25, 26, 15 }, new[] { 22, 21, 23, 1, 7 }, new[] { 24, 11, 12, 21, 23 }, new[] { 2, 17, 18, 22, 7 }, new[] { 16, 24, 23, 20, 9 }, new[] { 23, 24, 4, 1 }, new[] { 24, 11, 14, 17, 2, 4 }, new[] { 25, 27, 28 }, new[] { 15, 27, 28 }, new[] { 25, 15, 28 }, new[] { 25, 27, 15 }, new[] { 25, 12, 13, 0, 27 }, new[] { 27, 0, 19, 18, 28 }, new[] { 28, 18, 22, 21, 12, 25 } },
                new int[][] { new[] { 4, 11, 12, 16, 18 }, new[] { 6, 8, 32, 23 }, new[] { 10, 13, 1, 17, 19 }, new[] { 3, 27, 18, 20, 14, 25 }, new[] { 9, 0, 19, 21, 15, 26 }, new[] { 5, 7, 25, 26, 28, 2, 29, 24, 36, 6 }, new[] { 30, 31, 32, 33 }, new[] { 34, 35, 12, 13, 22, 36, 30 } },
                new bool[][] { new[] { false, true, false, true, false }, new[] { false, true, true, true }, new[] { false, true, false, true, false }, new[] { false, false, true, true, false, false }, new[] { false, true, true, false, true, true }, new[] { false, false, true, false, false, false, false, false, true, true }, new[] { true, false, false, false }, new[] { false, false, true, false, true, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Vert_center_WB_1,
                new Int3[] { new(0,0,0), new(0,20,10), new(0,20,20), new(0,10,0), new(0,10,10), new(0,10,20), new(0,20,0), new(0,0,10), new(0,0,20), new(10,0,0), new(10,0,10), new(10,0,20), new(20,0,0), new(20,0,10), new(20,0,20), new(10,10,0), new(20,10,0), new(10,20,0), new(20,20,0), new(20,20,20), new(6,20,20), new(10,20,20), new(20,6,20), new(20,10,20), new(20,20,6), new(20,20,10), new(6,10,20), new(20,6,10), new(10,20,6), new(0,5,10), new(0,0,5), new(0,0,15), new(5,0,10) },
                new int[][] { new[] { 6, 1, 4, 3 }, new[] { 1, 2, 5, 4 }, new[] { 30, 0, 3, 4, 29 }, new[] { 29, 30, 32 }, new[] { 32, 10, 9, 0, 30 }, new[] { 7, 30, 32 }, new[] { 9, 10, 13, 12 }, new[] { 10, 11, 14, 13 }, new[] { 16, 18, 17, 15 }, new[] { 16, 15, 9, 12 }, new[] { 15, 3, 0, 9 }, new[] { 15, 17, 6, 3 }, new[] { 5, 26, 20, 2 }, new[] { 14, 22, 27, 13 }, new[] { 18, 24, 28, 17 }, new[] { 5, 26, 4 }, new[] { 2, 20, 1 }, new[] { 10, 27, 13 }, new[] { 14, 22, 11 }, new[] { 15, 28, 17 }, new[] { 16, 24, 18 }, new[] { 1, 20, 26, 4 }, new[] { 11, 22, 27, 10 }, new[] { 16, 24, 28, 15 }, new[] { 20, 21, 26 }, new[] { 22, 23, 27 }, new[] { 24, 25, 28 }, new[] { 21, 20, 1, 6, 17, 28 }, new[] { 23, 22, 11, 8, 5, 26 }, new[] { 25, 24, 16, 12, 13, 27 }, new[] { 21, 19, 25, 28 }, new[] { 21, 19, 23, 26 }, new[] { 23, 19, 25, 27 }, new[] { 29, 30, 7 }, new[] { 27, 10, 9, 15, 28, 25 }, new[] { 28, 15, 3, 4, 26, 21 }, new[] { 29, 31, 32 }, new[] { 7, 31, 32 }, new[] { 29, 7, 32 }, new[] { 29, 31, 7 }, new[] { 29, 4, 5, 8, 31 }, new[] { 31, 8, 11, 10, 32 }, new[] { 32, 10, 27, 23, 26, 4, 29 } },
                new int[][] { new[] { 1, 12, 15, 16, 21 }, new[] { 7, 13, 17, 18, 22 }, new[] { 8, 14, 19, 20, 23 }, new[] { 0, 11, 24, 35, 21, 19, 27 }, new[] { 3, 5, 38, 33 }, new[] { 9, 6, 26, 34, 23, 17, 29 }, new[] { 2, 10, 4, 42, 34, 35, 30, 31, 32, 3 }, new[] { 36, 37, 38, 39 }, new[] { 40, 41, 25, 42, 22, 15, 28, 36 } },
                new bool[][] { new[] { false, true, false, true, true }, new[] { false, false, true, true, true }, new[] { false, false, true, false, true }, new[] { false, false, false, false, false, false, false }, new[] { false, true, true, true }, new[] { false, false, false, false, false, false, false }, new[] { false, false, false, true, true, true, true, false, false, true }, new[] { true, false, false, false }, new[] { false, false, false, false, false, true, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Vert_center_WB_2,
                new Int3[] { new(0,0,0), new(0,20,10), new(0,20,20), new(0,10,0), new(0,10,10), new(0,10,20), new(0,20,0), new(0,0,10), new(0,0,20), new(10,0,0), new(10,0,10), new(10,0,20), new(20,0,0), new(20,0,10), new(20,0,20), new(10,10,0), new(20,10,0), new(10,20,0), new(20,20,0), new(20,20,20), new(6,20,20), new(10,20,20), new(20,6,20), new(20,10,20), new(20,20,6), new(20,20,10), new(6,10,20), new(20,6,10), new(10,20,6), new(0,5,10), new(0,0,5), new(0,0,15), new(5,0,10), new(10,0,5), new(5,0,0), new(15,0,0), new(10,5,0) },
                new int[][] { new[] { 6, 1, 4, 3 }, new[] { 1, 2, 5, 4 }, new[] { 30, 0, 3, 4, 29 }, new[] { 29, 30, 32 }, new[] { 36, 15, 3, 0, 34 }, new[] { 7, 30, 32 }, new[] { 33, 34, 36 }, new[] { 10, 11, 14, 13 }, new[] { 16, 18, 17, 15 }, new[] { 9, 34, 36 }, new[] { 34, 0, 30, 32, 10, 33 }, new[] { 15, 17, 6, 3 }, new[] { 5, 26, 20, 2 }, new[] { 14, 22, 27, 13 }, new[] { 18, 24, 28, 17 }, new[] { 5, 26, 4 }, new[] { 2, 20, 1 }, new[] { 10, 27, 13 }, new[] { 14, 22, 11 }, new[] { 15, 28, 17 }, new[] { 16, 24, 18 }, new[] { 1, 20, 26, 4 }, new[] { 11, 22, 27, 10 }, new[] { 16, 24, 28, 15 }, new[] { 20, 21, 26 }, new[] { 22, 23, 27 }, new[] { 24, 25, 28 }, new[] { 21, 20, 1, 6, 17, 28 }, new[] { 23, 22, 11, 8, 5, 26 }, new[] { 25, 24, 16, 12, 13, 27 }, new[] { 21, 19, 25, 28 }, new[] { 21, 19, 23, 26 }, new[] { 23, 19, 25, 27 }, new[] { 29, 30, 7 }, new[] { 33, 34, 9 }, new[] { 28, 15, 3, 4, 26, 21 }, new[] { 29, 31, 32 }, new[] { 7, 31, 32 }, new[] { 29, 7, 32 }, new[] { 29, 31, 7 }, new[] { 29, 4, 5, 8, 31 }, new[] { 31, 8, 11, 10, 32 }, new[] { 32, 10, 27, 23, 26, 4, 29 }, new[] { 33, 35, 36 }, new[] { 9, 35, 36 }, new[] { 33, 9, 36 }, new[] { 33, 35, 9 }, new[] { 35, 12, 16, 15, 36 }, new[] { 33, 10, 13, 12, 35 }, new[] { 36, 15, 28, 25, 27, 10, 33 } },
                new int[][] { new[] { 1, 12, 15, 16, 21 }, new[] { 7, 13, 17, 18, 22 }, new[] { 8, 14, 19, 20, 23 }, new[] { 0, 11, 24, 35, 21, 19, 27 }, new[] { 3, 5, 38, 33 }, new[] { 6, 9, 45, 34 }, new[] { 2, 4, 10, 42, 49, 35, 30, 31, 32, 3, 6 }, new[] { 36, 37, 38, 39 }, new[] { 40, 41, 25, 42, 22, 15, 28, 36 }, new[] { 43, 44, 45, 46 }, new[] { 47, 48, 26, 49, 23, 17, 29, 43 } },
                new bool[][] { new[] { false, true, false, true, true }, new[] { false, false, true, true, true }, new[] { false, false, true, false, true }, new[] { false, false, false, false, false, false, false }, new[] { false, true, true, true }, new[] { false, true, true, true }, new[] { false, false, false, true, true, true, true, false, false, true, true }, new[] { true, false, false, false }, new[] { false, false, false, false, false, true, false, false }, new[] { true, false, false, false }, new[] { false, false, false, false, false, false, false, false } }),
            new TransitionSchemeDef(
                HexTransition.Vert_center_WB_3,
                new Int3[] { new(0,0,0), new(0,20,10), new(0,20,20), new(0,10,0), new(0,10,10), new(0,10,20), new(0,20,0), new(0,0,10), new(0,0,20), new(10,0,0), new(10,0,10), new(10,0,20), new(20,0,0), new(20,0,10), new(20,0,20), new(10,10,0), new(20,10,0), new(10,20,0), new(20,20,0), new(20,20,20), new(6,20,20), new(10,20,20), new(20,6,20), new(20,10,20), new(20,20,6), new(20,20,10), new(6,10,20), new(20,6,10), new(10,20,6), new(0,5,10), new(0,0,5), new(0,0,15), new(5,0,10), new(10,0,5), new(5,0,0), new(15,0,0), new(10,5,0), new(0,10,5), new(0,15,0), new(0,5,0), new(5,10,0) },
                new int[][] { new[] { 37, 39, 40 }, new[] { 1, 2, 5, 4 }, new[] { 37, 4, 29, 30, 0, 39 }, new[] { 29, 30, 32 }, new[] { 39, 0, 34, 36, 15, 40 }, new[] { 7, 30, 32 }, new[] { 33, 34, 36 }, new[] { 10, 11, 14, 13 }, new[] { 16, 18, 17, 15 }, new[] { 9, 34, 36 }, new[] { 34, 0, 30, 32, 10, 33 }, new[] { 3, 39, 40 }, new[] { 5, 26, 20, 2 }, new[] { 14, 22, 27, 13 }, new[] { 18, 24, 28, 17 }, new[] { 5, 26, 4 }, new[] { 2, 20, 1 }, new[] { 10, 27, 13 }, new[] { 14, 22, 11 }, new[] { 15, 28, 17 }, new[] { 16, 24, 18 }, new[] { 1, 20, 26, 4 }, new[] { 11, 22, 27, 10 }, new[] { 16, 24, 28, 15 }, new[] { 20, 21, 26 }, new[] { 22, 23, 27 }, new[] { 24, 25, 28 }, new[] { 21, 20, 1, 6, 17, 28 }, new[] { 23, 22, 11, 8, 5, 26 }, new[] { 25, 24, 16, 12, 13, 27 }, new[] { 21, 19, 25, 28 }, new[] { 21, 19, 23, 26 }, new[] { 23, 19, 25, 27 }, new[] { 29, 30, 7 }, new[] { 33, 34, 9 }, new[] { 37, 39, 3 }, new[] { 29, 31, 32 }, new[] { 7, 31, 32 }, new[] { 29, 7, 32 }, new[] { 29, 31, 7 }, new[] { 29, 4, 5, 8, 31 }, new[] { 31, 8, 11, 10, 32 }, new[] { 32, 10, 27, 23, 26, 4, 29 }, new[] { 33, 35, 36 }, new[] { 9, 35, 36 }, new[] { 33, 9, 36 }, new[] { 33, 35, 9 }, new[] { 35, 12, 16, 15, 36 }, new[] { 33, 10, 13, 12, 35 }, new[] { 36, 15, 28, 25, 27, 10, 33 }, new[] { 37, 38, 40 }, new[] { 3, 38, 40 }, new[] { 37, 3, 40 }, new[] { 37, 38, 3 }, new[] { 38, 6, 1, 4, 37 }, new[] { 40, 15, 17, 6, 38 }, new[] { 37, 4, 26, 21, 28, 15, 40 } },
                new int[][] { new[] { 1, 12, 15, 16, 21 }, new[] { 7, 13, 17, 18, 22 }, new[] { 8, 14, 19, 20, 23 }, new[] { 0, 11, 52, 35 }, new[] { 3, 5, 38, 33 }, new[] { 6, 9, 45, 34 }, new[] { 2, 4, 10, 42, 49, 56, 30, 31, 32, 3, 6, 0 }, new[] { 36, 37, 38, 39 }, new[] { 40, 41, 25, 42, 22, 15, 28, 36 }, new[] { 43, 44, 45, 46 }, new[] { 47, 48, 26, 49, 23, 17, 29, 43 }, new[] { 50, 51, 52, 53 }, new[] { 54, 55, 24, 56, 21, 19, 27, 50 } },
                new bool[][] { new[] { false, true, false, true, true }, new[] { false, false, true, true, true }, new[] { false, false, true, false, true }, new[] { true, false, false, false }, new[] { false, true, true, true }, new[] { false, true, true, true }, new[] { false, false, false, true, true, true, true, false, false, true, true, false }, new[] { true, false, false, false }, new[] { false, false, false, false, false, true, false, false }, new[] { true, false, false, false }, new[] { false, false, false, false, false, false, false, false }, new[] { false, true, true, true }, new[] { false, false, false, false, false, false, false, true } }),
            new TransitionSchemeDef(
                HexTransition.Vert_side_WB,
                new Int3[] { new(0,0,0), new(0,0,10), new(0,0,20), new(0,10,0), new(0,20,0), new(0,20,20), new(0,6,20), new(0,10,20), new(0,20,6), new(0,20,10), new(0,6,10), new(10,20,6), new(20,10,20), new(10,20,0), new(20,10,0), new(10,0,20), new(20,0,0), new(10,0,10), new(10,0,0), new(20,0,20), new(20,20,20), new(20,20,10), new(10,10,0), new(20,20,0), new(20,0,10), new(10,5,0), new(15,0,0), new(10,0,5), new(5,0,0) },
                new int[][] { new[] { 2, 6, 10, 1 }, new[] { 3, 8, 4 }, new[] { 6, 7, 10 }, new[] { 9, 8, 3, 0, 1, 10 }, new[] { 7, 5, 9, 10 }, new[] { 8, 11, 22, 3 }, new[] { 11, 13, 22 }, new[] { 6, 10, 17, 15 }, new[] { 25, 27, 28 }, new[] { 12, 19, 15, 6, 7 }, new[] { 22, 13, 23, 14 }, new[] { 8, 11, 13, 4 }, new[] { 12, 24, 17, 10, 7 }, new[] { 7, 5, 20, 12 }, new[] { 2, 1, 17, 15 }, new[] { 12, 19, 24 }, new[] { 9, 8, 11 }, new[] { 21, 14, 23 }, new[] { 5, 20, 21, 11, 9 }, new[] { 3, 4, 13, 22 }, new[] { 14, 22, 11, 21 }, new[] { 13, 23, 21, 11 }, new[] { 18, 27, 28 }, new[] { 24, 12, 20, 21, 14, 16 }, new[] { 28, 0, 1, 17, 27 }, new[] { 15, 17, 24, 19 }, new[] { 6, 2, 15 }, new[] { 25, 18, 28 }, new[] { 10, 1, 17 }, new[] { 28, 0, 3, 22, 25 }, new[] { 25, 26, 27 }, new[] { 18, 26, 27 }, new[] { 25, 18, 27 }, new[] { 25, 26, 18 }, new[] { 25, 22, 14, 16, 26 }, new[] { 26, 16, 24, 17, 27 }, new[] { 27, 17, 10, 9, 11, 22, 25 } },
                new int[][] { new[] { 11, 6, 1, 19, 5 }, new[] { 10, 21, 6, 17, 20 }, new[] { 8, 22, 27, 32 }, new[] { 24, 29, 5, 16, 36, 3, 28, 8 }, new[] { 25, 7, 9, 15, 12, 2 }, new[] { 14, 26, 28, 0, 7 }, new[] { 30, 31, 32, 33 }, new[] { 34, 35, 20, 36, 12, 4, 13, 18, 23, 30 } },
                new bool[][] { new[] { true, false, true, true, false }, new[] { true, false, true, true, false }, new[] { false, true, true, false }, new[] { false, true, true, false, false, true, true, true }, new[] { true, true, false, true, true, true }, new[] { true, true, false, true, false }, new[] { false, true, true, true }, new[] { true, true, true, true, false, true, false, true, false, true } }),
        };

        public static TransitionSchemeDef Get(HexTransition kind) => All[(int)kind];
    }
}

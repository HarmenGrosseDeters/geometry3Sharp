using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    /// <summary> One cut of the demo's cut API (<c>DgmTileStore.Carve</c>), in a named frame. </summary>
    public readonly struct LigniteCut
    {
        public readonly double Px, Py, Axis, Lo, Hi, RIn, ROut, FloorZ, Window, TanB;
        public readonly string Class;
        public LigniteCut(string cls, double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanB)
        { Class = cls; Px = px; Py = py; Axis = axis; Lo = lo; Hi = hi; RIn = rIn; ROut = rOut; FloorZ = floorZ; Window = window; TanB = tanB; }
        public override string ToString() => FormattableString.Invariant($"{Class}: px {Px:R} py {Py:R} axis {Axis:R} lo {Lo:R} hi {Hi:R} rIn {RIn:R} rOut {ROut:R} floor {FloorZ:R} window {Window:R} tanB {TanB:R}");
        public LigniteCut With(double? px = null, double? py = null, double? floorZ = null, double? axis = null, double? lo = null, double? hi = null)
            => new LigniteCut(Class, px ?? Px, py ?? Py, axis ?? Axis, lo ?? Lo, hi ?? Hi, RIn, ROut, floorZ ?? FloorZ, Window, TanB);
    }

    /// <summary>
    /// A map of the demo's world onto itself that sends samples to samples: <c>g' = L g + o</c> on the integer sample index, with L one of the eight integer
    /// symmetries of the square grid and an integer offset o, and a vertical shift. A mesh vertex of sample g is at g + 0.5, so a point maps by
    /// <c>p' = L (p - h) + o + h</c>, h = (0.5, 0.5). Chunk seams are the planes <c>x, y = K k + 0.5</c>: they map to seams when o is a multiple of K and the
    /// patch spans <c>K m + 1</c> samples (the reversed index <c>K m - g</c> of a seam column is again a seam column).
    /// The diagonal of every cell's triangle split joins (i, j) to (i + 1, j + 1): it is kept by the translations, the transposition and the rotation by 180 degrees
    /// and flipped by the mirror and the 90 degree rotation. Scales are not frames of this demo (1 m grid, absolute snap distances in metres).
    /// </summary>
    public sealed class WorldFrame
    {
        public readonly string Name;
        public readonly int Lxx, Lxy, Lyx, Lyy, Ox, Oy;
        public readonly double Dz;
        public WorldFrame(string name, int lxx, int lxy, int lyx, int lyy, int ox, int oy, double dz = 0)
        { Name = name; Lxx = lxx; Lxy = lxy; Lyx = lyx; Lyy = lyy; Ox = ox; Oy = oy; Dz = dz; }

        public static WorldFrame Translate(int tx, int ty, double dz = 0) => new WorldFrame($"translate({tx},{ty},{dz})", 1, 0, 0, 1, tx, ty, dz);
        public static WorldFrame Transpose(int ox, int oy) => new WorldFrame("transpose", 0, 1, 1, 0, ox, oy);
        public static WorldFrame Rot180(int ox, int oy) => new WorldFrame("rot180", -1, 0, 0, -1, ox, oy);
        public static WorldFrame MirrorX(int ox, int oy) => new WorldFrame("mirrorX", -1, 0, 0, 1, ox, oy);
        public static WorldFrame Rot90(int ox, int oy) => new WorldFrame("rot90", 0, -1, 1, 0, ox, oy);

        public int Det => Lxx * Lyy - Lxy * Lyx;
        /// <summary> true if the diagonal (i, j)-(i + 1, j + 1) of the cell split is mapped to a diagonal of the same kind (parallel to (1, 1)) </summary>
        public bool KeepsCellDiagonal => Lxx + Lxy == Lyx + Lyy;

        public (int, int) Sample(int gx, int gy) => (Lxx * gx + Lxy * gy + Ox, Lyx * gx + Lyy * gy + Oy);
        public (double, double) Point(double x, double y)
        {
            double u = x - 0.5, v = y - 0.5;
            return (Lxx * u + Lxy * v + Ox + 0.5, Lyx * u + Lyy * v + Oy + 0.5);
        }
        public (double, double) InversePoint(double x, double y)
        {
            double u = x - 0.5 - Ox, v = y - 0.5 - Oy;   // L is orthogonal: inverse = transpose
            return (Lxx * u + Lyx * v + 0.5, Lxy * u + Lyy * v + 0.5);
        }
        public Vector3d Map(Vector3d p) { var (x, y) = Point(p.x, p.y); return new Vector3d(x, y, p.z + Dz); }
        public Vector3d Unmap(Vector3d p) { var (x, y) = InversePoint(p.x, p.y); return new Vector3d(x, y, p.z - Dz); }

        /// <summary> the cut as the demo's cut API sees it in the new frame (sector angle: the sector is [axis - lo, axis + hi] and its direction vector is mapped by L) </summary>
        public LigniteCut Apply(LigniteCut c)
        {
            var (px, py) = Point(c.Px, c.Py);
            double axis = c.Axis, lo = c.Lo, hi = c.Hi;
            if (Lxx == 1 && Lyy == 1 && Lxy == 0 && Lyx == 0) { /* translation: angles untouched, bit for bit */ }
            else if (Det == 1) axis = c.Axis + Math.Atan2(Lyx, Lxx);   // rotation by the angle of L e1 (0, pi/2, pi)
            else {
                // reflection about a line of angle psi/2: direction angle t -> psi - t, and the sector [t - lo, t + hi] -> [psi - t - hi, psi - t + lo]
                double psi = Lxx == -1 ? Math.PI : Math.PI / 2;   // mirror in x, transposition
                axis = psi - c.Axis; lo = c.Hi; hi = c.Lo;
            }
            return new LigniteCut(c.Class, px, py, axis, lo, hi, c.RIn, c.ROut, c.FloorZ + Dz, c.Window, c.TanB);
        }
    }
}

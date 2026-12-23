using System;
using g3;

namespace FragmentAssembly
{
    /// <summary>A rigid motion p -> R p + T, with R stored as the images of the three axes.</summary>
    readonly struct Rigid
    {
        public readonly Vector3d X, Y, Z, T;
        public Rigid(Vector3d x, Vector3d y, Vector3d z, Vector3d t) { X = x; Y = y; Z = z; T = t; }
        public static Rigid Identity => new Rigid(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.Zero);
        public Vector3d Turn(Vector3d v) => X * v.x + Y * v.y + Z * v.z;
        public Vector3d Map(Vector3d p) => Turn(p) + T;
        Vector3d TurnBack(Vector3d v) => new Vector3d(X.Dot(v), Y.Dot(v), Z.Dot(v));

        /// <summary>this after b</summary>
        public Rigid After(in Rigid b) => new Rigid(Turn(b.X), Turn(b.Y), Turn(b.Z), Map(b.T));

        public Rigid Inverse()
        {
            var x = TurnBack(Vector3d.AxisX);
            var y = TurnBack(Vector3d.AxisY);
            var z = TurnBack(Vector3d.AxisZ);
            return new Rigid(x, y, z, -TurnBack(T));
        }

        /// <summary>The rotation that takes the frame (a0, a1, a2) onto (b0, b1, b2), and point p onto q.</summary>
        public static Rigid Frames(Vector3d a0, Vector3d a1, Vector3d a2, Vector3d b0, Vector3d b1, Vector3d b2, Vector3d p, Vector3d q)
        {
            Vector3d turn(Vector3d v) => b0 * a0.Dot(v) + b1 * a1.Dot(v) + b2 * a2.Dot(v);
            return new Rigid(turn(Vector3d.AxisX), turn(Vector3d.AxisY), turn(Vector3d.AxisZ), q - turn(p));
        }
    }

    sealed class Rng
    {
        ulong state;
        public Rng(int seed) { state = (ulong)seed * 0x9E3779B97F4A7C15UL + 12345; }
        public double Next()
        {
            ulong z = state += 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return ((z ^ (z >> 31)) >> 11) * (1.0 / (1UL << 53));
        }
        public double Gauss() => Math.Sqrt(-2 * Math.Log(1 - Next())) * Math.Cos(2 * Math.PI * Next());

        public Rigid Pose(double reach)
        {
            double w, x, y, z, n;
            do {
                w = Gauss(); x = Gauss(); y = Gauss(); z = Gauss();
                n = Math.Sqrt(w * w + x * x + y * y + z * z);
            } while (n < 1e-6);
            w /= n; x /= n; y /= n; z /= n;
            return new Rigid(
                new Vector3d(1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)),
                new Vector3d(2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)),
                new Vector3d(2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)),
                new Vector3d(Next() - 0.5, Next() - 0.5, Next() - 0.5) * reach);
        }
    }
}

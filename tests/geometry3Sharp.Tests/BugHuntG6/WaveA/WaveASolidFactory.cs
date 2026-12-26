using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveAIndependentChecker;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA
{
    /// <summary>
    /// Procedural generator for 5 families of analytic solids (brackets, housings, pipes, hollow bodies,
    /// touching/multi-part assemblies) with exact inside/outside formulas, exact SDF, exact volumes,
    /// clean conformal reference meshes, and 8 real-file damage operators.
    /// </summary>
    public static class WaveASolidFactory
    {
        public readonly struct Box
        {
            public readonly double X0, Y0, Z0, X1, Y1, Z1;
            public Box(double x0, double y0, double z0, double x1, double y1, double z1)
            {
                X0 = x0; Y0 = y0; Z0 = z0; X1 = x1; Y1 = y1; Z1 = z1;
            }
            public double Volume => Math.Max(0, X1 - X0) * Math.Max(0, Y1 - Y0) * Math.Max(0, Z1 - Z0);
            public V3 Center => new V3(0.5 * (X0 + X1), 0.5 * (Y0 + Y1), 0.5 * (Z0 + Z1));
            public bool Contains(V3 p) => p.X > X0 && p.X < X1 && p.Y > Y0 && p.Y < Y1 && p.Z > Z0 && p.Z < Z1;
            public double Sdf(V3 p)
            {
                double cx = 0.5 * (X0 + X1), cy = 0.5 * (Y0 + Y1), cz = 0.5 * (Z0 + Z1);
                double hx = 0.5 * (X1 - X0), hy = 0.5 * (Y1 - Y0), hz = 0.5 * (Z1 - Z0);
                double qx = Math.Abs(p.X - cx) - hx;
                double qy = Math.Abs(p.Y - cy) - hy;
                double qz = Math.Abs(p.Z - cz) - hz;
                double outD = Math.Sqrt(Math.Max(qx, 0) * Math.Max(qx, 0) + Math.Max(qy, 0) * Math.Max(qy, 0) + Math.Max(qz, 0) * Math.Max(qz, 0));
                double inD = Math.Min(Math.Max(qx, Math.Max(qy, qz)), 0.0);
                return outD + inD;
            }
        }

        public sealed class BoxCsgSolid : IAnalyticSolid
        {
            public string Name { get; }
            public string Family { get; }
            public double ExactVolume { get; }
            public int ExpectedParts { get; }
            public int ExpectedHollows { get; }
            public V3 Min { get; }
            public V3 Max { get; }
            public double Diag { get; }
            public IReadOnlyList<V3> MustBeInsidePoints { get; }
            public IReadOnlyList<V3> MustBeOutsidePoints { get; }
            public RawMesh UndamagedRaw { get; }
            public DMesh3 UndamagedMesh { get; }

            readonly Box[] _add;
            readonly Box[] _sub;

            public BoxCsgSolid(
                string name, string family,
                Box[] addBoxes, Box[] subBoxes,
                int expectedParts, int expectedHollows,
                List<V3> mustIn, List<V3> mustOut,
                DMesh3 cleanMesh,
                double exactVolumeOverride = -1)
            {
                Name = name;
                Family = family;
                _add = addBoxes;
                _sub = subBoxes;
                ExpectedParts = expectedParts;
                ExpectedHollows = expectedHollows;
                MustBeInsidePoints = mustIn;
                MustBeOutsidePoints = mustOut;
                UndamagedMesh = cleanMesh;
                UndamagedRaw = ExtractRaw(cleanMesh);
                Min = UndamagedRaw.Min;
                Max = UndamagedRaw.Max;
                Diag = UndamagedRaw.Diag;
                ExactVolume = exactVolumeOverride > 0 ? exactVolumeOverride : UndamagedRaw.SignedVolume;
            }

            public bool IsInside(V3 p)
            {
                bool inside = false;
                for (int i = 0; i < _add.Length; ++i)
                    if (_add[i].Contains(p)) { inside = true; break; }
                if (!inside) return false;
                for (int i = 0; i < _sub.Length; ++i)
                    if (_sub[i].Contains(p)) return false;
                return true;
            }

            public double SignedDistance(V3 p)
            {
                double d = double.PositiveInfinity;
                for (int i = 0; i < _add.Length; ++i)
                    d = Math.Min(d, _add[i].Sdf(p));
                for (int i = 0; i < _sub.Length; ++i)
                    d = Math.Max(d, -_sub[i].Sdf(p));
                return d;
            }
        }

        /// <summary>Regular N-gon prism pipe with exact polygonal formula matching the mesh to ~1e-12.</summary>
        public sealed class PolygonalPipeSolid : IAnalyticSolid
        {
            public string Name { get; }
            public string Family => "Pipe";
            public double ExactVolume { get; }
            public int ExpectedParts => 1;
            public int ExpectedHollows => 0;
            public V3 Min { get; }
            public V3 Max { get; }
            public double Diag { get; }
            public IReadOnlyList<V3> MustBeInsidePoints { get; }
            public IReadOnlyList<V3> MustBeOutsidePoints { get; }
            public RawMesh UndamagedRaw { get; }
            public DMesh3 UndamagedMesh { get; }

            readonly V3 _origin;
            readonly int _sides;
            readonly double _rOut, _rIn, _z0, _z1, _apothemOut, _apothemIn;
            readonly (double nx, double ny)[] _normals;

            public PolygonalPipeSolid(string name, V3 origin, int sides, double rOut, double rIn, double height, int zSlices = 3)
            {
                Name = name;
                _origin = origin;
                _sides = sides;
                _rOut = rOut;
                _rIn = rIn;
                _z0 = origin.Z;
                _z1 = origin.Z + height;
                double halfAngle = Math.PI / sides;
                _apothemOut = rOut * Math.Cos(halfAngle);
                _apothemIn = rIn * Math.Cos(halfAngle);
                _normals = new (double, double)[sides];
                for (int k = 0; k < sides; ++k)
                {
                    double ang = (k + 0.5) * 2.0 * Math.PI / sides;
                    _normals[k] = (Math.Cos(ang), Math.Sin(ang));
                }

                double polyAreaOut = 0.5 * sides * rOut * rOut * Math.Sin(2.0 * Math.PI / sides);
                double polyAreaIn = 0.5 * sides * rIn * rIn * Math.Sin(2.0 * Math.PI / sides);
                ExactVolume = (polyAreaOut - polyAreaIn) * height;

                UndamagedMesh = BuildPipeMesh(origin, sides, rOut, rIn, height, zSlices);
                UndamagedRaw = ExtractRaw(UndamagedMesh);
                Min = UndamagedRaw.Min;
                Max = UndamagedRaw.Max;
                Diag = UndamagedRaw.Diag;

                double rMid = 0.5 * (_apothemIn + _apothemOut);
                MustBeInsidePoints = new List<V3>
                {
                    new V3(origin.X + rMid, origin.Y, _z0 + 0.5 * height),
                    new V3(origin.X - rMid, origin.Y, _z0 + 0.5 * height),
                    new V3(origin.X, origin.Y + rMid, _z0 + 0.25 * height),
                    new V3(origin.X, origin.Y - rMid, _z0 + 0.75 * height)
                };
                MustBeOutsidePoints = new List<V3>
                {
                    new V3(origin.X, origin.Y, _z0 + 0.5 * height),
                    new V3(origin.X, origin.Y, _z0 + 0.2 * height),
                    new V3(origin.X, origin.Y, _z0 + 0.8 * height)
                };
            }

            double Polygon2dSdf(double x, double y, double apothem)
            {
                double dx = x - _origin.X, dy = y - _origin.Y;
                double maxD = double.NegativeInfinity;
                for (int k = 0; k < _sides; ++k)
                {
                    double d = dx * _normals[k].nx + dy * _normals[k].ny - apothem;
                    if (d > maxD) maxD = d;
                }
                return maxD;
            }

            public bool IsInside(V3 p)
            {
                if (p.Z <= _z0 || p.Z >= _z1) return false;
                return Polygon2dSdf(p.X, p.Y, _apothemOut) < 0 && Polygon2dSdf(p.X, p.Y, _apothemIn) > 0;
            }

            public double SignedDistance(V3 p)
            {
                double dz = Math.Max(_z0 - p.Z, p.Z - _z1);
                double dOut = Polygon2dSdf(p.X, p.Y, _apothemOut);
                double dIn = -Polygon2dSdf(p.X, p.Y, _apothemIn);
                double d2d = Math.Max(dOut, dIn);
                if (d2d > 0 && dz > 0) return Math.Sqrt(d2d * d2d + dz * dz);
                return Math.Max(d2d, dz);
            }

            static DMesh3 BuildPipeMesh(V3 o, int n, double rOut, double rIn, double h, int zSlices)
            {
                var m = new DMesh3();
                int[,] vOut = new int[zSlices + 1, n];
                int[,] vIn = new int[zSlices + 1, n];
                for (int iz = 0; iz <= zSlices; ++iz)
                {
                    double z = o.Z + h * iz / zSlices;
                    for (int k = 0; k < n; ++k)
                    {
                        double a = 2.0 * Math.PI * k / n;
                        double ca = Math.Cos(a), sa = Math.Sin(a);
                        vOut[iz, k] = m.AppendVertex(new Vector3d(o.X + rOut * ca, o.Y + rOut * sa, z));
                        vIn[iz, k] = m.AppendVertex(new Vector3d(o.X + rIn * ca, o.Y + rIn * sa, z));
                    }
                }
                for (int iz = 0; iz < zSlices; ++iz)
                {
                    for (int k = 0; k < n; ++k)
                    {
                        int kn = (k + 1) % n;
                        // Outer wall (outward CCW)
                        m.AppendTriangle(vOut[iz, k], vOut[iz, kn], vOut[iz + 1, kn]);
                        m.AppendTriangle(vOut[iz, k], vOut[iz + 1, kn], vOut[iz + 1, k]);
                        // Inner wall (inward CCW toward bore)
                        m.AppendTriangle(vIn[iz, k], vIn[iz + 1, kn], vIn[iz, kn]);
                        m.AppendTriangle(vIn[iz, k], vIn[iz + 1, k], vIn[iz + 1, kn]);
                    }
                }
                for (int k = 0; k < n; ++k)
                {
                    int kn = (k + 1) % n;
                    // Bottom cap (z0, normal -Z)
                    m.AppendTriangle(vOut[0, k], vIn[0, k], vIn[0, kn]);
                    m.AppendTriangle(vOut[0, k], vIn[0, kn], vOut[0, kn]);
                    // Top cap (z1, normal +Z)
                    m.AppendTriangle(vOut[zSlices, k], vOut[zSlices, kn], vIn[zSlices, kn]);
                    m.AppendTriangle(vOut[zSlices, k], vIn[zSlices, kn], vIn[zSlices, k]);
                }
                return m;
            }
        }

        // =========================================================================
        // Exact Conformal Grid-Cell Mesher for Axis-Aligned Box CSG Solids
        // =========================================================================
        public static DMesh3 BuildBoxCsgMesh(Box[] addBoxes, Box[] subBoxes, int extraSplits = 1)
        {
            var xs = new SortedSet<double>();
            var ys = new SortedSet<double>();
            var zs = new SortedSet<double>();
            foreach (var b in addBoxes.Concat(subBoxes))
            {
                xs.Add(b.X0); xs.Add(b.X1);
                ys.Add(b.Y0); ys.Add(b.Y1);
                zs.Add(b.Z0); zs.Add(b.Z1);
            }
            double[] xArr = SubdivideCoords(xs.ToArray(), extraSplits);
            double[] yArr = SubdivideCoords(ys.ToArray(), extraSplits);
            double[] zArr = SubdivideCoords(zs.ToArray(), extraSplits);

            int nx = xArr.Length - 1, ny = yArr.Length - 1, nz = zArr.Length - 1;
            bool[,,] solid = new bool[nx, ny, nz];
            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                    {
                        var c = new V3(0.5 * (xArr[ix] + xArr[ix + 1]), 0.5 * (yArr[iy] + yArr[iy + 1]), 0.5 * (zArr[iz] + zArr[iz + 1]));
                        bool inside = false;
                        for (int k = 0; k < addBoxes.Length; ++k) if (addBoxes[k].Contains(c)) { inside = true; break; }
                        if (inside)
                            for (int k = 0; k < subBoxes.Length; ++k) if (subBoxes[k].Contains(c)) { inside = false; break; }
                        solid[ix, iy, iz] = inside;
                    }

            var mesh = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int V(int ix, int iy, int iz)
            {
                if (vmap.TryGetValue((ix, iy, iz), out int id)) return id;
                id = mesh.AppendVertex(new Vector3d(xArr[ix], yArr[iy], zArr[iz]));
                vmap[(ix, iy, iz)] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d)
            {
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            }
            bool Occ(int ix, int iy, int iz) =>
                ix >= 0 && ix < nx && iy >= 0 && iy < ny && iz >= 0 && iz < nz && solid[ix, iy, iz];

            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                    {
                        if (!solid[ix, iy, iz]) continue;
                        if (!Occ(ix - 1, iy, iz)) Quad(V(ix, iy, iz), V(ix, iy, iz + 1), V(ix, iy + 1, iz + 1), V(ix, iy + 1, iz));
                        if (!Occ(ix + 1, iy, iz)) Quad(V(ix + 1, iy, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy, iz + 1));
                        if (!Occ(ix, iy - 1, iz)) Quad(V(ix, iy, iz), V(ix + 1, iy, iz), V(ix + 1, iy, iz + 1), V(ix, iy, iz + 1));
                        if (!Occ(ix, iy + 1, iz)) Quad(V(ix, iy + 1, iz), V(ix, iy + 1, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy + 1, iz));
                        if (!Occ(ix, iy, iz - 1)) Quad(V(ix, iy, iz), V(ix, iy + 1, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy, iz));
                        if (!Occ(ix, iy, iz + 1)) Quad(V(ix, iy, iz + 1), V(ix + 1, iy, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix, iy + 1, iz + 1));
                    }
            return mesh;
        }

        static double[] SubdivideCoords(double[] sorted, int extraSplits)
        {
            if (extraSplits <= 1 || sorted.Length < 2) return sorted;
            var list = new List<double> { sorted[0] };
            for (int i = 0; i < sorted.Length - 1; ++i)
            {
                double a = sorted[i], b = sorted[i + 1];
                for (int s = 1; s < extraSplits; ++s)
                    list.Add(a + (b - a) * s / extraSplits);
                list.Add(b);
            }
            return list.ToArray();
        }

        public static DMesh3 BuildCleanBox(Box b, int sub = 2) =>
            BuildBoxCsgMesh(new[] { b }, Array.Empty<Box>(), sub);

        // =========================================================================
        // 5 Analytic Solid Family Builders (Randomized by Seed)
        // =========================================================================
        public static (IAnalyticSolid Solid, DMesh3 Undamaged, List<DMesh3> PartMeshes) MakeSolid(int familyIdx, int seed)
        {
            var rng = new Random(seed);
            double ox = rng.Next(-20, 21) * 0.5;
            double oy = rng.Next(-20, 21) * 0.5;
            double oz = rng.Next(-20, 21) * 0.5;
            double sc = 0.5 + rng.NextDouble() * 4.5; // everyday scales 0.5 .. 5.0

            switch (familyIdx % 5)
            {
                case 0: return MakeBracket(rng, ox, oy, oz, sc, seed);
                case 1: return MakeHousing(rng, ox, oy, oz, sc, seed);
                case 2: return MakePipe(rng, ox, oy, oz, sc, seed);
                case 3: return MakeHollowBody(rng, ox, oy, oz, sc, seed);
                default: return MakeTouchingBodies(rng, ox, oy, oz, sc, seed);
            }
        }

        static (IAnalyticSolid, DMesh3, List<DMesh3>) MakeBracket(Random rng, double ox, double oy, double oz, double sc, int seed)
        {
            double w = (4.0 + rng.NextDouble() * 4.0) * sc;
            double d = (3.0 + rng.NextDouble() * 3.0) * sc;
            double h = (4.0 + rng.NextDouble() * 4.0) * sc;
            double t = (0.7 + rng.NextDouble() * 0.5) * sc;
            bool uShape = (rng.Next(2) == 0);

            var add = new List<Box>
            {
                new Box(ox, oy, oz, ox + w, oy + d, oz + t),           // base plate
                new Box(ox, oy, oz, ox + t, oy + d, oz + h)            // left upright
            };
            if (uShape)
                add.Add(new Box(ox + w - t, oy, oz, ox + w, oy + d, oz + h)); // right upright

            // Optional bolt cutout in base plate
            var sub = new List<Box>();
            double hx0 = ox + 0.45 * w, hx1 = ox + 0.65 * w;
            double hy0 = oy + 0.3 * d, hy1 = oy + 0.7 * d;
            if (hx0 > ox + t + 0.2 * sc && hx1 < ox + w - (uShape ? t + 0.2 * sc : 0.2 * sc))
                sub.Add(new Box(hx0, hy0, oz - 0.1 * sc, hx1, hy1, oz + t + 0.1 * sc));

            DMesh3 mesh = BuildBoxCsgMesh(add.ToArray(), sub.ToArray(), 2);
            var mustIn = new List<V3>
            {
                new V3(ox + 0.5 * t, oy + 0.5 * d, oz + 0.5 * t),
                new V3(ox + 0.5 * t, oy + 0.5 * d, oz + 0.75 * h),
                new V3(ox + w - 0.5 * t, oy + 0.5 * d, oz + 0.5 * t)
            };
            if (uShape) mustIn.Add(new V3(ox + w - 0.5 * t, oy + 0.5 * d, oz + 0.75 * h));
            var mustOut = new List<V3>
            {
                new V3(ox + 0.5 * w, oy + 0.5 * d, oz + 0.65 * h)
            };
            if (sub.Count > 0) mustOut.Add(new V3(0.5 * (hx0 + hx1), 0.5 * (hy0 + hy1), oz + 0.5 * t));

            var solid = new BoxCsgSolid($"Bracket_{seed}", "Bracket", add.ToArray(), sub.ToArray(), 1, 0, mustIn, mustOut, mesh);
            return (solid, mesh, new List<DMesh3> { mesh });
        }

        static (IAnalyticSolid, DMesh3, List<DMesh3>) MakeHousing(Random rng, double ox, double oy, double oz, double sc, int seed)
        {
            double w = (5.0 + rng.NextDouble() * 3.0) * sc;
            double d = (4.0 + rng.NextDouble() * 3.0) * sc;
            double h = (3.5 + rng.NextDouble() * 2.5) * sc;
            double wall = (0.6 + rng.NextDouble() * 0.4) * sc;

            var outer = new Box(ox, oy, oz, ox + w, oy + d, oz + h);
            // Open-top recessed interior cavity
            var recess = new Box(ox + wall, oy + wall, oz + wall, ox + w - wall, oy + d - wall, oz + h + 0.2 * sc);
            var add = new List<Box> { outer };
            // Optional side mounting flange
            if (rng.Next(2) == 0)
                add.Add(new Box(ox - 0.8 * sc, oy + 0.2 * d, oz, ox + w + 0.8 * sc, oy + 0.8 * d, oz + wall));

            var sub = new List<Box> { recess };
            // Optional side port cutout
            if (rng.Next(2) == 0)
                sub.Add(new Box(ox - 0.2 * sc, oy + 0.35 * d, oz + wall + 0.2 * sc, ox + wall + 0.2 * sc, oy + 0.65 * d, oz + h - 0.5 * sc));

            DMesh3 mesh = BuildBoxCsgMesh(add.ToArray(), sub.ToArray(), 2);
            var mustIn = new List<V3>
            {
                new V3(ox + 0.5 * w, oy + 0.5 * d, oz + 0.5 * wall),
                new V3(ox + w - 0.5 * wall, oy + 0.5 * d, oz + 0.5 * h),
                new V3(ox + 0.5 * w, oy + 0.5 * wall, oz + 0.5 * h)
            };
            var mustOut = new List<V3>
            {
                new V3(ox + 0.5 * w, oy + 0.5 * d, oz + 0.5 * (wall + h))
            };
            var solid = new BoxCsgSolid($"Housing_{seed}", "Housing", add.ToArray(), sub.ToArray(), 1, 0, mustIn, mustOut, mesh);
            return (solid, mesh, new List<DMesh3> { mesh });
        }

        static (IAnalyticSolid, DMesh3, List<DMesh3>) MakePipe(Random rng, double ox, double oy, double oz, double sc, int seed)
        {
            int sides = 10 + rng.Next(9); // 10..18 sides
            double rOut = (1.5 + rng.NextDouble() * 1.5) * sc;
            double rIn = rOut * (0.45 + rng.NextDouble() * 0.28);
            double h = (3.0 + rng.NextDouble() * 4.0) * sc;
            var pipe = new PolygonalPipeSolid($"Pipe_{seed}", new V3(ox, oy, oz), sides, rOut, rIn, h, 3);
            return (pipe, pipe.UndamagedMesh, new List<DMesh3> { pipe.UndamagedMesh });
        }

        static (IAnalyticSolid, DMesh3, List<DMesh3>) MakeHollowBody(Random rng, double ox, double oy, double oz, double sc, int seed)
        {
            double w = (5.0 + rng.NextDouble() * 3.0) * sc;
            double d = (4.5 + rng.NextDouble() * 2.5) * sc;
            double h = (4.5 + rng.NextDouble() * 2.5) * sc;
            double wall = (0.7 + rng.NextDouble() * 0.5) * sc;
            bool twoHollows = (rng.Next(3) == 0);

            var outer = new Box(ox, oy, oz, ox + w, oy + d, oz + h);
            var sub = new List<Box>();
            var mustOut = new List<V3>();
            if (!twoHollows)
            {
                var cav = new Box(ox + wall, oy + wall, oz + wall, ox + w - wall, oy + d - wall, oz + h - wall);
                sub.Add(cav);
                mustOut.Add(cav.Center);
            }
            else
            {
                double midX = ox + 0.5 * w;
                double sep = 0.4 * wall;
                var c1 = new Box(ox + wall, oy + wall, oz + wall, midX - sep, oy + d - wall, oz + h - wall);
                var c2 = new Box(midX + sep, oy + wall, oz + wall, ox + w - wall, oy + d - wall, oz + h - wall);
                sub.Add(c1); sub.Add(c2);
                mustOut.Add(c1.Center); mustOut.Add(c2.Center);
            }
            DMesh3 mesh = BuildBoxCsgMesh(new[] { outer }, sub.ToArray(), 2);
            var mustIn = new List<V3>
            {
                new V3(ox + 0.5 * wall, oy + 0.5 * d, oz + 0.5 * h),
                new V3(ox + w - 0.5 * wall, oy + 0.5 * d, oz + 0.5 * h),
                new V3(ox + 0.5 * w, oy + 0.5 * d, oz + 0.5 * wall),
                new V3(ox + 0.5 * w, oy + 0.5 * d, oz + h - 0.5 * wall)
            };
            var solid = new BoxCsgSolid($"Hollow_{seed}", "Hollow", new[] { outer }, sub.ToArray(), 1, sub.Count, mustIn, mustOut, mesh);
            return (solid, mesh, new List<DMesh3> { mesh });
        }

        static (IAnalyticSolid, DMesh3, List<DMesh3>) MakeTouchingBodies(Random rng, double ox, double oy, double oz, double sc, int seed)
        {
            int variant = rng.Next(4);
            double s1 = (2.0 + rng.NextDouble() * 1.5) * sc;
            double s2 = (1.2 + rng.NextDouble() * 1.3) * sc;
            var boxes = new List<Box>();
            var mustIn = new List<V3>();
            var mustOut = new List<V3>();
            int expParts;

            if (variant == 0)
            {
                // Two disjoint bodies separated by a clear narrow gap
                double gap = (0.15 + rng.NextDouble() * 0.35) * sc;
                var b1 = new Box(ox, oy, oz, ox + s1, oy + s1, oz + s1);
                var b2 = new Box(ox + s1 + gap, oy, oz, ox + s1 + gap + s2, oy + s2, oz + s2);
                boxes.Add(b1); boxes.Add(b2);
                mustIn.Add(b1.Center); mustIn.Add(b2.Center);
                mustOut.Add(new V3(ox + s1 + 0.5 * gap, oy + 0.5 * s2, oz + 0.5 * s2));
                expParts = 2;
            }
            else if (variant == 1)
            {
                // Two boxes touching along an edge (separate components in manifold repair, 2 shells)
                var b1 = new Box(ox, oy, oz, ox + s1, oy + s1, oz + s1);
                var b2 = new Box(ox + s1, oy + s1, oz, ox + s1 + s2, oy + s1 + s2, oz + s2);
                boxes.Add(b1); boxes.Add(b2);
                mustIn.Add(b1.Center); mustIn.Add(b2.Center);
                mustOut.Add(new V3(ox + s1 + 0.5 * s2, oy + 0.5 * s1, oz + 0.5 * s2));
                mustOut.Add(new V3(ox + 0.5 * s1, oy + s1 + 0.5 * s2, oz + 0.5 * s2));
                expParts = 2;
            }
            else if (variant == 2)
            {
                // Three separate bodies including a smaller satellite (~10% volume)
                double s3 = 0.6 * sc;
                double gap = 0.4 * sc;
                var b1 = new Box(ox, oy, oz, ox + s1, oy + s1, oz + s1);
                var b2 = new Box(ox + s1 + gap, oy, oz, ox + s1 + gap + s2, oy + s2, oz + s2);
                var b3 = new Box(ox, oy + s1 + gap, oz, ox + s3, oy + s1 + gap + s3, oz + s3);
                boxes.Add(b1); boxes.Add(b2); boxes.Add(b3);
                mustIn.Add(b1.Center); mustIn.Add(b2.Center); mustIn.Add(b3.Center);
                mustOut.Add(new V3(ox + s1 + 0.5 * gap, oy + 0.5 * s2, oz + 0.5 * s2));
                mustOut.Add(new V3(ox + 0.5 * s3, oy + s1 + 0.5 * gap, oz + 0.5 * s3));
                expParts = 3;
            }
            else
            {
                // Two boxes touching flush along a shared face (true union solid = 1 part, volume = sum)
                var b1 = new Box(ox, oy, oz, ox + s1, oy + s1, oz + s1);
                var b2 = new Box(ox + s1, oy, oz, ox + s1 + s2, oy + s2, oz + s2);
                boxes.Add(b1); boxes.Add(b2);
                mustIn.Add(b1.Center); mustIn.Add(b2.Center);
                mustOut.Add(new V3(ox + s1 + 0.5 * s2, oy + s2 + 0.4 * sc, oz + 0.5 * s2));
                expParts = 1;
            }

            var partMeshes = new List<DMesh3>();
            foreach (var b in boxes) partMeshes.Add(BuildCleanBox(b, 2));

            DMesh3 combined;
            if (expParts == 1)
                combined = BuildBoxCsgMesh(boxes.ToArray(), Array.Empty<Box>(), 2);
            else
            {
                combined = new DMesh3();
                foreach (var pm in partMeshes) MeshEditor.Append(combined, pm);
            }
            double totalVol = boxes.Sum(b => b.Volume);
            var solid = new BoxCsgSolid($"Touching_v{variant}_{seed}", "Touching", boxes.ToArray(), Array.Empty<Box>(), expParts, 0, mustIn, mustOut, combined, totalVol);
            return (solid, combined, partMeshes);
        }

        // =========================================================================
        // 8 Real-File Damage Operators (Plus Realistic Combinations)
        // =========================================================================
        public enum DamageKind
        {
            MissingTriangles = 0,
            DoubledTriangles = 1,
            TurnedTriangles = 2,
            SplitVertices = 3,
            SmallGaps = 4,
            OverlappingShells = 5,
            InnerWalls = 6,
            OnePartInsideOut = 7,
            ComboSoupTurnedMissing = 8,
            ComboOverlapInnerWall = 9
        }

        public static (IAnalyticSolid Solid, DMesh3 Damaged, string DamageDesc) GenerateDamagedCase(int caseIndex, int baseSeed)
        {
            int seed = baseSeed + caseIndex * 1009;
            var rng = new Random(seed);
            int family = caseIndex % 5;
            DamageKind dmg = (DamageKind)((caseIndex / 5) % 10);

            // For OverlappingShells and InnerWalls, build a ground-truth union of two overlapping/abutting boxes
            // when the base solid is single-part, so the undamaged formula matches the exact union!
            if (dmg == DamageKind.OverlappingShells || dmg == DamageKind.ComboOverlapInnerWall)
            {
                return MakeOverlappingShellsCase(rng, seed, dmg == DamageKind.ComboOverlapInnerWall);
            }

            var (solid, clean, parts) = MakeSolid(family, seed);

            switch (dmg)
            {
                case DamageKind.MissingTriangles:
                    return (solid, ApplyMissingTriangles(clean, rng, 1 + rng.Next(4)), "MissingTriangles");

                case DamageKind.DoubledTriangles:
                    return (solid, ApplyDoubledTriangles(clean, rng, 0.15 + rng.NextDouble() * 0.2, reverseHalf: true), "DoubledTriangles");

                case DamageKind.TurnedTriangles:
                    return (solid, ApplyTurnedTriangles(clean, rng, 0.1 + rng.NextDouble() * 0.25), "TurnedTriangles");

                case DamageKind.SplitVertices:
                    return (solid, ApplySplitVertices(clean, rng, jitterFrac: (rng.Next(2) == 0 ? 0.0 : 1e-5)), "SplitVertices");

                case DamageKind.SmallGaps:
                    return (solid, ApplySmallGap(clean, solid.Diag, rng), "SmallGaps");

                case DamageKind.InnerWalls:
                    return (solid, ApplyInnerWall(clean, solid, rng), "InnerWalls");

                case DamageKind.OnePartInsideOut:
                    return ApplyOnePartInsideOut(solid, clean, parts, rng);

                case DamageKind.ComboSoupTurnedMissing:
                {
                    DMesh3 m = ApplyMissingTriangles(clean, rng, 1 + rng.Next(3));
                    m = ApplyTurnedTriangles(m, rng, 0.15);
                    m = ApplySplitVertices(m, rng, 0.0);
                    return (solid, m, "ComboSoupTurnedMissing");
                }

                default:
                    return (solid, new DMesh3(clean), "None");
            }
        }

        static (IAnalyticSolid, DMesh3, string) MakeOverlappingShellsCase(Random rng, int seed, bool addNoise)
        {
            double ox = rng.Next(-10, 11) * 0.5, oy = rng.Next(-10, 11) * 0.5, oz = rng.Next(-10, 11) * 0.5;
            double sc = 1.0 + rng.NextDouble() * 2.5;
            var b1 = new Box(ox, oy, oz, ox + 3.0 * sc, oy + 2.5 * sc, oz + 2.5 * sc);
            var b2 = new Box(ox + 1.5 * sc, oy + 0.8 * sc, oz + 0.5 * sc, ox + 4.5 * sc, oy + 3.3 * sc, oz + 3.0 * sc);
            DMesh3 exactUnion = BuildBoxCsgMesh(new[] { b1, b2 }, Array.Empty<Box>(), 2);
            var mustIn = new List<V3> { b1.Center, b2.Center, new V3(ox + 2.25 * sc, oy + 1.65 * sc, oz + 1.5 * sc) };
            var mustOut = new List<V3> { new V3(ox + 3.8 * sc, oy + 0.2 * sc, oz + 0.2 * sc), new V3(ox + 0.3 * sc, oy + 3.0 * sc, oz + 2.8 * sc) };
            var solid = new BoxCsgSolid($"Overlap_{seed}", "Overlapping", new[] { b1, b2 }, Array.Empty<Box>(), 1, 0, mustIn, mustOut, exactUnion);

            // Damaged input: the two un-unioned overlapping closed boxes appended directly
            var damaged = new DMesh3();
            MeshEditor.Append(damaged, BuildCleanBox(b1, 2));
            MeshEditor.Append(damaged, BuildCleanBox(b2, 2));
            if (addNoise)
            {
                // Also flip 10% of triangles and leave 1 missing triangle
                damaged = ApplyMissingTriangles(damaged, rng, 1);
                damaged = ApplyTurnedTriangles(damaged, rng, 0.10);
            }
            return (solid, damaged, addNoise ? "ComboOverlapTurnedMissing" : "OverlappingShells");
        }

        public static DMesh3 ApplyMissingTriangles(DMesh3 src, Random rng, int count)
        {
            var m = new DMesh3(src);
            var tids = m.TriangleIndices().ToList();
            if (tids.Count <= count + 4) return m;
            // Pick starting triangle and optionally remove neighbors or random triangles
            bool patch = rng.Next(2) == 0;
            if (patch)
            {
                int start = tids[rng.Next(tids.Count)];
                var toRemove = new HashSet<int> { start };
                var q = new Queue<int>(); q.Enqueue(start);
                while (toRemove.Count < count && q.Count > 0)
                {
                    int cur = q.Dequeue();
                    Index3i nbrs = m.GetTriNeighbourTris(cur);
                    foreach (int nt in new[] { nbrs.a, nbrs.b, nbrs.c })
                        if (nt != DMesh3.InvalidID && toRemove.Count < count && toRemove.Add(nt)) q.Enqueue(nt);
                }
                foreach (int tid in toRemove) if (m.IsTriangle(tid)) m.RemoveTriangle(tid, false, false);
            }
            else
            {
                for (int k = 0; k < count; ++k)
                {
                    int idx = rng.Next(tids.Count);
                    if (m.IsTriangle(tids[idx])) m.RemoveTriangle(tids[idx], false, false);
                    tids.RemoveAt(idx);
                }
            }
            return new DMesh3(m, true);
        }

        public static DMesh3 ApplyDoubledTriangles(DMesh3 src, Random rng, double frac, bool reverseHalf)
        {
            var soup = new DMesh3();
            var tids = src.TriangleIndices().ToList();
            // Keep original mesh topology, then append duplicate triangles as loose copies
            MeshEditor.Append(soup, src);
            int nDup = Math.Max(1, (int)(tids.Count * frac));
            for (int k = 0; k < nDup; ++k)
            {
                int tid = tids[rng.Next(tids.Count)];
                Index3i t = src.GetTriangle(tid);
                int a = soup.AppendVertex(src.GetVertex(t.a));
                int b = soup.AppendVertex(src.GetVertex(t.b));
                int c = soup.AppendVertex(src.GetVertex(t.c));
                bool rev = reverseHalf && (k % 2 == 1);
                soup.AppendTriangle(a, rev ? c : b, rev ? b : c);
            }
            return soup;
        }

        public static DMesh3 ApplyTurnedTriangles(DMesh3 src, Random rng, double frac)
        {
            // Convert to vertex-shared mesh where chosen triangles have reversed winding (stored as soup where needed)
            var m = new DMesh3();
            var tids = src.TriangleIndices().ToList();
            var flipped = new HashSet<int>();
            int nFlip = Math.Max(1, (int)(tids.Count * frac));
            for (int k = 0; k < nFlip; ++k) flipped.Add(tids[rng.Next(tids.Count)]);

            // Add unflipped triangles preserving shared vertices, flipped triangles with own vertices (realistic STL/OBJ mixed orientation)
            var vmap = new Dictionary<int, int>();
            int Map(int v)
            {
                if (!vmap.TryGetValue(v, out int nv)) { nv = m.AppendVertex(src.GetVertex(v)); vmap[v] = nv; }
                return nv;
            }
            foreach (int tid in tids)
            {
                Index3i t = src.GetTriangle(tid);
                if (!flipped.Contains(tid))
                {
                    int res = m.AppendTriangle(Map(t.a), Map(t.b), Map(t.c));
                    if (res < 0)
                    {
                        int a = m.AppendVertex(src.GetVertex(t.a)), b = m.AppendVertex(src.GetVertex(t.b)), c = m.AppendVertex(src.GetVertex(t.c));
                        m.AppendTriangle(a, b, c);
                    }
                }
                else
                {
                    int a = m.AppendVertex(src.GetVertex(t.a)), b = m.AppendVertex(src.GetVertex(t.b)), c = m.AppendVertex(src.GetVertex(t.c));
                    m.AppendTriangle(a, c, b);
                }
            }
            return m;
        }

        public static DMesh3 ApplySplitVertices(DMesh3 src, Random rng, double jitterFrac)
        {
            var raw = ExtractRaw(src);
            double j = jitterFrac * raw.Diag;
            var soup = new DMesh3();
            var tids = src.TriangleIndices().ToList();
            // Shuffle triangle order like real STL exports
            for (int i = tids.Count - 1; i > 0; --i)
            {
                int k = rng.Next(i + 1);
                (tids[i], tids[k]) = (tids[k], tids[i]);
            }
            Vector3d Jitter(Vector3d p) => j == 0 ? p : new Vector3d(
                p.x + (rng.NextDouble() * 2 - 1) * j,
                p.y + (rng.NextDouble() * 2 - 1) * j,
                p.z + (rng.NextDouble() * 2 - 1) * j);
            foreach (int tid in tids)
            {
                Index3i t = src.GetTriangle(tid);
                int a = soup.AppendVertex(Jitter(src.GetVertex(t.a)));
                int b = soup.AppendVertex(Jitter(src.GetVertex(t.b)));
                int c = soup.AppendVertex(Jitter(src.GetVertex(t.c)));
                soup.AppendTriangle(a, b, c);
            }
            return soup;
        }

        public static DMesh3 ApplySmallGap(DMesh3 src, double diag, Random rng)
        {
            // Split triangles along an off-center plane (42% of X span, away from symmetry midpoints)
            // creating a hairline seam gap of 0.01%..0.1% of diagonal (typical CAD stitching gap)
            var raw = ExtractRaw(src);
            double splitX = raw.Min.X + 0.42 * (raw.Max.X - raw.Min.X);
            double gap = (1e-4 + rng.NextDouble() * 9e-4) * diag;
            var left = new DMesh3();
            var right = new DMesh3();
            var mapL = new Dictionary<int, int>();
            var mapR = new Dictionary<int, int>();

            foreach (int tid in src.TriangleIndices())
            {
                Index3i t = src.GetTriangle(tid);
                Vector3d va = src.GetVertex(t.a), vb = src.GetVertex(t.b), vc = src.GetVertex(t.c);
                double cx = (va.x + vb.x + vc.x) / 3.0;
                if (cx < splitX)
                {
                    int a = GetOrAdd(left, mapL, t.a, va - new Vector3d(0.5 * gap, 0, 0));
                    int b = GetOrAdd(left, mapL, t.b, vb - new Vector3d(0.5 * gap, 0, 0));
                    int c = GetOrAdd(left, mapL, t.c, vc - new Vector3d(0.5 * gap, 0, 0));
                    left.AppendTriangle(a, b, c);
                }
                else
                {
                    int a = GetOrAdd(right, mapR, t.a, va + new Vector3d(0.5 * gap, 0, 0));
                    int b = GetOrAdd(right, mapR, t.b, vb + new Vector3d(0.5 * gap, 0, 0));
                    int c = GetOrAdd(right, mapR, t.c, vc + new Vector3d(0.5 * gap, 0, 0));
                    right.AppendTriangle(a, b, c);
                }
            }
            var merged = new DMesh3();
            MeshEditor.Append(merged, left);
            MeshEditor.Append(merged, right);
            return merged;

            static int GetOrAdd(DMesh3 dst, Dictionary<int, int> map, int oldVid, Vector3d pos)
            {
                if (!map.TryGetValue(oldVid, out int nid)) { nid = dst.AppendVertex(pos); map[oldVid] = nid; }
                return nid;
            }
        }

        public static DMesh3 ApplyInnerWall(DMesh3 src, IAnalyticSolid solid, Random rng)
        {
            // Insert an internal septum quad strictly inside the solid near a MustBeInside point
            var m = new DMesh3(src);
            V3 p = solid.MustBeInsidePoints[0];
            double half = Math.Abs(solid.SignedDistance(p)) * 0.7;
            if (half < 1e-4 * solid.Diag) half = 0.05 * solid.Diag;
            int axis = rng.Next(3);
            Vector3d v0, v1, v2, v3;
            if (axis == 0)
            {
                v0 = new Vector3d(p.X, p.Y - half, p.Z - half);
                v1 = new Vector3d(p.X, p.Y + half, p.Z - half);
                v2 = new Vector3d(p.X, p.Y + half, p.Z + half);
                v3 = new Vector3d(p.X, p.Y - half, p.Z + half);
            }
            else if (axis == 1)
            {
                v0 = new Vector3d(p.X - half, p.Y, p.Z - half);
                v1 = new Vector3d(p.X + half, p.Y, p.Z - half);
                v2 = new Vector3d(p.X + half, p.Y, p.Z + half);
                v3 = new Vector3d(p.X - half, p.Y, p.Z + half);
            }
            else
            {
                v0 = new Vector3d(p.X - half, p.Y - half, p.Z);
                v1 = new Vector3d(p.X + half, p.Y - half, p.Z);
                v2 = new Vector3d(p.X + half, p.Y + half, p.Z);
                v3 = new Vector3d(p.X - half, p.Y + half, p.Z);
            }
            int i0 = m.AppendVertex(v0), i1 = m.AppendVertex(v1), i2 = m.AppendVertex(v2), i3 = m.AppendVertex(v3);
            m.AppendTriangle(i0, i1, i2);
            m.AppendTriangle(i0, i2, i3);
            return m;
        }

        static (IAnalyticSolid, DMesh3, string) ApplyOnePartInsideOut(IAnalyticSolid solid, DMesh3 clean, List<DMesh3> parts, Random rng)
        {
            if (parts.Count >= 2)
            {
                var m = new DMesh3();
                int flipIdx = rng.Next(parts.Count);
                for (int i = 0; i < parts.Count; ++i)
                {
                    var pm = new DMesh3(parts[i]);
                    if (i == flipIdx) pm.ReverseOrientation();
                    MeshEditor.Append(m, pm);
                }
                return (solid, m, "OnePartInsideOut_Multi");
            }
            else
            {
                // Single body completely stored inside out (common CAD/STL export defect)
                var m = new DMesh3(clean);
                m.ReverseOrientation();
                return (solid, m, "OnePartInsideOut_Whole");
            }
        }

        /// <summary>
        /// Summarizes loss/caveat marks set on a MeshRobustRepair result after Apply() == true.
        /// Empty string means the result was returned as an UNMARKED clean success.
        /// (ThinComponentsRemoved counts numerically zero-volume &lt;1-ulp slivers and is NOT a shape-loss mark.)
        /// </summary>
        public static string DescribeRobustMarks(MeshRobustRepair r)
        {
            var marks = new List<string>();
            if (r.ResultLosses != MeshRobustRepair.Losses.None) marks.Add($"Losses={r.ResultLosses}");
            if (!string.IsNullOrEmpty(r.InputWrapReason)) marks.Add($"InputWrapReason={r.InputWrapReason}");
            if (r.BodiesLost > 0) marks.Add($"BodiesLost={r.BodiesLost}");
            if (r.HollowSpacesFilled > 0) marks.Add($"HollowSpacesFilled={r.HollowSpacesFilled}");
            if (r.ThinHollowSpacesFilled > 0) marks.Add($"ThinHollowSpacesFilled={r.ThinHollowSpacesFilled}");
            if (r.UnclearShellsFilled > 0) marks.Add($"UnclearShellsFilled={r.UnclearShellsFilled}");
            if (r.ComponentsFlippedByNesting > 0) marks.Add($"ComponentsFlippedByNesting={r.ComponentsFlippedByNesting}");
            if (r.AcceptedAsGiven) marks.Add("AcceptedAsGiven");
            if (r.ExactKeptOnLoss) marks.Add("ExactKeptOnLoss");
            if (r.TopologyChanged) marks.Add("TopologyChanged");
            if (r.LooseTrianglesLeftOut > 0) marks.Add($"LooseTrianglesLeftOut={r.LooseTrianglesLeftOut}");
            return string.Join(", ", marks);
        }
    }
}

using System;
using System.Collections.Generic;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG6.T4
{
    /// <summary>
    /// Deterministic seeded generator of hard meshes, distances, and option pairs for Bug Hunt Wave T4
    /// (MeshOffset and MeshMiteredOffset). Covers 1-4 parts, thin walls, sharp blades, needle triangles,
    /// flat corners, hollows, narrow gaps close to 2 * |d|, open meshes &amp; unwelded soups, doubled-side
    /// meshes, odd-angle rotations, UTM x = 500000 translations, and distances from 0.1% to 20% of size.
    /// </summary>
    public static class T4RandomGenerator
    {
        public enum ShapeFamily
        {
            MultiBoxNearGap = 0,
            ThinWallSolid = 1,
            SharpBladeWedge = 2,
            NeedleTriangleSolid = 3,
            FlatCornersAndNearCoplanar = 4,
            HollowShellAndCavity = 5,
            NonConvexStepAndGroove = 6,
            TouchingAndKissingMultiPart = 7,
            OpenSheetAndCreasedShell = 8,
            DoubledSideSolid = 9,
            ExtremeAspectAndMicroDetail = 10,
            TwistedAndTaperedPrism = 11
        }

        public sealed class GeneratedCase
        {
            public int Seed;
            public ShapeFamily Family;
            public DMesh3 InputMesh;
            /// <summary>
            /// Single-sided reference solid for DoubledSideSolid cases (otherwise same as InputMesh).
            /// </summary>
            public DMesh3 ReferenceMesh;
            public bool IsOpen;
            public bool IsDoubledSide;
            public bool HasOddRotation;
            public bool AtUtmX500k;
            public int PartCount;
            public double ApproxSize;
            public double SignedDistance;
            public double RelDistance;
            public string Description;
        }

        static double NextRange(Random rng, double lo, double hi) => lo + (hi - lo) * rng.NextDouble();

        static double NextLogRange(Random rng, double lo, double hi)
        {
            double u = rng.NextDouble();
            return lo * Math.Pow(hi / lo, u);
        }

        static DMesh3 MakeBox(Vector3d lo, Vector3d hi)
        {
            var g = new TrivialBox3Generator {
                Box = new Box3d(0.5 * (lo + hi), 0.5 * (hi - lo)),
                NoSharedVertices = false
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakePrism(Vector2d[] poly, double z0, double z1, int[,] capTris)
        {
            var m = new DMesh3(false, false, false, false);
            int n = poly.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            for (int i = 0; i < capTris.GetLength(0); ++i) {
                m.AppendTriangle(top[capTris[i, 0]], top[capTris[i, 1]], top[capTris[i, 2]]);
                m.AppendTriangle(bot[capTris[i, 0]], bot[capTris[i, 2]], bot[capTris[i, 1]]);
            }
            return m;
        }

        /// <summary>Closed box whose faces are subdivided into high-aspect-ratio needle triangles.</summary>
        static DMesh3 MakeNeedleBox(double sx, double sy, double sz, int strips, Random rng)
        {
            var m = new DMesh3(false, false, false, false);
            // Build a grid on all 6 faces with strongly non-uniform spacing on X so aspect ratio hits 50..350
            // while keeping area cleanly above 1e-10 * diag^2.
            double[] xs = new double[strips + 1];
            xs[0] = 0.0;
            xs[strips] = sx;
            for (int i = 1; i < strips; ++i) {
                double t = (double)i / strips;
                // Cluster tightly near x = 0 to produce needle triangles
                xs[i] = sx * Math.Pow(t, 2.4);
            }
            int ny = 2, nz = 2;
            double[] ys = { 0.0, sy * NextRange(rng, 0.015, 0.04), sy };
            double[] zs = { 0.0, sz * NextRange(rng, 0.015, 0.04), sz };

            var vid = new Dictionary<long, int>();
            Func<int, int, int, int> V = (ix, iy, iz) => {
                long k = ((long)ix << 32) | ((long)iy << 16) | (uint)iz;
                if (!vid.TryGetValue(k, out int id)) {
                    id = m.AppendVertex(new Vector3d(xs[ix], ys[iy], zs[iz]));
                    vid[k] = id;
                }
                return id;
            };
            Action<int, int, int, int> Quad = (a, b, c, d) => {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            };

            // -Z and +Z faces
            for (int ix = 0; ix < strips; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    Quad(V(ix, iy, 0), V(ix, iy + 1, 0), V(ix + 1, iy + 1, 0), V(ix + 1, iy, 0));
                    Quad(V(ix, iy, nz), V(ix + 1, iy, nz), V(ix + 1, iy + 1, nz), V(ix, iy + 1, nz));
                }
            }
            // -Y and +Y faces
            for (int ix = 0; ix < strips; ++ix) {
                for (int iz = 0; iz < nz; ++iz) {
                    Quad(V(ix, 0, iz), V(ix + 1, 0, iz), V(ix + 1, 0, iz + 1), V(ix, 0, iz + 1));
                    Quad(V(ix, ny, iz), V(ix, ny, iz + 1), V(ix + 1, ny, iz + 1), V(ix + 1, ny, iz));
                }
            }
            // -X and +X faces
            for (int iy = 0; iy < ny; ++iy) {
                for (int iz = 0; iz < nz; ++iz) {
                    Quad(V(0, iy, iz), V(0, iy, iz + 1), V(0, iy + 1, iz + 1), V(0, iy + 1, iz));
                    Quad(V(strips, iy, iz), V(strips, iy + 1, iz), V(strips, iy + 1, iz + 1), V(strips, iy, iz + 1));
                }
            }
            return m;
        }

        /// <summary>Closed prism with near-180-degree flat corners, slight tilts, and collinear split vertices.</summary>
        static DMesh3 MakeFlatCornerPrism(double size, double height, Random rng)
        {
            int variant = rng.Next(3);
            var pts = new List<Vector2d>();
            if (variant == 0) {
                // Nearly flat diamond-hex with dihedral ~177-179.6 deg on sides
                double bulge = size * NextRange(rng, 0.004, 0.035);
                pts.Add(new Vector2d(0, 0));
                pts.Add(new Vector2d(0.5 * size, -bulge));
                pts.Add(new Vector2d(size, 0));
                pts.Add(new Vector2d(size + bulge, 0.5 * size));
                pts.Add(new Vector2d(size, size));
                pts.Add(new Vector2d(0.5 * size, size + bulge));
                pts.Add(new Vector2d(0, size));
                pts.Add(new Vector2d(-bulge, 0.5 * size));
            } else if (variant == 1) {
                // Mixed slightly-convex and slightly-reflex flat vertices (~178 deg and ~182 deg)
                double b1 = size * NextRange(rng, 0.005, 0.025);
                double b2 = size * NextRange(rng, 0.005, 0.025);
                pts.Add(new Vector2d(0, 0));
                pts.Add(new Vector2d(0.5 * size, b1)); // reflex ~182 deg
                pts.Add(new Vector2d(size, 0));
                pts.Add(new Vector2d(size + b2, 0.5 * size)); // convex ~178 deg
                pts.Add(new Vector2d(size, size));
                pts.Add(new Vector2d(0.5 * size, size - b1)); // reflex ~182 deg
                pts.Add(new Vector2d(0, size));
                pts.Add(new Vector2d(-b2, 0.5 * size)); // convex ~178 deg
            } else {
                // 10-gon nearly circular / flat corners + exact collinear midpoint on one side
                int n = 8;
                double r = 0.5 * size;
                for (int i = 0; i < n; ++i) {
                    double ang = 2.0 * Math.PI * i / n;
                    double rad = r * (1.0 + NextRange(rng, -0.02, 0.02));
                    pts.Add(new Vector2d(r + rad * Math.Cos(ang), r + rad * Math.Sin(ang)));
                    if (i == 0) {
                        // Insert exact collinear midpoint between vertex 0 and vertex 1 later
                    }
                }
                Vector2d mid = 0.5 * (pts[0] + pts[1]);
                pts.Insert(1, mid);
            }

            // Star-triangulate from interior centroid (safe because all variants are star-shaped around (0.5*size, 0.5*size))
            var m = new DMesh3(false, false, false, false);
            int nPts = pts.Count;
            int[] bot = new int[nPts], top = new int[nPts];
            double zTilt = variant == 1 ? height * NextRange(rng, 0.005, 0.02) : 0.0;
            for (int i = 0; i < nPts; ++i) {
                double zOff = (i % 2 == 0) ? 0.0 : zTilt;
                bot[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 0.0));
                top[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, height + zOff));
            }
            int botC = m.AppendVertex(new Vector3d(0.5 * size, 0.5 * size, 0.0));
            int topC = m.AppendVertex(new Vector3d(0.5 * size, 0.5 * size, height));
            for (int i = 0; i < nPts; ++i) {
                int j = (i + 1) % nPts;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
                m.AppendTriangle(topC, top[i], top[j]);
                m.AppendTriangle(botC, bot[j], bot[i]);
            }
            return m;
        }

        static DMesh3 MakeAcuteBlade(double halfAngleDeg, double length, double height)
        {
            double halfW = length * Math.Tan(halfAngleDeg * Math.PI / 180.0);
            var poly = new[] { new Vector2d(0, 0), new Vector2d(length, -halfW), new Vector2d(length, halfW) };
            int[,] caps = { { 0, 1, 2 } };
            return MakePrism(poly, 0.0, height, caps);
        }

        static DMesh3 MakeUChannel(double width, double depth, double height, double slotWidth, double slotDepth)
        {
            double side = 0.5 * (width - slotWidth);
            var poly = new[] {
                new Vector2d(0, 0),
                new Vector2d(width, 0),
                new Vector2d(width, depth),
                new Vector2d(width - side, depth),
                new Vector2d(width - side, depth - slotDepth),
                new Vector2d(side, depth - slotDepth),
                new Vector2d(side, depth),
                new Vector2d(0, depth)
            };
            int[,] caps = {
                { 0, 1, 4 }, { 0, 4, 5 },
                { 1, 2, 3 }, { 1, 3, 4 },
                { 0, 5, 6 }, { 0, 6, 7 }
            };
            return MakePrism(poly, 0.0, height, caps);
        }

        static DMesh3 MakeHollowBox(Vector3d outerLo, Vector3d outerHi, Vector3d innerLo, Vector3d innerHi)
        {
            DMesh3 outer = MakeBox(outerLo, outerHi);
            DMesh3 inner = MakeBox(innerLo, innerHi);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 MakeTaperedTwistedFrustum(double baseSize, double topScale, double height, double twistRad)
        {
            var m = new DMesh3(false, false, false, false);
            double hb = 0.5 * baseSize;
            double ht = hb * topScale;
            var bot = new int[4];
            var top = new int[4];
            Vector2d[] sq = { new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(-1, 1) };
            double c = Math.Cos(twistRad), s = Math.Sin(twistRad);
            for (int i = 0; i < 4; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(hb * sq[i].x, hb * sq[i].y, 0.0));
                double tx = ht * (c * sq[i].x - s * sq[i].y);
                double ty = ht * (s * sq[i].x + c * sq[i].y);
                top[i] = m.AppendVertex(new Vector3d(tx, ty, height));
            }
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            m.AppendTriangle(top[0], top[1], top[2]);
            m.AppendTriangle(top[0], top[2], top[3]);
            m.AppendTriangle(bot[0], bot[2], bot[1]);
            m.AppendTriangle(bot[0], bot[3], bot[2]);
            return m;
        }

        static DMesh3 MakeOpenSheet(double sx, double sy, int nx, int ny, double waveAmp)
        {
            var m = new DMesh3(false, false, false, false);
            var v = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                for (int iy = 0; iy <= ny; ++iy) {
                    double x = sx * ix / nx;
                    double y = sy * iy / ny;
                    double u = 2.0 * ix / nx - 1.0;
                    double w = 2.0 * iy / ny - 1.0;
                    double z = waveAmp * u * w; // hyperbolic paraboloid saddle when waveAmp != 0
                    v[ix, iy] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(v[ix, iy], v[ix + 1, iy], v[ix + 1, iy + 1]);
                    m.AppendTriangle(v[ix, iy], v[ix + 1, iy + 1], v[ix, iy + 1]);
                }
            }
            return m;
        }

        static DMesh3 MakeBentOpenSheet(double len1, double len2, double width, double angleDeg)
        {
            double rad = angleDeg * Math.PI / 180.0;
            var m = new DMesh3(false, false, false, false);
            int a0 = m.AppendVertex(new Vector3d(len1, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(len1, width, 0));
            int b0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(0, width, 0));
            int c0 = m.AppendVertex(new Vector3d(len2 * Math.Cos(rad), 0, len2 * Math.Sin(rad)));
            int c1 = m.AppendVertex(new Vector3d(len2 * Math.Cos(rad), width, len2 * Math.Sin(rad)));
            m.AppendTriangle(b0, a0, a1);
            m.AppendTriangle(b0, a1, b1);
            m.AppendTriangle(b0, b1, c1);
            m.AppendTriangle(b0, c1, c0);
            return m;
        }

        static DMesh3 MakeOpenBox(double sx, double sy, double sz, bool removeTwoFaces)
        {
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(sx, sy, sz));
            var toRemove = new List<int>();
            foreach (int tid in box.TriangleIndices()) {
                Vector3d n = box.GetTriNormal(tid);
                if (n.z > 0.9 || (removeTwoFaces && n.x > 0.9))
                    toRemove.Add(tid);
            }
            foreach (int tid in toRemove)
                box.RemoveTriangle(tid, true, false);
            return new DMesh3(box, true);
        }

        static DMesh3 ToUnweldedSoup(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            foreach (int tid in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(tid);
                int a = m.AppendVertex(src.GetVertex(tv.a));
                int b = m.AppendVertex(src.GetVertex(tv.b));
                int c = m.AppendVertex(src.GetVertex(tv.c));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        static DMesh3 AddReversedCopy(DMesh3 src)
        {
            var m = new DMesh3(src);
            var rev = new DMesh3(src);
            rev.ReverseOrientation();
            MeshEditor.Append(m, rev);
            return m;
        }

        static void ApplyTransform(DMesh3 mesh, Quaterniond rot, Vector3d shift)
        {
            if (mesh == null) return;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                mesh.SetVertex(vid, rot * p + shift);
            }
        }

        public static GeneratedCase Generate(
            int seed,
            bool allowOpen,
            bool allowDoubledSide,
            bool forceClosedOnly = false,
            double minRelDist = 0.001,
            double maxRelDist = 0.20)
        {
            var rng = new Random(seed);
            // Pick shape family evenly across seeds
            var families = new List<ShapeFamily> {
                ShapeFamily.MultiBoxNearGap,
                ShapeFamily.ThinWallSolid,
                ShapeFamily.SharpBladeWedge,
                ShapeFamily.NeedleTriangleSolid,
                ShapeFamily.FlatCornersAndNearCoplanar,
                ShapeFamily.HollowShellAndCavity,
                ShapeFamily.NonConvexStepAndGroove,
                ShapeFamily.TouchingAndKissingMultiPart,
                ShapeFamily.ExtremeAspectAndMicroDetail,
                ShapeFamily.TwistedAndTaperedPrism
            };
            if (allowOpen && !forceClosedOnly) {
                families.Add(ShapeFamily.OpenSheetAndCreasedShell);
                families.Add(ShapeFamily.OpenSheetAndCreasedShell); // extra weight for DoubleSided open sheets!
            }
            if (allowDoubledSide && !forceClosedOnly)
                families.Add(ShapeFamily.DoubledSideSolid);

            ShapeFamily fam = families[rng.Next(families.Count)];

            // Base size S (mostly [1, 10], occasional small 0.05 or large 50)
            double size;
            int scaleBucket = rng.Next(10);
            if (scaleBucket == 0) size = NextRange(rng, 0.05, 0.2);
            else if (scaleBucket == 1) size = NextRange(rng, 20.0, 60.0);
            else size = NextRange(rng, 1.5, 8.0);

            // Distance from 0.1% to 20% of size (log-uniform so tiny/small/medium/large all hit!)
            double relDist = NextLogRange(rng, minRelDist, maxRelDist);
            double d = relDist * size;
            bool inward = rng.Next(2) == 0;
            double signedDist = inward ? -d : +d;

            DMesh3 mesh = null;
            DMesh3 refMesh = null;
            bool isOpen = false;
            bool isDoubled = false;
            int parts = 1;
            string detail = "";

            switch (fam) {
                case ShapeFamily.MultiBoxNearGap: {
                    parts = rng.Next(2, 5); // 2 to 4 parts
                    double[] gapFactors = { 0.85, 0.99, 1.00, 1.01, 1.05, 1.15, 1.50 };
                    double gf = gapFactors[rng.Next(gapFactors.Length)];
                    double gap = gf * 2.0 * d;
                    mesh = new DMesh3(false, false, false, false);
                    double cursorX = 0.0;
                    for (int p = 0; p < parts; ++p) {
                        double bx = size * NextRange(rng, 0.25, 0.65);
                        double by = size * NextRange(rng, 0.3, 0.9);
                        double bz = size * NextRange(rng, 0.3, 0.9);
                        double oy = p == 0 ? 0.0 : size * NextRange(rng, -0.15, 0.15);
                        double oz = p == 0 ? 0.0 : size * NextRange(rng, -0.15, 0.15);
                        DMesh3 b = MakeBox(new Vector3d(cursorX, oy, oz), new Vector3d(cursorX + bx, oy + by, oz + bz));
                        MeshEditor.Append(mesh, b);
                        cursorX += bx + gap;
                    }
                    detail = $"parts={parts},gapFactor={gf:F2}";
                    break;
                }
                case ShapeFamily.ThinWallSolid: {
                    double[] thickFactors = { 0.45, 0.85, 1.00, 1.08, 1.35, 2.20 };
                    double tf = thickFactors[rng.Next(thickFactors.Length)];
                    double thick = Math.Max(0.004 * size, Math.Min(0.4 * size, tf * 2.0 * d));
                    mesh = MakeBox(Vector3d.Zero, new Vector3d(size, size * NextRange(rng, 0.6, 1.0), thick));
                    if (rng.Next(2) == 0) {
                        // Add a thicker sibling box so inward leaves at least one part while wall vanishes or stays razor-thin
                        double gap = NextRange(rng, 0.2, 0.6) * size;
                        MeshEditor.Append(mesh, MakeBox(new Vector3d(size + gap, 0, 0), new Vector3d(1.7 * size + gap, 0.7 * size, 0.7 * size)));
                        parts = 2;
                    }
                    detail = $"thick={thick / size:F4}*S,tf={tf:F2},parts={parts}";
                    break;
                }
                case ShapeFamily.SharpBladeWedge: {
                    double halfAng = NextRange(rng, 3.0, 14.0); // 6° to 28° full angle!
                    double len = size;
                    double h = size * NextRange(rng, 0.35, 0.9);
                    mesh = MakeAcuteBlade(halfAng, len, h);
                    if (rng.Next(3) == 0) {
                        // Second opposing blade with narrow gap near 2*d
                        DMesh3 b2 = MakeAcuteBlade(halfAng, len, h);
                        double gap = NextRange(rng, 0.9, 1.25) * 2.0 * d;
                        ApplyTransform(b2, Quaterniond.AxisAngleD(Vector3d.AxisZ, 180.0), new Vector3d(-gap, 0, 0));
                        MeshEditor.Append(mesh, b2);
                        parts = 2;
                    }
                    detail = $"angle={2 * halfAng:F1}deg,parts={parts}";
                    break;
                }
                case ShapeFamily.NeedleTriangleSolid: {
                    int strips = rng.Next(8, 18);
                    mesh = MakeNeedleBox(size, size * NextRange(rng, 0.5, 1.0), size * NextRange(rng, 0.4, 0.9), strips, rng);
                    detail = $"needleStrips={strips}";
                    break;
                }
                case ShapeFamily.FlatCornersAndNearCoplanar: {
                    mesh = MakeFlatCornerPrism(size, size * NextRange(rng, 0.4, 0.9), rng);
                    detail = "flatCorners";
                    break;
                }
                case ShapeFamily.HollowShellAndCavity: {
                    double[] wallFactors = { 0.85, 1.05, 1.35, 2.2 };
                    double wf = wallFactors[rng.Next(wallFactors.Length)];
                    double wall = Math.Max(0.04 * size, Math.Min(0.32 * size, wf * 2.0 * d));
                    // Also sometimes make cavity diameter close to 2*d (closes when grown!)
                    bool tinyCavity = rng.Next(2) == 0;
                    Vector3d inLo, inHi;
                    if (tinyCavity) {
                        double cav = Math.Max(0.06 * size, Math.Min(0.45 * size, NextRange(rng, 0.85, 1.35) * 2.0 * d));
                        double c0 = 0.5 * (size - cav);
                        inLo = new Vector3d(c0, c0, c0);
                        inHi = new Vector3d(c0 + cav, c0 + cav, c0 + cav);
                        detail = $"hollowTinyCav={cav / size:F3}*S";
                    } else {
                        double off = rng.Next(2) == 0 ? 0.0 : 0.25 * wall;
                        inLo = new Vector3d(wall + off, wall, wall);
                        inHi = new Vector3d(size - wall + off * 0.5, size - wall, size - wall);
                        if (inHi.x - inLo.x < 0.05 * size) { inLo = new Vector3d(0.25 * size, 0.25 * size, 0.25 * size); inHi = new Vector3d(0.75 * size, 0.75 * size, 0.75 * size); }
                        detail = $"hollowWall={wall / size:F3}*S";
                    }
                    mesh = MakeHollowBox(Vector3d.Zero, new Vector3d(size, size, size), inLo, inHi);
                    parts = 2; // outer + cavity shell
                    break;
                }
                case ShapeFamily.NonConvexStepAndGroove: {
                    double[] slotFactors = { 0.85, 0.99, 1.01, 1.15, 1.6 };
                    double sf = slotFactors[rng.Next(slotFactors.Length)];
                    double slotW = Math.Max(0.04 * size, Math.Min(0.5 * size, sf * 2.0 * d));
                    double slotD = size * NextRange(rng, 0.35, 0.65);
                    mesh = MakeUChannel(size, size, size * NextRange(rng, 0.4, 0.9), slotW, slotD);
                    detail = $"UChannelSlot={slotW / size:F3}*S,sf={sf:F2}";
                    break;
                }
                case ShapeFamily.TouchingAndKissingMultiPart: {
                    int kind = rng.Next(3);
                    double s1 = 0.5 * size;
                    mesh = MakeBox(Vector3d.Zero, new Vector3d(s1, s1, s1));
                    if (kind == 0) {
                        // Touching along a shared face (valid winding 0/1 contact)
                        MeshEditor.Append(mesh, MakeBox(new Vector3d(s1, 0, 0), new Vector3d(2 * s1, s1, s1)));
                        parts = 2; detail = "touchFace";
                    } else if (kind == 1) {
                        // Kissing along a single shared edge
                        MeshEditor.Append(mesh, MakeBox(new Vector3d(s1, s1, 0), new Vector3d(2 * s1, 2 * s1, s1)));
                        parts = 2; detail = "kissEdge";
                    } else {
                        // Kissing at a single corner + 3rd separate box
                        MeshEditor.Append(mesh, MakeBox(new Vector3d(s1, s1, s1), new Vector3d(2 * s1, 2 * s1, 2 * s1)));
                        MeshEditor.Append(mesh, MakeBox(new Vector3d(-0.8 * s1, 0, 0), new Vector3d(-0.2 * s1, 0.6 * s1, 0.6 * s1)));
                        parts = 3; detail = "kissVert+3rd";
                    }
                    break;
                }
                case ShapeFamily.OpenSheetAndCreasedShell: {
                    isOpen = true;
                    int kind = rng.Next(5);
                    if (kind == 0) {
                        mesh = MakeOpenSheet(size, size * NextRange(rng, 0.5, 1.0), rng.Next(1, 5), rng.Next(1, 5), 0.0);
                        detail = "openFlatSheet";
                    } else if (kind == 1) {
                        double ang = rng.Next(2) == 0 ? NextRange(rng, 12.0, 40.0) : NextRange(rng, 85.0, 150.0);
                        mesh = MakeBentOpenSheet(size, size * NextRange(rng, 0.5, 1.0), size * NextRange(rng, 0.4, 0.9), ang);
                        detail = $"openBent={ang:F1}deg";
                    } else if (kind == 2) {
                        mesh = MakeOpenBox(size, size * NextRange(rng, 0.6, 1.0), size * NextRange(rng, 0.4, 0.9), rng.Next(2) == 0);
                        detail = "openBox";
                    } else if (kind == 3) {
                        double amp = size * NextRange(rng, 0.05, 0.25);
                        mesh = MakeOpenSheet(size, size, 3, 3, amp);
                        detail = "openSaddleWave";
                    } else {
                        // 2 parallel open sheets separated by narrow gap close to 2*d
                        double gf = NextRange(rng, 0.9, 1.3);
                        double gap = gf * 2.0 * d;
                        mesh = MakeOpenSheet(size, size * 0.7, 2, 2, 0.0);
                        DMesh3 s2 = MakeOpenSheet(size, size * 0.7, 2, 2, 0.0);
                        ApplyTransform(s2, Quaterniond.Identity, new Vector3d(0, 0, gap));
                        MeshEditor.Append(mesh, s2);
                        parts = 2;
                        detail = $"openTwoSheetsGap={gf:F2}";
                    }
                    if (rng.Next(3) == 0) {
                        mesh = ToUnweldedSoup(mesh);
                        detail += "+soup";
                    }
                    break;
                }
                case ShapeFamily.DoubledSideSolid: {
                    isDoubled = true;
                    refMesh = MakeBox(Vector3d.Zero, new Vector3d(size, size * 0.8, size * 0.6));
                    if (rng.Next(2) == 0) {
                        // Mix one doubled part + one normal part
                        DMesh3 p2 = MakeBox(new Vector3d(size * 1.4, 0, 0), new Vector3d(size * 2.0, size * 0.6, size * 0.6));
                        mesh = AddReversedCopy(refMesh);
                        MeshEditor.Append(mesh, p2);
                        MeshEditor.Append(refMesh, p2);
                        parts = 2; detail = "doubled+single";
                    } else {
                        mesh = AddReversedCopy(refMesh);
                        parts = 1; detail = "doubledSingle";
                    }
                    break;
                }
                case ShapeFamily.ExtremeAspectAndMicroDetail: {
                    // Big main solid + tiny secondary chip (like PF2, or slender bar)
                    mesh = MakeBox(Vector3d.Zero, new Vector3d(size, size, 0.5 * size));
                    double chip = Math.Max(0.05 * size, Math.Min(0.25 * size, 2.3 * d));
                    MeshEditor.Append(mesh, MakeBox(new Vector3d(1.25 * size, 0, 0), new Vector3d(1.25 * size + chip, chip, chip)));
                    parts = 2;
                    detail = $"big+chip={chip / size:F3}*S";
                    break;
                }
                case ShapeFamily.TwistedAndTaperedPrism: {
                    double topScale = NextRange(rng, 0.15, 0.85);
                    double twist = NextRange(rng, -0.35, 0.35);
                    mesh = MakeTaperedTwistedFrustum(size, topScale, size * NextRange(rng, 0.5, 1.2), twist);
                    detail = $"frustumTop={topScale:F2},twist={twist:F2}";
                    break;
                }
            }

            if (refMesh == null) refMesh = mesh;

            // Odd-angle rotation (~60%)
            bool doRot = rng.Next(10) < 6;
            Quaterniond rot = Quaterniond.Identity;
            if (doRot) {
                Vector3d axis = new Vector3d(NextRange(rng, -1, 1), NextRange(rng, -1, 1), NextRange(rng, -1, 1));
                if (axis.Length < 1e-6) axis = new Vector3d(0.37, -0.71, 0.59);
                axis.Normalize();
                double[] oddAngles = { 17.3, 37.9, 73.1, 113.7, 137.5, 223.4 };
                double ang = oddAngles[rng.Next(oddAngles.Length)] + NextRange(rng, -3.5, 3.5);
                rot = Quaterniond.AxisAngleD(axis, ang);
            }

            // UTM x = 500000 translation (~30%)
            bool doUtm = rng.Next(10) < 3;
            Vector3d shift = doUtm
                ? new Vector3d(500000.0 + NextRange(rng, -50.0, 50.0), NextRange(rng, -100.0, 100.0), NextRange(rng, -50.0, 50.0))
                : Vector3d.Zero;

            if (doRot || doUtm) {
                ApplyTransform(mesh, rot, shift);
                if (!ReferenceEquals(refMesh, mesh))
                    ApplyTransform(refMesh, rot, shift);
            }

            // Occasional unwelded soup on closed meshes too (for MeshMiteredOffset STL welding path)
            if (!isOpen && !isDoubled && rng.Next(8) == 0) {
                mesh = ToUnweldedSoup(mesh);
                detail += "+unwelded";
            }

            return new GeneratedCase {
                Seed = seed,
                Family = fam,
                InputMesh = mesh,
                ReferenceMesh = refMesh,
                IsOpen = isOpen,
                IsDoubledSide = isDoubled,
                HasOddRotation = doRot,
                AtUtmX500k = doUtm,
                PartCount = parts,
                ApproxSize = size,
                SignedDistance = signedDist,
                RelDistance = relDist,
                Description = $"{fam}({detail}) S={size:G3} relD={relDist:P2} rot={doRot} utm={doUtm}"
            };
        }
    }
}

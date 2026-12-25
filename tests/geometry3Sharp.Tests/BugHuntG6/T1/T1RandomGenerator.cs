using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Deterministic seeded random case generator for Bug Hunt Wave T1 Step 2
    /// (issue #3930 comment 8068949601).
    /// Every case is completely determined by its integer seed:
    /// - BuildSolidRepairCase(seed): generates a known clean solid (single or multi-part,
    ///   with hollows, thin plates, narrow gaps, rotated/shifted/scaled frames) and a damaged
    ///   copy mixing holes in several parts, inside-out parts, loose triangles, duplicate
    ///   triangles (same-way and opposite-way), unwelded seams, and needle/fold defects.
    /// - BuildHoleCase(seed): generates planar (convex, L-shaped, non-convex, multi-loop,
    ///   nested annulus/torus, rotated, UTM) and curved (sphere, torus, box-edge) holes
    ///   with optional piercing obstacles.
    /// Procedural inputs only; net48-compatible; zero external files.
    /// </summary>
    public static class T1RandomGenerator
    {
        public sealed class SolidRepairCase
        {
            public int Seed;
            public DMesh3 CleanReference;
            public DMesh3 DamagedInput;
            public int ExpectedComponentCount;
            public bool HasHollow;
            public bool HasThinPart;
            public bool HasNarrowGap;
            public bool HasHolesInMultipleParts;
            public bool HasMixedOpenOrientation; // matches known C1 pattern when 2+ open parts have mixed orientation
            public bool HasAllInverted;
            public bool HasAnyInvertedPart;
            public bool HasLooseTriangles;
            public bool HasDuplicateTriangles;
            public bool HasOppositeDuplicates;
            public bool HasDoubledPart;
            public bool HasUnweldedSeams;
            public bool HasCurvedHole;
            public double CurvedHoleSagitta;
            public bool IsRotated;
            public double CoordinateScale;
            public string Description = "";

            public override string ToString() => $"seed={Seed} ({Description})";
        }

        public sealed class HoleCase
        {
            public int Seed;
            public DMesh3 CleanReference;
            public DMesh3 HoledMesh;
            public bool IsPlanar;
            public bool IsNestedPlanar;
            public bool IsMultiLoop;
            public bool IsNonConvex;
            public bool HasObstacle;
            public bool IsRotated;
            public Vector3d PlaneOrigin;
            public Vector3d PlaneNormal;
            public double PlaneBoundsSide;
            public double HoleSagittaBound;
            public string Description = "";

            public override string ToString() => $"seed={Seed} ({Description})";
        }

        static DMesh3 CopyNoNormals(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int v in src.VertexIndices())
                map[v] = m.AppendVertex(src.GetVertex(v));
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
            }
            return m;
        }

        static DMesh3 MakeExtrudedPolygon(Vector2d[] poly2d, double z0, double z1, int capSubdiv = 0)
        {
            int n = poly2d.Length;
            var m = new DMesh3(false, false, false, false);
            int[] bot = new int[n];
            int[] top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly2d[i].x, poly2d[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly2d[i].x, poly2d[i].y, z1));
            }
            // Side quads
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Ear-clip 2D polygon for exact top and bottom caps (handles non-convex L/star polygons!)
            var tris2d = EarClip2d(poly2d);
            foreach (var (a, b, c) in tris2d) {
                m.AppendTriangle(top[a], top[b], top[c]);
                m.AppendTriangle(bot[a], bot[c], bot[b]);
            }
            if (T1IndependentOracle.SignedVolume(m) < 0)
                m.ReverseOrientation();
            if (capSubdiv > 0) {
                // Subdivide by midpoint split on every triangle (keeps exact geometry)
                for (int r = 0; r < capSubdiv; ++r)
                    m = SubdivideMidpoint(m);
            }
            return m;
        }

        static DMesh3 SubdivideMidpoint(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            var vmap = new Dictionary<int, int>();
            foreach (int v in src.VertexIndices())
                vmap[v] = m.AppendVertex(src.GetVertex(v));
            var mid = new Dictionary<(int, int), int>();
            int GetMid(int a, int b)
            {
                var k = a < b ? (a, b) : (b, a);
                if (!mid.TryGetValue(k, out int mv)) {
                    mv = m.AppendVertex(0.5 * (src.GetVertex(a) + src.GetVertex(b)));
                    mid[k] = mv;
                }
                return mv;
            }
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                int a = vmap[tv.a], b = vmap[tv.b], c = vmap[tv.c];
                int ab = GetMid(tv.a, tv.b), bc = GetMid(tv.b, tv.c), ca = GetMid(tv.c, tv.a);
                m.AppendTriangle(a, ab, ca);
                m.AppendTriangle(ab, b, bc);
                m.AppendTriangle(ca, bc, c);
                m.AppendTriangle(ab, bc, ca);
            }
            return m;
        }

        static List<(int, int, int)> EarClip2d(Vector2d[] pts)
        {
            // Ensure CCW winding
            double area2 = 0;
            for (int i = 0; i < pts.Length; ++i) {
                var a = pts[i]; var b = pts[(i + 1) % pts.Length];
                area2 += a.x * b.y - a.y * b.x;
            }
            var idx = Enumerable.Range(0, pts.Length).ToList();
            if (area2 < 0) idx.Reverse();

            double Cross2(Vector2d a, Vector2d b, Vector2d c) =>
                (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            bool InTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
            {
                double c1 = Cross2(a, b, p), c2 = Cross2(b, c, p), c3 = Cross2(c, a, p);
                return c1 >= -1e-12 && c2 >= -1e-12 && c3 >= -1e-12;
            }

            var res = new List<(int, int, int)>();
            int guard = pts.Length * pts.Length + 10;
            while (idx.Count > 3 && guard-- > 0) {
                bool cut = false;
                for (int i = 0; i < idx.Count; ++i) {
                    int ia = idx[(i + idx.Count - 1) % idx.Count];
                    int ib = idx[i];
                    int ic = idx[(i + 1) % idx.Count];
                    if (Cross2(pts[ia], pts[ib], pts[ic]) <= 1e-12) continue;
                    bool hasInside = false;
                    for (int k = 0; k < idx.Count; ++k) {
                        int ik = idx[k];
                        if (ik == ia || ik == ib || ik == ic) continue;
                        if (InTri(pts[ik], pts[ia], pts[ib], pts[ic])) { hasInside = true; break; }
                    }
                    if (!hasInside) {
                        res.Add((ia, ib, ic));
                        idx.RemoveAt(i);
                        cut = true;
                        break;
                    }
                }
                if (!cut) break;
            }
            if (idx.Count == 3)
                res.Add((idx[0], idx[1], idx[2]));
            return res;
        }

        static DMesh3 MakeLPrism(double w, double d, double notchW, double notchD, double h, int subdiv = 1)
        {
            var poly = new[] {
                new Vector2d(0, 0),
                new Vector2d(w, 0),
                new Vector2d(w, d - notchD),
                new Vector2d(w - notchW, d - notchD),
                new Vector2d(w - notchW, d),
                new Vector2d(0, d)
            };
            return MakeExtrudedPolygon(poly, 0, h, subdiv);
        }

        static DMesh3 MakeHollowBox(Vector3d min, Vector3d max, double wall, int subdiv = 3)
        {
            DMesh3 outer = CopyNoNormals(T1TestGeometry.MakeGridBox(min, max, subdiv));
            DMesh3 inner = CopyNoNormals(T1TestGeometry.MakeGridBox(
                min + new Vector3d(wall, wall, wall),
                max - new Vector3d(wall, wall, wall), subdiv));
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 MakeHollowSphere(Vector3d c, double rOuter, double rInner, int nOuter = 6, int nInner = 5)
        {
            DMesh3 outer = CopyNoNormals(T1TestGeometry.MakeSphere(c, rOuter, nOuter));
            DMesh3 inner = CopyNoNormals(T1TestGeometry.MakeSphere(c, rInner, nInner));
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 ApplyTransform(DMesh3 src, Matrix3d rot, double scale, Vector3d shift)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, rot * (p * scale) + shift);
            }
            return m;
        }

        static DMesh3 CarveConnectedHole(DMesh3 part, Random rng, int triCount, out bool wasPlanar, out double sagitta)
        {
            var m = new DMesh3(part);
            var tids = m.TriangleIndices().ToList();
            wasPlanar = true;
            sagitta = 0.0;
            if (tids.Count <= triCount + 4) return m;

            int seedTri = tids[rng.Next(tids.Count)];
            Vector3d n0 = TriNormal(m, seedTri);
            var removed = new HashSet<int> { seedTri };
            var frontier = new Queue<int>();
            frontier.Enqueue(seedTri);

            while (removed.Count < triCount && frontier.Count > 0) {
                int cur = frontier.Dequeue();
                Index3i te = m.GetTriEdges(cur);
                for (int k = 0; k < 3 && removed.Count < triCount; ++k) {
                    Index2i et = m.GetEdgeT(te[k]);
                    int nb = et.a == cur ? et.b : et.a;
                    if (nb >= 0 && !removed.Contains(nb)) {
                        Vector3d nn = TriNormal(m, nb);
                        // Prefer coplanar neighbors when possible so holes stay reasonable
                        if (n0.Dot(nn) > 0.7) {
                            removed.Add(nb);
                            frontier.Enqueue(nb);
                        }
                    }
                }
            }

            // Compute sagitta/planarity of removed patch
            Vector3d refPt = m.GetVertex(m.GetTriangle(seedTri).a);
            double maxPlaneDist = 0.0;
            foreach (int t in removed) {
                Index3i tv = m.GetTriangle(t);
                Vector3d nt = TriNormal(m, t);
                if (n0.Dot(nt) < 0.9999) wasPlanar = false;
                for (int k = 0; k < 3; ++k) {
                    double d = Math.Abs((m.GetVertex(tv[k]) - refPt).Dot(n0));
                    if (d > maxPlaneDist) maxPlaneDist = d;
                }
                m.RemoveTriangle(t, true, false);
            }
            sagitta = wasPlanar ? 0.0 : Math.Max(maxPlaneDist, 0.05 * T1IndependentOracle.Bounds(part).diag);
            return new DMesh3(m, true);
        }

        static Vector3d TriNormal(DMesh3 m, int t)
        {
            Index3i tv = m.GetTriangle(t);
            Vector3d n = (m.GetVertex(tv.b) - m.GetVertex(tv.a)).Cross(m.GetVertex(tv.c) - m.GetVertex(tv.a));
            double len = n.Length;
            return len > 0 ? n / len : Vector3d.AxisZ;
        }

        static DMesh3 UnweldFraction(DMesh3 src, Random rng, double frac)
        {
            var m = new DMesh3(false, false, false, false);
            var sharedMap = new Dictionary<int, int>();
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                if (rng.NextDouble() < frac) {
                    int a = m.AppendVertex(src.GetVertex(tv.a));
                    int b = m.AppendVertex(src.GetVertex(tv.b));
                    int c = m.AppendVertex(src.GetVertex(tv.c));
                    m.AppendTriangle(a, b, c);
                } else {
                    int GetShared(int v)
                    {
                        if (!sharedMap.TryGetValue(v, out int nv)) {
                            nv = m.AppendVertex(src.GetVertex(v));
                            sharedMap[v] = nv;
                        }
                        return nv;
                    }
                    m.AppendTriangle(GetShared(tv.a), GetShared(tv.b), GetShared(tv.c));
                }
            }
            return m;
        }

        static void AppendDuplicateTriangles(DMesh3 mesh, Random rng, int count, bool oppositeOrientation)
        {
            var tids = mesh.TriangleIndices().ToList();
            if (tids.Count == 0) return;
            for (int i = 0; i < count; ++i) {
                int t = tids[rng.Next(tids.Count)];
                Index3i tv = mesh.GetTriangle(t);
                // Append on fresh vertices at identical coordinates (exact duplicate stored twice, as STL/OBJ soups do)
                int a = mesh.AppendVertex(mesh.GetVertex(tv.a));
                int b = mesh.AppendVertex(mesh.GetVertex(tv.b));
                int c = mesh.AppendVertex(mesh.GetVertex(tv.c));
                if (oppositeOrientation)
                    mesh.AppendTriangle(a, c, b);
                else
                    mesh.AppendTriangle(a, b, c);
            }
        }

        static void AppendLooseTriangles(DMesh3 mesh, Vector3d lo, Vector3d hi, Random rng, int count)
        {
            double diag = (hi - lo).Length;
            double s = 0.04 * diag;
            for (int i = 0; i < count; ++i) {
                Vector3d basePt = new Vector3d(
                    lo.x + (rng.NextDouble() * 1.4 - 0.2) * (hi.x - lo.x),
                    lo.y + (rng.NextDouble() * 1.4 - 0.2) * (hi.y - lo.y),
                    hi.z + (0.1 + 0.3 * rng.NextDouble()) * diag);
                Vector3d e1 = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized * s;
                Vector3d e2 = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized * s;
                if (e1.Cross(e2).Length < 0.1 * s * s)
                    e2 = e1.Cross(Vector3d.AxisZ).Length > 0.1 * s ? e1.Cross(Vector3d.AxisZ).Normalized * s : e1.Cross(Vector3d.AxisX).Normalized * s;
                int a = mesh.AppendVertex(basePt);
                int b = mesh.AppendVertex(basePt + e1);
                int c = mesh.AppendVertex(basePt + e2);
                mesh.AppendTriangle(a, b, c);
            }
        }

        /// <summary>
        /// Builds a deterministic solid-repair test case from <paramref name="seed"/>.
        /// Produces both the clean ground-truth solid and a mixed-damage input.
        /// </summary>
        public static SolidRepairCase BuildSolidRepairCase(int seed)
        {
            var rng = new Random(seed);
            var sc = new SolidRepairCase { Seed = seed };
            var desc = new List<string>();

            // 1. Choose clean base scene family (disjoint solids, hollows, thin parts, narrow gaps, L-prisms, spheres)
            int family = rng.Next(8);
            var cleanParts = new List<DMesh3>();
            var partIsHollowPair = new List<bool>();

            switch (family) {
                case 0: // 2 boxes with varied sizes + optional narrow gap
                {
                    double gap = rng.NextDouble() < 0.4 ? 0.03 + 0.05 * rng.NextDouble() : 0.4 + 0.8 * rng.NextDouble();
                    if (gap < 0.1) sc.HasNarrowGap = true;
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4)));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(2 + gap, 0.1, 0), new Vector3d(3.5 + gap, 1.9, 1.8), 4)));
                    desc.Add(string.Format(CultureInfo.InvariantCulture, "2boxes(gap={0:F2})", gap));
                    break;
                }
                case 1: // 3 parts: box + sphere + small box
                {
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4)));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeSphere(new Vector3d(3.8, 1.0, 1.0), 0.9, 5)));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0.2, 3.0, 0.2), new Vector3d(1.0, 3.8, 1.0), 3)));
                    desc.Add("3parts(box+sphere+smallBox)");
                    break;
                }
                case 2: // Hollow box (outer + inward cavity) + optional neighbor box
                {
                    sc.HasHollow = true;
                    double wall = 0.25 + 0.35 * rng.NextDouble();
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 4)));
                    DMesh3 cav = CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(wall, wall, wall), new Vector3d(3 - wall, 3 - wall, 3 - wall), 3));
                    cav.ReverseOrientation();
                    cleanParts.Add(cav);
                    partIsHollowPair.Add(false);
                    partIsHollowPair.Add(true);
                    if (rng.NextDouble() < 0.5) {
                        cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(4.0, 0.5, 0.5), new Vector3d(5.2, 2.0, 2.0), 3)));
                        partIsHollowPair.Add(false);
                        desc.Add(string.Format(CultureInfo.InvariantCulture, "hollowBox(w={0:F2})+box", wall));
                    } else {
                        desc.Add(string.Format(CultureInfo.InvariantCulture, "hollowBox(w={0:F2})", wall));
                    }
                    break;
                }
                case 3: // Bulk box + thin plate (thickness 0.02..0.06)
                {
                    sc.HasThinPart = true;
                    double thick = 0.02 + 0.04 * rng.NextDouble();
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2.5, 2.5, 2.5), 4)));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(3.2, 0.2, 1.0), new Vector3d(4.6, 2.2, 1.0 + thick), 3)));
                    desc.Add(string.Format(CultureInfo.InvariantCulture, "box+thinPlate(t={0:F3})", thick));
                    break;
                }
                case 4: // Sphere R=2 + small sphere R=0.35 + optional thin plate
                {
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, 6)));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeSphere(new Vector3d(3.2, 0, 0), 0.35, 5)));
                    if (rng.NextDouble() < 0.4) {
                        sc.HasThinPart = true;
                        cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(-0.8, 2.5, -0.02), new Vector3d(0.8, 3.5, 0.02), 3)));
                        desc.Add("2balls+thinPlate");
                    } else {
                        desc.Add("2balls");
                    }
                    break;
                }
                case 5: // Non-convex L-prism + box
                {
                    cleanParts.Add(MakeLPrism(3.0, 3.0, 1.4, 1.4, 2.0, 1));
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(4.0, 0.2, 0.2), new Vector3d(5.5, 2.2, 1.8), 3)));
                    desc.Add("Lprism+box");
                    break;
                }
                case 6: // Hollow sphere (outer + inward inner sphere)
                {
                    sc.HasHollow = true;
                    cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, 6)));
                    DMesh3 cav = CopyNoNormals(T1TestGeometry.MakeSphere(new Vector3d(0.1, 0, 0), 0.9, 5));
                    cav.ReverseOrientation();
                    cleanParts.Add(cav);
                    partIsHollowPair.Add(false);
                    partIsHollowPair.Add(true);
                    desc.Add("hollowSphere");
                    break;
                }
                default: // Single torus or box with high subdivision
                {
                    if (rng.NextDouble() < 0.5) {
                        cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeTorus(Vector3d.Zero, 2.0, 0.7, 16, 10)));
                        desc.Add("torus");
                    } else {
                        cleanParts.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(3, 2, 2.5), 5)));
                        desc.Add("singleBox");
                    }
                    break;
                }
            }
            while (partIsHollowPair.Count < cleanParts.Count) partIsHollowPair.Add(false);

            // 2. Transform (rotation, scale, everyday or UTM translation)
            Matrix3d rot = Matrix3d.Identity;
            if (rng.NextDouble() < 0.55) {
                sc.IsRotated = true;
                Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (axis.Length < 1e-4) axis = new Vector3d(1, 2, 3);
                double ang = 15.0 + 150.0 * rng.NextDouble();
                rot = Matrix3d.AxisAngleD(axis.Normalized, ang);
                desc.Add(string.Format(CultureInfo.InvariantCulture, "rot({0:F0}d)", ang));
            }
            double scale = 1.0;
            int scaleRoll = rng.Next(5);
            if (scaleRoll == 1) scale = 0.25;
            else if (scaleRoll == 2) scale = 4.0;
            else if (scaleRoll == 3) scale = 16.0;
            sc.CoordinateScale = scale;

            Vector3d shift = Vector3d.Zero;
            int shiftRoll = rng.Next(6);
            if (shiftRoll == 1) shift = new Vector3d(500000.0, 500000.0, 120.0);
            else if (shiftRoll == 2) shift = new Vector3d(-1234.5, 4321.25, -75.0);
            else if (shiftRoll == 3) shift = new Vector3d(10000.0, -20000.0, 500.0);
            if (shift.Length > 0) desc.Add(string.Format(CultureInfo.InvariantCulture, "shift({0:G4})", shift.x));

            for (int i = 0; i < cleanParts.Count; ++i)
                cleanParts[i] = ApplyTransform(cleanParts[i], rot, scale, shift);

            // Assemble clean ground-truth solid
            DMesh3 clean = new DMesh3(false, false, false, false);
            foreach (var p in cleanParts)
                MeshEditor.Append(clean, p);
            sc.CleanReference = clean;
            sc.ExpectedComponentCount = cleanParts.Count;

            // 3. Apply mixed damage to copies of parts
            var dmgParts = cleanParts.Select(p => new DMesh3(p)).ToList();
            var dmgTags = new List<string>();
            int holedCount = 0;
            int openInvertedCount = 0;
            int openOutwardCount = 0;

            // 3a. Carve holes in 0..N parts
            bool wantHoles = rng.NextDouble() < 0.78;
            if (wantHoles) {
                for (int i = 0; i < dmgParts.Count; ++i) {
                    // Don't carve hollow cavity wall every time, but do ~35% of the time!
                    double pHole = partIsHollowPair[i] ? 0.35 : 0.65;
                    if (rng.NextDouble() < pHole) {
                        int nTris = 1 + rng.Next(3); // 1..3 triangles
                        dmgParts[i] = CarveConnectedHole(dmgParts[i], rng, nTris, out bool planar, out double sag);
                        holedCount++;
                        if (!planar) {
                            sc.HasCurvedHole = true;
                            if (sag > sc.CurvedHoleSagitta) sc.CurvedHoleSagitta = sag;
                        }
                    }
                }
                if (holedCount > 0) dmgTags.Add($"holes({holedCount}p)");
                if (holedCount >= 2) sc.HasHolesInMultipleParts = true;
            }

            // 3b. Reverse orientation of some or all non-cavity parts
            int revRoll = rng.Next(10);
            if (revRoll == 0) {
                // Reverse ALL parts (including cavities? Keep relative cavity sign or invert whole scene!)
                foreach (var dp in dmgParts) dp.ReverseOrientation();
                sc.HasAllInverted = true;
                sc.HasAnyInvertedPart = true;
                dmgTags.Add("allInv");
            } else if (revRoll <= 3 && dmgParts.Count >= 2) {
                // Reverse one non-cavity solid part
                var solidIndices = Enumerable.Range(0, dmgParts.Count).Where(i => !partIsHollowPair[i]).ToList();
                if (solidIndices.Count > 0) {
                    int pick = solidIndices[rng.Next(solidIndices.Count)];
                    dmgParts[pick].ReverseOrientation();
                    sc.HasAnyInvertedPart = true;
                    dmgTags.Add($"inv(p{pick})");
                }
            }

            // Check if this triggers known C1 pattern (2+ open non-cavity parts with mixed orientation)
            for (int i = 0; i < dmgParts.Count; ++i) {
                if (partIsHollowPair[i]) continue;
                bool isOpen = T1IndependentOracle.BoundaryDirectedEdges(dmgParts[i]).Count > 0;
                if (isOpen) {
                    // Compare normal direction of damaged part vs clean part at matching triangle centroids
                    var cleanNormals = new Dictionary<(long, long, long), Vector3d>();
                    foreach (int t in cleanParts[i].TriangleIndices()) {
                        Index3i tv = cleanParts[i].GetTriangle(t);
                        Vector3d a = cleanParts[i].GetVertex(tv.a), b = cleanParts[i].GetVertex(tv.b), c = cleanParts[i].GetVertex(tv.c);
                        Vector3d cen = (a + b + c) / 3.0;
                        var key = ((long)Math.Round(cen.x * 1e4), (long)Math.Round(cen.y * 1e4), (long)Math.Round(cen.z * 1e4));
                        cleanNormals[key] = (b - a).Cross(c - a);
                    }
                    double dotSum = 0;
                    foreach (int t in dmgParts[i].TriangleIndices()) {
                        Index3i tv = dmgParts[i].GetTriangle(t);
                        Vector3d a = dmgParts[i].GetVertex(tv.a), b = dmgParts[i].GetVertex(tv.b), c = dmgParts[i].GetVertex(tv.c);
                        Vector3d cen = (a + b + c) / 3.0;
                        var key = ((long)Math.Round(cen.x * 1e4), (long)Math.Round(cen.y * 1e4), (long)Math.Round(cen.z * 1e4));
                        if (cleanNormals.TryGetValue(key, out Vector3d cn))
                            dotSum += (b - a).Cross(c - a).Dot(cn);
                    }
                    if (dotSum < 0) openInvertedCount++;
                    else openOutwardCount++;
                }
            }
            if (openInvertedCount > 0 && openOutwardCount > 0)
                sc.HasMixedOpenOrientation = true;

            // Assemble damaged mesh
            DMesh3 damaged = new DMesh3(false, false, false, false);
            foreach (var dp in dmgParts)
                MeshEditor.Append(damaged, dp);

            // 3c. Partial unwelding / cracked seams
            if (rng.NextDouble() < 0.28) {
                double frac = rng.NextDouble() < 0.5 ? 1.0 : 0.3;
                damaged = UnweldFraction(damaged, rng, frac);
                sc.HasUnweldedSeams = true;
                dmgTags.Add(frac >= 1.0 ? "unwelded" : "cracked30%");
            }

            // 3d. Triangles stored twice (same orientation or opposite two-sided pairs)
            int dupRoll = rng.Next(10);
            if (dupRoll <= 2) {
                bool opp = dupRoll == 2;
                int dupCount = 2 + rng.Next(6);
                AppendDuplicateTriangles(damaged, rng, dupCount, opp);
                sc.HasDuplicateTriangles = true;
                if (opp) sc.HasOppositeDuplicates = true;
                dmgTags.Add(opp ? $"dupOpp({dupCount})" : $"dupSame({dupCount})");
            } else if (dupRoll == 3 && dmgParts.Count >= 2 && !partIsHollowPair[dmgParts.Count - 1]) {
                // Whole last solid part stored twice (same orientation)
                MeshEditor.Append(damaged, new DMesh3(dmgParts[dmgParts.Count - 1]));
                sc.HasDoubledPart = true;
                dmgTags.Add("doubledPart");
            }

            // 3e. Loose floating triangles
            if (rng.NextDouble() < 0.30) {
                int looseCount = 1 + rng.Next(3);
                var (lo, hi, _) = T1IndependentOracle.Bounds(clean);
                AppendLooseTriangles(damaged, lo, hi, rng, looseCount);
                sc.HasLooseTriangles = true;
                dmgTags.Add($"loose({looseCount})");
            }

            sc.DamagedInput = damaged;
            sc.Description = string.Join("+", desc) + (dmgTags.Count > 0 ? " | dmg:" + string.Join(",", dmgTags) : " | clean");
            return sc;
        }

        /// <summary>
        /// Builds a deterministic hole-filling test case from <paramref name="seed"/>.
        /// Covers planar convex/non-convex/multi-loop/nested-annulus holes (rotated &amp; UTM),
        /// curved holes (sphere, torus), 3-vertex holes, and holes with piercing obstacles.
        /// </summary>
        public static HoleCase BuildHoleCase(int seed, bool planarOnly = false)
        {
            var rng = new Random(seed);
            var hc = new HoleCase { Seed = seed };
            var desc = new List<string>();

            int kind = planarOnly ? rng.Next(6) : rng.Next(10);
            DMesh3 clean;
            DMesh3 holed;
            Vector3d planeOrigin = new Vector3d(2, 2, 4);
            Vector3d planeNormal = Vector3d.AxisZ;
            double boundsSide = 4.0;

            switch (kind) {
                case 0: // Simple planar rectangular hole on top of grid box
                {
                    int sub = 5 + rng.Next(3);
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), sub));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p => p.z > 3.99 && p.x > 1.0 && p.x < 3.0 && p.y > 1.0 && p.y < 3.0);
                    hc.IsPlanar = true;
                    desc.Add($"planarRect(sub={sub})");
                    break;
                }
                case 1: // Non-convex L-shaped planar hole on top of grid box
                {
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(5, 5, 4), 6));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p =>
                        p.z > 3.99 && ((p.x > 1.0 && p.x < 4.0 && p.y > 1.0 && p.y < 2.1)
                            || (p.x > 1.0 && p.x < 2.1 && p.y > 1.0 && p.y < 4.0)));
                    planeOrigin = new Vector3d(2.5, 2.5, 4);
                    boundsSide = 5.0;
                    hc.IsPlanar = true;
                    hc.IsNonConvex = true;
                    desc.Add("planarLHole");
                    break;
                }
                case 2: // Two disjoint planar holes on the SAME face (multi-loop planar!)
                {
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(6, 4, 4), 7));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p =>
                        p.z > 3.99 && ((p.x > 0.9 && p.x < 2.1 && p.y > 1.2 && p.y < 2.8)
                            || (p.x > 3.9 && p.x < 5.1 && p.y > 1.2 && p.y < 2.8)));
                    planeOrigin = new Vector3d(3, 2, 4);
                    boundsSide = 6.0;
                    hc.IsPlanar = true;
                    hc.IsMultiLoop = true;
                    desc.Add("planar2LoopsSameFace");
                    break;
                }
                case 3: // Nested planar hole (annulus: hollow box cut open at top z=4 -> outer square loop + inner hole loop!)
                {
                    clean = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(6, 6, 4), 1.5, 5);
                    // Wait: hollow box with inner [1.5,4.5]x[1.5,4.5]x[1.5,2.5] doesn't hit z=4.
                    // Build a through-hole tube (square annulus [0,6]^2 \ [2,4]^2 extruded z in [0,4]) and remove top cap!
                    clean = MakeSquareTube(6.0, 2.0, 4.0);
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p => p.z > 3.99);
                    planeOrigin = new Vector3d(3, 3, 4);
                    boundsSide = 6.0;
                    hc.IsPlanar = true;
                    hc.IsNestedPlanar = true;
                    hc.IsMultiLoop = true;
                    desc.Add("planarNestedAnnulus");
                    break;
                }
                case 4: // Non-convex star/C-shaped planar hole on top of L-prism
                {
                    clean = MakeLPrism(6.0, 6.0, 2.5, 2.5, 3.0, 1);
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p => p.z > 2.99);
                    planeOrigin = new Vector3d(2.0, 2.0, 3.0);
                    boundsSide = 6.0;
                    hc.IsPlanar = true;
                    hc.IsNonConvex = true;
                    desc.Add("planarFullLTop");
                    break;
                }
                case 5: // Planar triangle/quad hole on box with varying aspect ratios
                {
                    double sx = 2.0 + 4.0 * rng.NextDouble();
                    double sy = 2.0 + 4.0 * rng.NextDouble();
                    double sz = 1.0 + 3.0 * rng.NextDouble();
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(sx, sy, sz), 5));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p => p.z > sz - 1e-4 && p.x > 0.25 * sx && p.x < 0.75 * sx && p.y > 0.25 * sy && p.y < 0.75 * sy);
                    planeOrigin = new Vector3d(0.5 * sx, 0.5 * sy, sz);
                    boundsSide = Math.Max(sx, sy);
                    hc.IsPlanar = true;
                    desc.Add(string.Format(CultureInfo.InvariantCulture, "planarBox({0:F1}x{1:F1}x{2:F1})", sx, sy, sz));
                    break;
                }
                case 6: // Curved hole on sphere (4..8 triangles)
                {
                    double r = 1.5 + 1.5 * rng.NextDouble();
                    clean = CopyNoNormals(T1TestGeometry.MakeSphere(Vector3d.Zero, r, 7));
                    int nCarve = 2 + rng.Next(5);
                    holed = CarveConnectedHole(clean, rng, nCarve, out _, out double sag);
                    hc.IsPlanar = false;
                    hc.HoleSagittaBound = Math.Max(0.25 * r, sag);
                    desc.Add($"curvedSphere(r={r:F1},n={nCarve})");
                    break;
                }
                case 7: // Curved hole on torus (saddle curvature!)
                {
                    clean = CopyNoNormals(T1TestGeometry.MakeTorus(Vector3d.Zero, 3.0, 1.0, 20, 12));
                    int nCarve = 2 + rng.Next(5);
                    holed = CarveConnectedHole(clean, rng, nCarve, out _, out double sag);
                    hc.IsPlanar = false;
                    hc.HoleSagittaBound = Math.Max(0.35, sag);
                    desc.Add($"curvedTorus(n={nCarve})");
                    break;
                }
                case 8: // Creased hole spanning a 90-degree box edge
                {
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p =>
                        p.x > 3.1 && p.z > 3.1 && p.y > 1.1 && p.y < 2.9);
                    hc.IsPlanar = false;
                    hc.HoleSagittaBound = 0.8;
                    desc.Add("creasedBoxEdgeHole");
                    break;
                }
                default: // Planar hole with a piercing obstacle bar (hole fillers with CheckFill MUST refuse!)
                {
                    clean = CopyNoNormals(T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5));
                    holed = T1TestGeometry.CarveFacePatchHole(clean, p => p.z > 3.99 && p.x > 1.2 && p.x < 2.8 && p.y > 1.2 && p.y < 2.8);
                    DMesh3 bar = CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(1.8, 1.8, 3.0), new Vector3d(2.2, 2.2, 5.0), 2));
                    MeshEditor.Append(holed, bar);
                    MeshEditor.Append(clean, bar);
                    hc.IsPlanar = true;
                    hc.HasObstacle = true;
                    desc.Add("planarHoleWithObstacle");
                    break;
                }
            }

            // Random 3D rotation + translation (including UTM coordinates)
            Matrix3d rot = Matrix3d.Identity;
            if (rng.NextDouble() < 0.65) {
                hc.IsRotated = true;
                Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (axis.Length < 1e-4) axis = new Vector3d(1, 2, 3);
                double ang = 10.0 + 160.0 * rng.NextDouble();
                rot = Matrix3d.AxisAngleD(axis.Normalized, ang);
                desc.Add(string.Format(CultureInfo.InvariantCulture, "rot({0:F0}d)", ang));
            }
            double scale = rng.NextDouble() < 0.25 ? 0.5 : (rng.NextDouble() < 0.25 ? 3.0 : 1.0);
            Vector3d shift = Vector3d.Zero;
            int sr = rng.Next(6);
            if (sr == 1) shift = new Vector3d(500000.0, 500000.0, 250.0);
            else if (sr == 2) shift = new Vector3d(-250.0, 750.0, -100.0);
            if (shift.Length > 0) desc.Add(string.Format(CultureInfo.InvariantCulture, "shift({0:G4})", shift.x));

            clean = ApplyTransform(clean, rot, scale, shift);
            holed = ApplyTransform(holed, rot, scale, shift);
            planeOrigin = rot * (planeOrigin * scale) + shift;
            planeNormal = (rot * planeNormal).Normalized;
            boundsSide *= scale;

            hc.CleanReference = clean;
            hc.HoledMesh = holed;
            hc.PlaneOrigin = planeOrigin;
            hc.PlaneNormal = planeNormal;
            hc.PlaneBoundsSide = boundsSide;
            hc.HoleSagittaBound *= scale;
            hc.Description = string.Join("+", desc);
            return hc;
        }

        /// <summary>
        /// Builds overlapping / intersecting multi-part damaged scenes (2-3 overlapping solids with
        /// holes, thin overlapping plates, flipped parts, hollows, duplicates, loose triangles, rotations).
        /// Ground-truth solid is computed via independent winding union of the clean constituent solids.
        /// </summary>
        public static (DMesh3 damaged, List<DMesh3> cleanSolids, bool[] isCavity, string desc) BuildOverlappingDamagedScene(int seed)
        {
            var rng = new Random(seed);
            var cleanSolids = new List<DMesh3>();
            var isCavList = new List<bool>();
            var desc = new List<string>();
            int kind = rng.Next(5);
            switch (kind) {
                case 0: // Two overlapping boxes (partially overlapping + coplanar face option)
                {
                    double dx = rng.NextDouble() < 0.5 ? 1.0 : 0.6 + 0.8 * rng.NextDouble();
                    double dy = rng.NextDouble() < 0.5 ? 0.0 : 0.4 * rng.NextDouble();
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4)));
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(dx, dy, 0.2), new Vector3d(dx + 2, dy + 2, 2.2), 4)));
                    isCavList.Add(false); isCavList.Add(false);
                    desc.Add(string.Format(CultureInfo.InvariantCulture, "ovl2Box(dx={0:F2},dy={1:F2})", dx, dy));
                    break;
                }
                case 1: // Box + thin plate piercing through it + disjoint small box
                {
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4)));
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(-0.5, 0.4, 0.95), new Vector3d(2.5, 1.6, 1.05), 3)));
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(3.2, 0.2, 0.2), new Vector3d(4.2, 1.2, 1.2), 3)));
                    isCavList.Add(false); isCavList.Add(false); isCavList.Add(false);
                    desc.Add("box+piercePlate+smallBox");
                    break;
                }
                case 2: // Sphere + overlapping box + optional hollow inside box
                {
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeSphere(new Vector3d(0, 0, 0), 1.6, 5)));
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0.6, -1.0, -1.0), new Vector3d(3.2, 1.0, 1.0), 4)));
                    isCavList.Add(false); isCavList.Add(false);
                    desc.Add("ovlSphere+Box");
                    break;
                }
                case 3: // Touching boxes (shared face or shared edge) + 3rd box
                {
                    bool edgeTouch = rng.NextDouble() < 0.5;
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 3)));
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(
                        edgeTouch ? new Vector3d(2, 2, 0) : new Vector3d(2, 0, 0),
                        edgeTouch ? new Vector3d(4, 4, 2) : new Vector3d(4, 2, 2), 3)));
                    isCavList.Add(false); isCavList.Add(false);
                    desc.Add(edgeTouch ? "edgeTouchBoxes" : "faceTouchBoxes");
                    break;
                }
                default: // Hollow box pierced by a solid bar
                {
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 4)));
                    DMesh3 cav = CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0.6, 0.6, 0.6), new Vector3d(2.4, 2.4, 2.4), 3));
                    cav.ReverseOrientation();
                    cleanSolids.Add(cav);
                    cleanSolids.Add(CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(1.2, 1.2, -0.5), new Vector3d(1.8, 1.8, 3.5), 3)));
                    isCavList.Add(false); isCavList.Add(true); isCavList.Add(false);
                    desc.Add("hollowBox+pierceBar");
                    break;
                }
            }

            // Transform
            Matrix3d rot = Matrix3d.Identity;
            if (rng.NextDouble() < 0.6) {
                Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (axis.Length < 1e-4) axis = new Vector3d(1, 2, 3);
                double ang = 12.0 + 150.0 * rng.NextDouble();
                rot = Matrix3d.AxisAngleD(axis.Normalized, ang);
                desc.Add(string.Format(CultureInfo.InvariantCulture, "rot({0:F0}d)", ang));
            }
            Vector3d shift = rng.Next(4) == 0 ? new Vector3d(500000, 500000, 100) : Vector3d.Zero;
            if (shift.Length > 0) desc.Add("UTM");
            for (int i = 0; i < cleanSolids.Count; ++i)
                cleanSolids[i] = ApplyTransform(cleanSolids[i], rot, 1.0, shift);

            // Damage copies
            var dmgParts = cleanSolids.Select(m => new DMesh3(m)).ToList();
            var dmgTags = new List<string>();
            for (int i = 0; i < dmgParts.Count; ++i) {
                if (rng.NextDouble() < 0.55) {
                    dmgParts[i] = CarveConnectedHole(dmgParts[i], rng, 1 + rng.Next(3), out _, out _);
                    dmgTags.Add($"hole(p{i})");
                }
            }
            int revRoll = rng.Next(5);
            if (revRoll == 0) {
                foreach (var dp in dmgParts) dp.ReverseOrientation();
                dmgTags.Add("allInv");
            } else if (revRoll == 1) {
                int p = rng.Next(dmgParts.Count);
                if (!isCavList[p]) { dmgParts[p].ReverseOrientation(); dmgTags.Add($"inv(p{p})"); }
            }

            DMesh3 damaged = new DMesh3(false, false, false, false);
            foreach (var dp in dmgParts) MeshEditor.Append(damaged, dp);

            if (rng.NextDouble() < 0.3) {
                AppendDuplicateTriangles(damaged, rng, 3, rng.NextDouble() < 0.5);
                dmgTags.Add("dups");
            }
            if (rng.NextDouble() < 0.3) {
                var (lo, hi, _) = T1IndependentOracle.Bounds(damaged);
                AppendLooseTriangles(damaged, lo, hi, rng, 2);
                dmgTags.Add("loose");
            }
            if (rng.NextDouble() < 0.25) {
                damaged = UnweldFraction(damaged, rng, 0.5);
                dmgTags.Add("unweld50%");
            }

            return (damaged, cleanSolids, isCavList.ToArray(), string.Join("+", desc) + " | " + string.Join(",", dmgTags));
        }

        /// <summary>
        /// Square tube [0,outer]^2 \ [inner0,inner1]^2 extruded z in [0,height], closed outward manifold.
        /// Removing the top z=height faces creates two nested coplanar boundary loops (outer CCW + inner CW).
        /// </summary>
        static DMesh3 MakeSquareTube(double outer, double inner, double height)
        {
            double lo = 0.5 * (outer - inner);
            double hi = lo + inner;
            // Grid vertices 4x4 on bottom (z=0) and top (z=height), skipping center cell [lo,hi]^2
            double[] xs = { 0, lo, hi, outer };
            double[] ys = { 0, lo, hi, outer };
            var m = new DMesh3(false, false, false, false);
            int[,] b = new int[4, 4];
            int[,] t = new int[4, 4];
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 4; ++iy) {
                    b[ix, iy] = m.AppendVertex(new Vector3d(xs[ix], ys[iy], 0));
                    t[ix, iy] = m.AppendVertex(new Vector3d(xs[ix], ys[iy], height));
                }
            // Top (+Z) and bottom (-Z) ring of 8 cells
            for (int ix = 0; ix < 3; ++ix)
                for (int iy = 0; iy < 3; ++iy) {
                    if (ix == 1 && iy == 1) continue;
                    m.AppendTriangle(t[ix, iy], t[ix + 1, iy], t[ix + 1, iy + 1]);
                    m.AppendTriangle(t[ix, iy], t[ix + 1, iy + 1], t[ix, iy + 1]);
                    m.AppendTriangle(b[ix, iy], b[ix + 1, iy + 1], b[ix + 1, iy]);
                    m.AppendTriangle(b[ix, iy], b[ix, iy + 1], b[ix + 1, iy + 1]);
                }
            // Outer 4 walls (outward normals)
            for (int i = 0; i < 3; ++i) {
                // y = 0 (-Y)
                m.AppendTriangle(b[i, 0], b[i + 1, 0], t[i + 1, 0]);
                m.AppendTriangle(b[i, 0], t[i + 1, 0], t[i, 0]);
                // y = outer (+Y)
                m.AppendTriangle(b[i + 1, 3], b[i, 3], t[i, 3]);
                m.AppendTriangle(b[i + 1, 3], t[i, 3], t[i + 1, 3]);
                // x = 0 (-X)
                m.AppendTriangle(b[0, i + 1], b[0, i], t[0, i]);
                m.AppendTriangle(b[0, i + 1], t[0, i], t[0, i + 1]);
                // x = outer (+X)
                m.AppendTriangle(b[3, i], b[3, i + 1], t[3, i + 1]);
                m.AppendTriangle(b[3, i], t[3, i + 1], t[3, i]);
            }
            // Inner 4 walls (normals pointing INWARD into the hole!)
            // y = lo (+Y into hole)
            m.AppendTriangle(b[2, 1], b[1, 1], t[1, 1]);
            m.AppendTriangle(b[2, 1], t[1, 1], t[2, 1]);
            // y = hi (-Y into hole)
            m.AppendTriangle(b[1, 2], b[2, 2], t[2, 2]);
            m.AppendTriangle(b[1, 2], t[2, 2], t[1, 2]);
            // x = lo (+X into hole)
            m.AppendTriangle(b[1, 1], b[1, 2], t[1, 2]);
            m.AppendTriangle(b[1, 1], t[1, 2], t[1, 1]);
            // x = hi (-X into hole)
            m.AppendTriangle(b[2, 2], b[2, 1], t[2, 1]);
            m.AppendTriangle(b[2, 2], t[2, 1], t[2, 2]);
            return m;
        }
    }
}

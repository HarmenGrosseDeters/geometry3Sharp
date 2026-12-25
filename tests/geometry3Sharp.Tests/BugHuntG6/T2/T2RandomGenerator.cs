using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T2
{
    /// <summary>
    /// Deterministic seeded random case generator for Bug Hunt Wave T2
    /// (issue #3930 comment 8068949601 Step 3).
    /// Generates 2-4 solids with everyday sizes, touching faces, shared edges, thin walls,
    /// hollows, non-convex L-prisms, spheres, rotated frames, and UTM coordinates (x = 500000),
    /// plus damaged inputs and open cutting sheets for SolidBooleanPipeline (excluding C1).
    /// Procedural inputs only; net48-compatible; zero external files.
    /// </summary>
    public static class T2RandomGenerator
    {
        public sealed class SolidScene
        {
            public int Seed;
            public List<DMesh3> Solids = new List<DMesh3>();
            public bool HasTouchingFaces;
            public bool HasSharedEdges;
            public bool HasThinWall;
            public bool HasHollow;
            public bool IsRotated;
            public bool IsUtm;
            public double Scale = 1.0;
            public string Description = "";
        }

        public sealed class DamagedBooleanScene
        {
            public int Seed;
            public List<DMesh3> CleanSolids = new List<DMesh3>();
            public List<DMesh3> Inputs = new List<DMesh3>();
            public bool HasOpenSolidInput;
            public bool HasCuttingSheet;
            public bool HasShortSheet;
            public bool HasInvertedInput;
            public bool HasDoubledSidesInput;
            public bool HasThinInvertedResidue;
            public bool HasUnweldedSoup;
            public int SheetIndex = -1;
            public Vector3d SheetOrigin;
            public Vector3d SheetNormal;
            public string Description = "";
        }

        public sealed class PlaneCutScene
        {
            public int Seed;
            public DMesh3 Solid;
            public Vector3d PlaneOrigin;
            public Vector3d PlaneNormal;
            public bool PlaneCoplanarOrThroughFeature;
            public bool PlaneOutsideSolid;
            public bool HasHollow;
            public bool HasThinWall;
            public bool HasDoubledSides;
            public bool IsRotated;
            public bool IsUtm;
            public string Description = "";
        }

        public static DMesh3 CopyNoNormals(DMesh3 src)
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

        public static DMesh3 MakeBox(Vector3d min, Vector3d max, int subdiv = 2)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            var gen = new GridBox3Generator { Box = new Box3d(center, ext), EdgeVertices = subdiv };
            return CopyNoNormals(gen.Generate().MakeDMesh());
        }

        public static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVerts = 5)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts };
            DMesh3 m = CopyNoNormals(gen.Generate().MakeDMesh());
            foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) + center);
            return m;
        }

        public static DMesh3 MakeHollowBox(Vector3d min, Vector3d max, double wall, int subdiv = 2)
        {
            DMesh3 outer = MakeBox(min, max, subdiv);
            DMesh3 inner = MakeBox(min + new Vector3d(wall, wall, wall), max - new Vector3d(wall, wall, wall), subdiv);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        public static DMesh3 MakeLPrism(double w, double d, double notchW, double notchD, double h)
        {
            var poly = new[] {
                new Vector2d(0, 0), new Vector2d(w, 0), new Vector2d(w, d - notchD),
                new Vector2d(w - notchW, d - notchD), new Vector2d(w - notchW, d), new Vector2d(0, d)
            };
            var m = new DMesh3(false, false, false, false);
            int n = poly.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, h));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            int[,] tris = { { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 4 }, { 0, 4, 5 } };
            for (int i = 0; i < 4; ++i) {
                m.AppendTriangle(top[tris[i, 0]], top[tris[i, 1]], top[tris[i, 2]]);
                m.AppendTriangle(bot[tris[i, 0]], bot[tris[i, 2]], bot[tris[i, 1]]);
            }
            return m;
        }

        public static DMesh3 MakeRectSheet(Vector3d origin, Vector3d uDir, Vector3d vDir, double halfU, double halfV, int subdiv = 3)
        {
            var m = new DMesh3(false, false, false, false);
            int[,] vid = new int[subdiv, subdiv];
            for (int i = 0; i < subdiv; ++i) {
                double su = -halfU + 2.0 * halfU * i / (subdiv - 1);
                for (int j = 0; j < subdiv; ++j) {
                    double sv = -halfV + 2.0 * halfV * j / (subdiv - 1);
                    vid[i, j] = m.AppendVertex(origin + su * uDir + sv * vDir);
                }
            }
            for (int i = 0; i < subdiv - 1; ++i) {
                for (int j = 0; j < subdiv - 1; ++j) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            }
            return m;
        }

        public static DMesh3 Transform(DMesh3 src, Matrix3d rot, double scale, Vector3d shift)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, rot * (m.GetVertex(v) * scale) + shift);
            return m;
        }

        public static DMesh3 UnweldAll(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                int a = m.AppendVertex(src.GetVertex(tv.a));
                int b = m.AppendVertex(src.GetVertex(tv.b));
                int c = m.AppendVertex(src.GetVertex(tv.c));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        public static DMesh3 MakeDoubledSides(DMesh3 src)
        {
            var m = new DMesh3(src);
            DMesh3 rev = new DMesh3(src);
            rev.ReverseOrientation();
            MeshEditor.Append(m, rev);
            return m;
        }

        static Matrix3d RandomRot(Random rng, out string tag)
        {
            if (rng.NextDouble() < 0.55) {
                Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (axis.Length < 1e-4) axis = new Vector3d(1, 2, 3);
                double ang = 10.0 + 160.0 * rng.NextDouble();
                tag = string.Format(CultureInfo.InvariantCulture, "rot({0:F0}d)", ang);
                return Matrix3d.AxisAngleD(axis.Normalized, ang);
            }
            tag = "";
            return Matrix3d.Identity;
        }

        static Vector3d RandomShift(Random rng, out bool isUtm, out string tag)
        {
            int r = rng.Next(5);
            isUtm = false;
            if (r == 0) { isUtm = true; tag = "UTM(5e5)"; return new Vector3d(500000.0, 500000.0, 125.0); }
            if (r == 1) { tag = "shift(-1234)"; return new Vector3d(-1234.5, 4321.25, -80.0); }
            if (r == 2) { tag = "shift(1e4)"; return new Vector3d(10000.0, -20000.0, 400.0); }
            tag = "";
            return Vector3d.Zero;
        }

        static double RandomScale(Random rng)
        {
            int r = rng.Next(4);
            if (r == 1) return 0.25;
            if (r == 2) return 4.0;
            if (r == 3) return 16.0;
            return 1.0;
        }

        /// <summary>
        /// Builds a clean 2-to-4 solid scene with touching faces, shared edges, thin walls,
        /// hollows, non-convex L-prisms, spheres, rotated frames, and UTM coordinates (x = 500000).
        /// </summary>
        public static SolidScene BuildCleanSolidScene(int seed, int minSolids = 2, int maxSolids = 4)
        {
            var rng = new Random(seed);
            var sc = new SolidScene { Seed = seed };
            var tags = new List<string>();
            int family = rng.Next(9);

            switch (family) {
                case 0: // Coplanar overlapping & touching-face boxes (2-4 solids)
                {
                    sc.HasTouchingFaces = true;
                    sc.Solids.Add(MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2 + rng.Next(2)));
                    sc.Solids.Add(MakeBox(new Vector3d(2, 0, 0), new Vector3d(4, 2, 2), 2)); // exact shared face x=2!
                    if (maxSolids >= 3 && rng.NextDouble() < 0.7)
                        sc.Solids.Add(MakeBox(new Vector3d(1, 0, 0.5), new Vector3d(3, 2, 1.5), 2)); // coplanar y=0, y=2!
                    if (maxSolids >= 4 && rng.NextDouble() < 0.5)
                        sc.Solids.Add(MakeBox(new Vector3d(1.5, 1.0, 0), new Vector3d(2.5, 3.0, 2.0), 2)); // coplanar z=0, z=2!
                    tags.Add($"touchFace({sc.Solids.Count})");
                    break;
                }
                case 1: // Shared-edge / checkerboard boxes (pinch contact!) + overlapping 3rd solid
                {
                    sc.HasSharedEdges = true;
                    sc.Solids.Add(MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2));
                    sc.Solids.Add(MakeBox(new Vector3d(2, 2, 0), new Vector3d(4, 4, 2), 2)); // exact shared edge x=2,y=2!
                    if (maxSolids >= 3 && rng.NextDouble() < 0.75)
                        sc.Solids.Add(MakeBox(new Vector3d(0.8, 0.8, 0.2), new Vector3d(3.2, 3.2, 1.8), 2));
                    if (maxSolids >= 4 && rng.NextDouble() < 0.45)
                        sc.Solids.Add(MakeBox(new Vector3d(1.5, 1.5, -0.5), new Vector3d(2.5, 2.5, 2.5), 2));
                    tags.Add($"sharedEdge({sc.Solids.Count})");
                    break;
                }
                case 2: // Thin wall / thin plate piercing or touching bulk solids
                {
                    sc.HasThinWall = true;
                    double thick = 0.005 + 0.03 * rng.NextDouble();
                    sc.Solids.Add(MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2));
                    sc.Solids.Add(MakeBox(new Vector3d(-0.5, 0.3, 1.0), new Vector3d(2.5, 1.7, 1.0 + thick), 2));
                    if (maxSolids >= 3 && rng.NextDouble() < 0.65)
                        sc.Solids.Add(MakeBox(new Vector3d(0.9, -0.4, 0.2), new Vector3d(0.9 + thick, 2.4, 1.8), 2));
                    tags.Add(string.Format(CultureInfo.InvariantCulture, "thinWall(t={0:F3},n={1})", thick, sc.Solids.Count));
                    break;
                }
                case 3: // Hollow box + piercing / nested / touching solid(s)
                {
                    sc.HasHollow = true;
                    double wall = 0.25 + 0.35 * rng.NextDouble();
                    sc.Solids.Add(MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), wall, 2));
                    if (rng.NextDouble() < 0.5)
                        sc.Solids.Add(MakeBox(new Vector3d(1.0, 1.0, -0.5), new Vector3d(2.0, 2.0, 3.5), 2));
                    else
                        sc.Solids.Add(MakeBox(new Vector3d(0.6, 0.6, 0.6), new Vector3d(2.4, 2.4, 2.4), 2)); // touches or inside cavity!
                    if (maxSolids >= 3 && rng.NextDouble() < 0.6)
                        sc.Solids.Add(MakeSphere(new Vector3d(2.6, 1.5, 1.5), 1.0, 5));
                    tags.Add(string.Format(CultureInfo.InvariantCulture, "hollow(w={0:F2},n={1})", wall, sc.Solids.Count));
                    break;
                }
                case 4: // Non-convex L-prism + boxes (coplanar + overlapping)
                {
                    sc.HasTouchingFaces = true;
                    sc.Solids.Add(MakeLPrism(3.0, 3.0, 1.4, 1.4, 2.0));
                    sc.Solids.Add(MakeBox(new Vector3d(1.0, 1.0, 0.0), new Vector3d(3.2, 3.2, 2.0), 2)); // fills notch + overlaps, coplanar top/bottom!
                    if (maxSolids >= 3 && rng.NextDouble() < 0.6)
                        sc.Solids.Add(MakeBox(new Vector3d(0.4, 0.4, 0.5), new Vector3d(2.2, 2.2, 1.5), 2));
                    tags.Add($"Lprism+box({sc.Solids.Count})");
                    break;
                }
                case 5: // Sphere + boxes + 2nd sphere (curved-planar & curved-curved)
                {
                    sc.Solids.Add(MakeSphere(new Vector3d(0, 0, 0), 1.5, 5));
                    sc.Solids.Add(MakeBox(new Vector3d(0.5, -1.0, -1.0), new Vector3d(2.8, 1.0, 1.0), 2));
                    if (maxSolids >= 3 && rng.NextDouble() < 0.7)
                        sc.Solids.Add(MakeSphere(new Vector3d(1.5, 0.8, 0.2), 1.1, 5));
                    if (maxSolids >= 4 && rng.NextDouble() < 0.5)
                        sc.Solids.Add(MakeBox(new Vector3d(-0.6, -0.6, -2.0), new Vector3d(0.6, 0.6, 2.0), 2));
                    tags.Add($"sphereMix({sc.Solids.Count})");
                    break;
                }
                case 6: // 3-4 dense overlapping boxes (great for BatchUnion & ExactMeshPartition!)
                {
                    int n = Math.Min(maxSolids, Math.Max(minSolids, 3 + rng.Next(2)));
                    for (int i = 0; i < n; ++i) {
                        double ox = 0.6 * i + 0.3 * rng.NextDouble();
                        double oy = 0.4 * (i % 2) + 0.3 * rng.NextDouble();
                        double oz = 0.3 * ((i + 1) % 2);
                        sc.Solids.Add(MakeBox(new Vector3d(ox, oy, oz), new Vector3d(ox + 1.8, oy + 1.8, oz + 1.8), 2));
                    }
                    tags.Add($"denseBoxes({n})");
                    break;
                }
                case 7: // Multi-scale everyday parts: bulk box + tiny detached/overlapping box (<0.5% vol!)
                {
                    sc.Solids.Add(MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2));
                    if (rng.NextDouble() < 0.5)
                        sc.Solids.Add(MakeBox(new Vector3d(2.5, 0.2, 0.2), new Vector3d(2.75, 0.45, 0.45), 2)); // 0.195% vol!
                    else
                        sc.Solids.Add(MakeBox(new Vector3d(1.85, 0.5, 0.5), new Vector3d(2.15, 0.8, 0.8), 2)); // small nub!
                    if (maxSolids >= 3 && rng.NextDouble() < 0.5)
                        sc.Solids.Add(MakeBox(new Vector3d(-0.3, 0.5, 0.5), new Vector3d(0.5, 1.5, 1.5), 2));
                    tags.Add($"multiScale({sc.Solids.Count})");
                    break;
                }
                default: // Coplanar nested concentric boxes (cavity + core + touching outer)
                {
                    sc.HasTouchingFaces = true;
                    sc.HasHollow = true;
                    sc.Solids.Add(MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 2));
                    sc.Solids.Add(MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(2.5, 2.5, 2.5), 2));
                    if (maxSolids >= 3)
                        sc.Solids.Add(MakeBox(new Vector3d(1.0, 1.0, 0.0), new Vector3d(2.0, 2.0, 3.0), 2)); // coplanar z=0, z=3!
                    tags.Add($"nestedCoplanar({sc.Solids.Count})");
                    break;
                }
            }

            Matrix3d rot = RandomRot(rng, out string rtag);
            if (rtag != "") { sc.IsRotated = true; tags.Add(rtag); }
            double scale = RandomScale(rng);
            sc.Scale = scale;
            if (scale != 1.0) tags.Add(string.Format(CultureInfo.InvariantCulture, "s={0:G3}", scale));
            Vector3d shift = RandomShift(rng, out bool isUtm, out string stag);
            sc.IsUtm = isUtm;
            if (stag != "") tags.Add(stag);

            for (int i = 0; i < sc.Solids.Count; ++i)
                sc.Solids[i] = Transform(sc.Solids[i], rot, scale, shift);

            sc.Description = string.Join("+", tags);
            return sc;
        }

        /// <summary>
        /// Builds a damaged-input / cutting-sheet / doubled-sides scene for SolidBooleanPipeline
        /// (explicitly excluding C1: never creates 2 open parts with mixed orientation in one input).
        /// </summary>
        public static DamagedBooleanScene BuildDamagedPipelineScene(int seed)
        {
            var rng = new Random(seed);
            var ds = new DamagedBooleanScene { Seed = seed };
            var tags = new List<string>();
            int kind = rng.Next(7);

            DMesh3 cleanA = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 4);
            DMesh3 cleanB = MakeBox(new Vector3d(1, 0.2, 0.2), new Vector3d(3, 1.8, 1.8), 4);
            Matrix3d rot = RandomRot(rng, out string rtag);
            Vector3d shift = RandomShift(rng, out _, out string stag);
            double scale = rng.NextDouble() < 0.3 ? 4.0 : 1.0;

            switch (kind) {
                case 0: // Input 0 has a 1-2 tri planar hole (repaired by AutoRepair / RobustRepair)
                {
                    DMesh3 dmgA = new DMesh3(cleanA);
                    var topTris = dmgA.TriangleIndices().OrderByDescending(t => dmgA.GetTriCentroid(t).z).Take(1 + rng.Next(2)).ToList();
                    foreach (int t in topTris) dmgA.RemoveTriangle(t, true, false);
                    dmgA = new DMesh3(dmgA, true);
                    ds.CleanSolids.Add(cleanA); ds.CleanSolids.Add(cleanB);
                    ds.Inputs.Add(dmgA); ds.Inputs.Add(new DMesh3(cleanB));
                    ds.HasOpenSolidInput = true;
                    tags.Add($"openA({topTris.Count}tri)");
                    break;
                }
                case 1: // Unwelded STL soup (0 holes, all edges paired by position!)
                {
                    ds.CleanSolids.Add(cleanA); ds.CleanSolids.Add(cleanB);
                    ds.Inputs.Add(UnweldAll(cleanA)); ds.Inputs.Add(UnweldAll(cleanB));
                    ds.HasUnweldedSoup = true;
                    tags.Add("unweldedSoup");
                    break;
                }
                case 2: // Doubled-sides solid (every triangle stored both ways — renderer mesh!)
                {
                    ds.CleanSolids.Add(cleanA); ds.CleanSolids.Add(cleanB);
                    ds.Inputs.Add(MakeDoubledSides(cleanA)); ds.Inputs.Add(new DMesh3(cleanB));
                    ds.HasDoubledSidesInput = true;
                    tags.Add("doubledSidesA");
                    break;
                }
                case 3: // Through-cutting open sheet (Difference tool)
                {
                    Vector3d o = new Vector3d(1.0, 1.0, 1.0);
                    Vector3d n = Vector3d.AxisX;
                    DMesh3 sheet = MakeRectSheet(o, Vector3d.AxisY, Vector3d.AxisZ, 2.0, 2.0, 4);
                    // Sheet normal is u x v = Y x Z = +X (behind sheet is x < 1 removed, wait: check normal sign!)
                    ds.CleanSolids.Add(cleanA);
                    ds.Inputs.Add(new DMesh3(cleanA));
                    ds.Inputs.Add(sheet);
                    ds.HasCuttingSheet = true;
                    ds.SheetIndex = 1;
                    ds.SheetOrigin = o;
                    ds.SheetNormal = n;
                    tags.Add("throughSheet");
                    break;
                }
                case 4: // Short open cutting sheet (stops 1.5% short of one face -> SheetExtension!)
                {
                    Vector3d o = new Vector3d(1.0, 1.0, 1.0);
                    Vector3d n = Vector3d.AxisX;
                    // Box spans y,z in [0,2]; sheet spans y in [-0.5, 1.96], z in [-0.5, 2.5] -> 0.04 short of y=2 (1.3% of sheet diag)!
                    DMesh3 sheet = MakeRectSheet(new Vector3d(1.0, 0.73, 1.0), Vector3d.AxisY, Vector3d.AxisZ, 1.23, 1.5, 4);
                    ds.CleanSolids.Add(cleanA);
                    ds.Inputs.Add(new DMesh3(cleanA));
                    ds.Inputs.Add(sheet);
                    ds.HasCuttingSheet = true;
                    ds.HasShortSheet = true;
                    ds.SheetIndex = 1;
                    ds.SheetOrigin = o;
                    ds.SheetNormal = n;
                    tags.Add("shortSheet(1.3%)");
                    break;
                }
                case 5: // Inverted closed input B (tests AllowInsideOutInputs / Orientation=ByNesting / Refusal)
                {
                    DMesh3 invB = new DMesh3(cleanB);
                    invB.ReverseOrientation();
                    ds.CleanSolids.Add(cleanA); ds.CleanSolids.Add(cleanB);
                    ds.Inputs.Add(new DMesh3(cleanA)); ds.Inputs.Add(invB);
                    ds.HasInvertedInput = true;
                    tags.Add("invertedB");
                    break;
                }
                default: // Thin inside-out residue flake beside closed solid A (tests DroppedInsideOutComponents!)
                {
                    DMesh3 withFlake = new DMesh3(cleanA);
                    DMesh3 flake = MakeBox(new Vector3d(3.5, 0.5, 0.5), new Vector3d(4.5, 1.5, 0.5 + 1e-6), 2);
                    flake.ReverseOrientation(); // thinness 2|V|/A = 1e-6 < 1e-5 * extent (~1.414)
                    MeshEditor.Append(withFlake, flake);
                    ds.CleanSolids.Add(cleanA); ds.CleanSolids.Add(cleanB);
                    ds.Inputs.Add(withFlake); ds.Inputs.Add(new DMesh3(cleanB));
                    ds.HasThinInvertedResidue = true;
                    tags.Add("thinInvFlake");
                    break;
                }
            }

            for (int i = 0; i < ds.CleanSolids.Count; ++i)
                ds.CleanSolids[i] = Transform(ds.CleanSolids[i], rot, scale, shift);
            for (int i = 0; i < ds.Inputs.Count; ++i)
                ds.Inputs[i] = Transform(ds.Inputs[i], rot, scale, shift);
            if (ds.HasCuttingSheet) {
                ds.SheetOrigin = rot * (ds.SheetOrigin * scale) + shift;
                ds.SheetNormal = (rot * ds.SheetNormal).Normalized;
            }
            if (rtag != "") tags.Add(rtag);
            if (stag != "") tags.Add(stag);
            ds.Description = string.Join("+", tags);
            return ds;
        }

        /// <summary>
        /// Builds a plane-cut scene for SolidPlaneCut / MeshPlaneCut (single, multi-part, hollow,
        /// thin wall, L-prism, doubled-sides; generic, coplanar/vertex-passing, near-coplanar, outside planes;
        /// rotated and UTM x = 500000).
        /// </summary>
        public static PlaneCutScene BuildPlaneCutScene(int seed)
        {
            var rng = new Random(seed);
            var ps = new PlaneCutScene { Seed = seed };
            var tags = new List<string>();
            int shape = rng.Next(6);

            DMesh3 solid;
            switch (shape) {
                case 0:
                    solid = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 3);
                    tags.Add("box");
                    break;
                case 1:
                    ps.HasHollow = true;
                    solid = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 0.5, 2);
                    tags.Add("hollowBox");
                    break;
                case 2:
                    solid = MakeLPrism(3.0, 3.0, 1.4, 1.4, 2.0);
                    tags.Add("Lprism");
                    break;
                case 3:
                    ps.HasThinWall = true;
                    solid = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    MeshEditor.Append(solid, MakeBox(new Vector3d(2.5, 0.2, 0.2), new Vector3d(2.5 + 0.02, 1.8, 1.8), 2));
                    tags.Add("box+thinPlate");
                    break;
                case 4:
                    solid = MakeSphere(new Vector3d(1, 1, 1), 1.3, 5);
                    tags.Add("sphere");
                    break;
                default:
                    // Two touching boxes (shared edge or shared face)
                    solid = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    MeshEditor.Append(solid, MakeBox(new Vector3d(2, 2, 0), new Vector3d(4, 4, 2), 2));
                    tags.Add("2touchBoxes");
                    break;
            }

            if (rng.NextDouble() < 0.12 && !ps.HasHollow) {
                solid = MakeDoubledSides(solid);
                ps.HasDoubledSides = true;
                tags.Add("doubledSides");
            }

            var (lo, hi, diag) = T2IndependentOracle.Bounds(solid);
            Vector3d cen = 0.5 * (lo + hi);
            int pkind = rng.Next(5);
            Vector3d origin, normal;
            switch (pkind) {
                case 0: // Generic oblique plane through center
                    origin = cen + new Vector3d((rng.NextDouble() - 0.5) * 0.4, (rng.NextDouble() - 0.5) * 0.4, (rng.NextDouble() - 0.5) * 0.4);
                    normal = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    if (normal.Length < 1e-3) normal = new Vector3d(1, 2, 3);
                    normal.Normalize();
                    tags.Add("oblique");
                    break;
                case 1: // Plane passing EXACTLY through vertices/face (coplanar/edge!)
                    ps.PlaneCoplanarOrThroughFeature = true;
                    origin = rng.NextDouble() < 0.5 ? new Vector3d(2.0, 1.0, 1.0) : new Vector3d(1.0, 1.0, 1.0);
                    normal = rng.NextDouble() < 0.5 ? Vector3d.AxisX : new Vector3d(1, 1, 0).Normalized;
                    tags.Add("onFeature");
                    break;
                case 2: // Grazing plane 1e-5 * diag off a face/vertex!
                    ps.PlaneCoplanarOrThroughFeature = true;
                    origin = new Vector3d(lo.x + 1e-5 * diag, cen.y, cen.z);
                    normal = Vector3d.AxisX;
                    tags.Add("grazing1e-5");
                    break;
                case 3: // Plane strictly outside solid (one half MUST be empty!)
                    ps.PlaneOutsideSolid = true;
                    origin = hi + new Vector3d(1.0, 0, 0);
                    normal = rng.NextDouble() < 0.5 ? Vector3d.AxisX : -Vector3d.AxisX;
                    tags.Add("outside");
                    break;
                default: // Axis-aligned plane with non-unit normal length (tests normalization!)
                    origin = cen + new Vector3d(0.3 * (hi.x - lo.x) * (rng.NextDouble() - 0.5), 0, 0);
                    double nscale = rng.NextDouble() < 0.5 ? 50.0 : 0.02;
                    normal = Vector3d.AxisX * nscale;
                    tags.Add($"nonUnitN({nscale})");
                    break;
            }

            Matrix3d rot = RandomRot(rng, out string rtag);
            if (rtag != "") { ps.IsRotated = true; tags.Add(rtag); }
            double scale = RandomScale(rng);
            Vector3d shift = RandomShift(rng, out bool isUtm, out string stag);
            ps.IsUtm = isUtm;
            if (stag != "") tags.Add(stag);

            ps.Solid = Transform(solid, rot, scale, shift);
            ps.PlaneOrigin = rot * (origin * scale) + shift;
            ps.PlaneNormal = rot * normal; // preserve non-unit length when testing non-unit normals!
            ps.Description = string.Join("+", tags);
            return ps;
        }
    }
}

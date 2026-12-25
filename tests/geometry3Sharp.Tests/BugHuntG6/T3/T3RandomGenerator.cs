using System;
using System.Collections.Generic;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T3
{
    /// <summary>
    /// Deterministic seeded procedural mesh generator for Bug Hunt Wave T3.
    /// Produces everyday and hard meshes covering: 1-4 parts, thin walls, sharp edges/wedges,
    /// L-brackets, needle triangles, flat areas with many triangles, open meshes (1 and 2 holes),
    /// borders between triangle groups, UV seams, smooth normals/colors/UVs, odd-angle rotations,
    /// and large UTM coordinates (x = 500000).
    /// </summary>
    public static class T3RandomGenerator
    {
        public enum ShapeKind
        {
            SubdividedBox = 0,
            ThinPlate = 1,
            HollowThinShell = 2,
            MultiPartSolid = 3,
            SharpWedgeBlade = 4,
            LBracketSharp = 5,
            NeedleTriangleBox = 6,
            FlatDenseFaceBox = 7,
            SmoothSphere = 8,
            TorusGenus1 = 9,
            OpenSheetGrid = 10,
            OpenAnnulusTwoHoles = 11,
            OpenTubeUVSeam = 12,
            ClosedCylinderWithCaps = 13
        }

        public const int ShapeKindCount = 14;

        public sealed class GeneratedCase
        {
            public int Seed;
            public ShapeKind Kind;
            public string Desc;
            public DMesh3 Mesh;
            public bool IsClosed;
            public bool HasGroups;
            public bool HasNormals;
            public bool HasColors;
            public bool HasUVs;
            public bool HasUVSeam;
            public bool IsUTM;
            public bool IsRotated;
            public double Scale;
            public double ApproxEdgeLen;
            public Vector3d BoundsMin;
            public Vector3d BoundsMax;
            public double Diag;
            public int ExpectedComponents;
            public int ExpectedBoundaryLoops;
            public List<Vector3d> PinnedCandidatePositions = new List<Vector3d>();
        }

        public static GeneratedCase Generate(int seed, ShapeKind? forceKind = null, bool? forceClosed = null, bool? forceAttributes = null, bool? forceUTM = null)
        {
            var rng = new Random(seed);
            ShapeKind kind;
            if (forceKind.HasValue) {
                kind = forceKind.Value;
            } else if (forceClosed == true) {
                // Closed kinds: 0..9, 13
                int[] closedKinds = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 13 };
                kind = (ShapeKind)closedKinds[rng.Next(closedKinds.Length)];
            } else if (forceClosed == false) {
                int[] openKinds = { 10, 11, 12 };
                kind = (ShapeKind)openKinds[rng.Next(openKinds.Length)];
            } else {
                kind = (ShapeKind)rng.Next(ShapeKindCount);
            }

            bool wantAttrs = forceAttributes.HasValue ? forceAttributes.Value : (rng.NextDouble() < 0.60);
            bool wantUVSeam = wantAttrs && (kind == ShapeKind.OpenTubeUVSeam || kind == ShapeKind.ClosedCylinderWithCaps || rng.NextDouble() < 0.35);
            bool wantRotate = rng.NextDouble() < 0.70;
            bool wantUTM = forceUTM.HasValue ? forceUTM.Value : (rng.NextDouble() < 0.25);
            double scale = 0.6 + rng.NextDouble() * 4.4;

            DMesh3 m;
            bool isClosed = true;
            int expComps = 1;
            int expLoops = 0;
            string detail = "";

            switch (kind) {
                case ShapeKind.SubdividedBox: {
                    int div = 3 + rng.Next(4); // 3..6
                    double sx = 1.0 + rng.NextDouble() * 2.0;
                    double sy = 1.0 + rng.NextDouble() * 2.0;
                    double sz = 1.0 + rng.NextDouble() * 2.0;
                    m = MakeGridBox(Vector3d.Zero, new Vector3d(sx, sy, sz), div);
                    detail = $"div={div}";
                    break;
                }
                case ShapeKind.ThinPlate: {
                    double aspect = 12.0 + rng.NextDouble() * 23.0; // 12..35
                    double w = 3.0 + rng.NextDouble() * 2.0;
                    double h = 2.0 + rng.NextDouble() * 2.0;
                    double t = Math.Max(w, h) / aspect;
                    int div = 3 + rng.Next(4);
                    m = MakeGridBox(Vector3d.Zero, new Vector3d(w, h, t), div);
                    detail = $"aspect={aspect:F1},div={div}";
                    break;
                }
                case ShapeKind.HollowThinShell: {
                    double outer = 2.5 + rng.NextDouble() * 1.5;
                    double wallFrac = 0.06 + rng.NextDouble() * 0.10;
                    double wall = outer * wallFrac;
                    int div = 3 + rng.Next(2);
                    m = MakeGridBox(Vector3d.Zero, new Vector3d(outer, outer, outer), div);
                    DMesh3 inner = MakeGridBox(new Vector3d(wall, wall, wall), new Vector3d(outer - wall, outer - wall, outer - wall), div);
                    inner.ReverseOrientation();
                    MeshEditor.Append(m, inner);
                    expComps = 2;
                    detail = $"wallFrac={wallFrac:F2},div={div}";
                    break;
                }
                case ShapeKind.MultiPartSolid: {
                    int parts = 2 + rng.Next(3); // 2..4 parts
                    m = new DMesh3(false, false, false, true);
                    double cursorX = 0.0;
                    for (int p = 0; p < parts; ++p) {
                        double ps = (p == 0) ? 2.0 : (0.35 + rng.NextDouble() * 1.4);
                        DMesh3 part;
                        int ptype = rng.Next(3);
                        if (ptype == 0) {
                            part = MakeGridBox(new Vector3d(cursorX, 0, 0), new Vector3d(cursorX + ps, ps, ps * (0.4 + rng.NextDouble() * 0.8)), 2 + rng.Next(3));
                        } else if (ptype == 1) {
                            var sg = new Sphere3Generator_NormalizedCube { Radius = 0.5 * ps, EdgeVertices = 4 + rng.Next(3) };
                            sg.Generate();
                            part = sg.MakeDMesh();
                            MeshTransforms.Translate(part, new Vector3d(cursorX + 0.5 * ps, 0.5 * ps, 0.5 * ps));
                        } else {
                            part = MakePrismWedge(ps, ps, ps * 0.5, 2 + rng.Next(2));
                            MeshTransforms.Translate(part, new Vector3d(cursorX, 0, 0));
                        }
                        part.EnableTriangleGroups(p + 1);
                        foreach (int tid in part.TriangleIndices()) part.SetTriangleGroup(tid, p + 1);
                        MeshEditor.Append(m, part);
                        cursorX += ps + 0.15 + rng.NextDouble() * 0.6;
                    }
                    expComps = parts;
                    detail = $"parts={parts}";
                    break;
                }
                case ShapeKind.SharpWedgeBlade: {
                    double len = 2.0 + rng.NextDouble() * 2.0;
                    double wid = 1.5 + rng.NextDouble() * 1.5;
                    double hgt = 0.25 + rng.NextDouble() * 0.6; // sharp acute tip
                    int div = 3 + rng.Next(3);
                    m = MakePrismWedge(len, wid, hgt, div);
                    detail = $"h={hgt:F2},div={div}";
                    break;
                }
                case ShapeKind.LBracketSharp: {
                    int div = 2 + rng.Next(3);
                    m = MakeLBracket(2.5, 2.5, 0.8, 0.8, 1.2, div);
                    detail = $"div={div}";
                    break;
                }
                case ShapeKind.NeedleTriangleBox: {
                    int div = 4 + rng.Next(3);
                    double ratio = 25.0 + rng.NextDouble() * 90.0; // needle stretch ratio
                    m = MakeNeedleBox(2.5, 2.0, 1.5, div, ratio);
                    detail = $"needleRatio={ratio:F0},div={div}";
                    break;
                }
                case ShapeKind.FlatDenseFaceBox: {
                    int denseN = 8 + rng.Next(5); // 8..12 on top/bottom => hundreds of coplanar flat tris
                    m = MakeDenseFlatBox(3.0, 3.0, 1.0, denseN);
                    detail = $"denseN={denseN}";
                    break;
                }
                case ShapeKind.SmoothSphere: {
                    int ev = 5 + rng.Next(5); // 5..9
                    var sg = new Sphere3Generator_NormalizedCube { Radius = 1.2, EdgeVertices = ev };
                    sg.Generate();
                    m = sg.MakeDMesh();
                    detail = $"ev={ev}";
                    break;
                }
                case ShapeKind.TorusGenus1: {
                    int nMaj = 14 + rng.Next(8);
                    int nMin = 10 + rng.Next(6);
                    double rMin = 0.28 + rng.NextDouble() * 0.25;
                    m = T3CheckerCalibrationTests.MakeTorus(1.3, rMin, nMaj, nMin);
                    detail = $"nMaj={nMaj},nMin={nMin},rMin={rMin:F2}";
                    break;
                }
                case ShapeKind.OpenSheetGrid: {
                    int nx = 5 + rng.Next(6);
                    int ny = 5 + rng.Next(6);
                    bool curved = rng.NextDouble() < 0.55;
                    bool needle = rng.NextDouble() < 0.30;
                    m = MakeOpenSheet(3.0, 2.5, nx, ny, curved, needle);
                    isClosed = false;
                    expLoops = 1;
                    detail = $"nx={nx},ny={ny},curved={curved},needle={needle}";
                    break;
                }
                case ShapeKind.OpenAnnulusTwoHoles: {
                    int ringDiv = 3 + rng.Next(4);
                    double innerR = 0.4 + rng.NextDouble() * 0.6;
                    m = T3CheckerCalibrationTests.MakeOpenSquareWithHole(3.6, innerR * 2.0, ringDiv);
                    isClosed = false;
                    expLoops = 2;
                    detail = $"ringDiv={ringDiv},hole={innerR * 2:F2}";
                    break;
                }
                case ShapeKind.OpenTubeUVSeam: {
                    int nCirc = 14 + rng.Next(10);
                    int nH = 4 + rng.Next(5);
                    m = MakeOpenCylinder(1.0, 2.5, nCirc, nH);
                    isClosed = false;
                    expLoops = 2;
                    detail = $"nCirc={nCirc},nH={nH}";
                    break;
                }
                case ShapeKind.ClosedCylinderWithCaps:
                default: {
                    int nCirc = 14 + rng.Next(10);
                    int nH = 3 + rng.Next(4);
                    m = MakeClosedCylinder(1.0, 2.4, nCirc, nH);
                    isClosed = true;
                    expLoops = 0;
                    detail = $"nCirc={nCirc},nH={nH}";
                    break;
                }
            }

            // Apply scale
            MeshTransforms.Scale(m, scale);

            // Attach attributes BEFORE rotation/translation or AFTER?
            // Attach face/region triangle groups first (in canonical frame so borders are crisp)
            bool hasGroups = wantAttrs || kind == ShapeKind.MultiPartSolid || rng.NextDouble() < 0.5;
            if (hasGroups && kind != ShapeKind.MultiPartSolid) {
                AssignSpatialFaceGroups(m, kind);
            }

            // Apply odd-angle 3D rotation
            if (wantRotate) {
                Vector3d axis = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                if (axis.LengthSquared < 1e-6) axis = new Vector3d(0.37, 0.71, -0.59);
                axis.Normalize();
                double angleDeg = 13.7 + rng.NextDouble() * 331.4; // deliberately odd angle
                Quaterniond q = new Quaterniond(axis, angleDeg);
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, q * m.GetVertex(vid));
            }

            // Apply translation (UTM x = 500000 or moderate offset)
            Vector3d shift = wantUTM
                ? new Vector3d(500000.0 + (rng.NextDouble() - 0.5) * 100.0, -40000.0 + rng.NextDouble() * 200.0, 1200.0 + rng.NextDouble() * 50.0)
                : new Vector3d((rng.NextDouble() - 0.5) * 20.0, (rng.NextDouble() - 0.5) * 20.0, (rng.NextDouble() - 0.5) * 20.0);
            MeshTransforms.Translate(m, shift);

            AxisAlignedBox3d bounds = m.CachedBounds;
            Vector3d bmin = bounds.Min, bmax = bounds.Max;
            Vector3d ext = bmax - bmin;
            double diag = ext.Length;

            // Attach smooth normals, colors, UVs AFTER transform so colors/UVs are smooth world-space functions
            bool hasNormals = false, hasColors = false, hasUVs = false;
            if (wantAttrs) {
                hasNormals = true;
                hasColors = true;
                hasUVs = true;
                AttachSmoothAttributes(m, bmin, bmax, wantUVSeam);
            }

            // Estimate median/average edge length
            double sumE = 0; int cntE = 0;
            foreach (int eid in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(eid);
                sumE += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
                cntE++;
            }
            double avgE = cntE > 0 ? sumE / cntE : Math.Max(1e-3, diag * 0.1);

            var gc = new GeneratedCase {
                Seed = seed,
                Kind = kind,
                Desc = $"{kind}({detail},tris={m.TriangleCount},rot={wantRotate},utm={wantUTM},attr={wantAttrs},seam={wantUVSeam})",
                Mesh = m,
                IsClosed = isClosed,
                HasGroups = m.HasTriangleGroups,
                HasNormals = hasNormals,
                HasColors = hasColors,
                HasUVs = hasUVs,
                HasUVSeam = wantUVSeam,
                IsUTM = wantUTM,
                IsRotated = wantRotate,
                Scale = scale,
                ApproxEdgeLen = avgE,
                BoundsMin = bmin,
                BoundsMax = bmax,
                Diag = diag,
                ExpectedComponents = expComps,
                ExpectedBoundaryLoops = expLoops
            };

            // Pick a few extremal/corner vertices as pinned candidates
            int vMinX = -1, vMaxX = -1;
            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                if (p.x < minX) { minX = p.x; vMinX = vid; }
                if (p.x > maxX) { maxX = p.x; vMaxX = vid; }
            }
            if (vMinX >= 0) gc.PinnedCandidatePositions.Add(m.GetVertex(vMinX));
            if (vMaxX >= 0 && vMaxX != vMinX) gc.PinnedCandidatePositions.Add(m.GetVertex(vMaxX));

            return gc;
        }

        static DMesh3 MakeGridBox(Vector3d lo, Vector3d hi, int div)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(0.5 * (lo + hi), 0.5 * (hi - lo)),
                EdgeVertices = div + 1,
                NoSharedVertices = false
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakePrismWedge(double len, double wid, double hgt, int div)
        {
            // Closed triangular prism (sharp wedge) extruded along X in [0,len], cross-section in YZ:
            // (0,0) -> (wid,0) -> (wid,hgt) with subdivided grid on each face
            // Build via exact topological grid box then collapse one edge face? Better: direct triangulated prism!
            var m = new DMesh3(false, false, false, false);
            int nx = Math.Max(2, div);
            int ny = Math.Max(2, div);
            // Actually use simple exact closed triangulated wedge with subdivided length & slant:
            // Vertices on cross-section triangle boundary: bottom (y=0..wid, z=0), back (y=wid, z=0..hgt), slant (y=wid..0, z=hgt..0)
            int nB = ny, nK = Math.Max(1, div / 2), nS = ny;
            var ringPts = new List<Vector2d>();
            for (int i = 0; i < nB; ++i) ringPts.Add(new Vector2d(wid * i / nB, 0.0));
            for (int i = 0; i < nK; ++i) ringPts.Add(new Vector2d(wid, hgt * i / nK));
            for (int i = 0; i < nS; ++i) {
                double t = (double)i / nS;
                ringPts.Add(new Vector2d(wid * (1.0 - t), hgt * (1.0 - t)));
            }
            int P = ringPts.Count;
            var grid = new int[nx + 1, P];
            for (int ix = 0; ix <= nx; ++ix) {
                double x = len * ix / nx;
                for (int j = 0; j < P; ++j)
                    grid[ix, j] = m.AppendVertex(new Vector3d(x, ringPts[j].x, ringPts[j].y));
            }
            // Side quads (outward normal: cross-section is CCW in YZ looking from +X, wait: (wid,0)-(0,0)=(+y), (wid,hgt)-(wid,0)=(+z), +y x +z = +x -> CCW from +X!)
            // For ring going j -> j+1 in CCW when viewed from +X, as x increases ix -> ix+1, outward normal is (p(ix,j+1)-p(ix,j)) x (p(ix+1,j)-p(ix,j))
            // Wait: (+y) x (+x) = -z (OUTWARD on bottom face z=0!). Let's verify: (v00, v01, v11) has (v01-v00)=(+y), (v11-v00)=(+x,+y), cross = (+y)x(+x) = -z! Outward!
            for (int ix = 0; ix < nx; ++ix) {
                for (int j = 0; j < P; ++j) {
                    int jn = (j + 1) % P;
                    int a = grid[ix, j], b = grid[ix, jn], c = grid[ix + 1, jn], d = grid[ix + 1, j];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            // Cap at x = 0 (outward -X -> CW from +X -> fan reversed: center, j+1, j)
            int c0 = m.AppendVertex(new Vector3d(0.0, wid * 0.65, hgt * 0.25));
            for (int j = 0; j < P; ++j) {
                int jn = (j + 1) % P;
                m.AppendTriangle(c0, grid[0, jn], grid[0, j]);
            }
            // Cap at x = len (outward +X -> CCW from +X -> center, j, j+1)
            int c1 = m.AppendVertex(new Vector3d(len, wid * 0.65, hgt * 0.25));
            for (int j = 0; j < P; ++j) {
                int jn = (j + 1) % P;
                m.AppendTriangle(c1, grid[nx, j], grid[nx, jn]);
            }
            return m;
        }

        static DMesh3 MakeLBracket(double sx, double sy, double armX, double armY, double sz, int div)
        {
            // Clean manifold voxel-grid L-bracket extruded in Z with 3x3-1 = 3 cells (bottom-left, bottom-right, top-left)
            // Build on an exact 3D lattice grid of cells (2*div x 2*div x div) skipping top-right quadrant (ix >= div && iy >= div)!
            int nx = 2 * div, ny = 2 * div, nz = Math.Max(2, div);
            bool[,,] occ = new bool[nx, ny, nz];
            for (int x = 0; x < nx; ++x)
                for (int y = 0; y < ny; ++y)
                    for (int z = 0; z < nz; ++z)
                        occ[x, y, z] = !(x >= div && y >= div);

            double[] xs = new double[nx + 1];
            double[] ys = new double[ny + 1];
            double[] zs = new double[nz + 1];
            for (int i = 0; i <= div; ++i) { xs[i] = armX * i / div; ys[i] = armY * i / div; }
            for (int i = div; i <= nx; ++i) { xs[i] = armX + (sx - armX) * (i - div) / div; ys[i] = armY + (sy - armY) * (i - div) / div; }
            for (int i = 0; i <= nz; ++i) zs[i] = sz * i / nz;

            var m = new DMesh3(false, false, false, false);
            var vmap = new Dictionary<long, int>();
            Func<int, int, int, int> getV = (ix, iy, iz) => {
                long k = ((long)ix << 40) | ((long)iy << 20) | (long)iz;
                int id;
                if (!vmap.TryGetValue(k, out id)) {
                    id = m.AppendVertex(new Vector3d(xs[ix], ys[iy], zs[iz]));
                    vmap[k] = id;
                }
                return id;
            };
            Action<int, int, int, int> addQuad = (a, b, c, d) => {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            };

            for (int x = 0; x < nx; ++x) {
                for (int y = 0; y < ny; ++y) {
                    for (int z = 0; z < nz; ++z) {
                        if (!occ[x, y, z]) continue;
                        if (x == 0 || !occ[x - 1, y, z])
                            addQuad(getV(x, y, z), getV(x, y, z + 1), getV(x, y + 1, z + 1), getV(x, y + 1, z));
                        if (x == nx - 1 || !occ[x + 1, y, z])
                            addQuad(getV(x + 1, y, z), getV(x + 1, y + 1, z), getV(x + 1, y + 1, z + 1), getV(x + 1, y, z + 1));
                        if (y == 0 || !occ[x, y - 1, z])
                            addQuad(getV(x, y, z), getV(x + 1, y, z), getV(x + 1, y, z + 1), getV(x, y, z + 1));
                        if (y == ny - 1 || !occ[x, y + 1, z])
                            addQuad(getV(x, y + 1, z), getV(x, y + 1, z + 1), getV(x + 1, y + 1, z + 1), getV(x + 1, y + 1, z));
                        if (z == 0 || !occ[x, y, z - 1])
                            addQuad(getV(x, y, z), getV(x, y + 1, z), getV(x + 1, y + 1, z), getV(x + 1, y, z));
                        if (z == nz - 1 || !occ[x, y, z + 1])
                            addQuad(getV(x, y, z + 1), getV(x + 1, y, z + 1), getV(x + 1, y + 1, z + 1), getV(x, y + 1, z + 1));
                    }
                }
            }
            return m;
        }

        static DMesh3 MakeNeedleBox(double sx, double sy, double sz, int div, double needleRatio)
        {
            // Start with clean grid box [0,sx]x[0,sy]x[0,sz], then nonlinearly bunch X grid planes near x = 0.5*sx
            // to create true high-aspect-ratio needle triangles (without changing box geometry or creating zero-area tris)
            DMesh3 m = MakeGridBox(Vector3d.Zero, new Vector3d(sx, sy, sz), div);
            double narrow = (sx / div) / Math.Max(5.0, needleRatio);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                double u = p.x / sx; // in [0,1]
                if (u > 1e-6 && u < 1.0 - 1e-6) {
                    // Cluster interior X slices tightly near 0.5 * sx -> creates skinny strips & needles
                    double centered = (u - 0.5) * 2.0; // in (-1, 1)
                    double newX = 0.5 * sx + centered * narrow * div * 0.5;
                    m.SetVertex(vid, new Vector3d(newX, p.y, p.z));
                }
            }
            return m;
        }

        static DMesh3 MakeDenseFlatBox(double sx, double sy, double sz, int denseN)
        {
            // GridBox with denseN divisions -> many coplanar flat triangles on every face
            return MakeGridBox(Vector3d.Zero, new Vector3d(sx, sy, sz), denseN);
        }

        static DMesh3 MakeOpenSheet(double sx, double sy, int nx, int ny, bool curved, bool needle)
        {
            var m = new DMesh3(false, false, false, false);
            var vid = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double u = (double)i / nx;
                if (needle && i > 0 && i < nx) u = 0.5 + (u - 0.5) * 0.04;
                for (int j = 0; j <= ny; ++j) {
                    double v = (double)j / ny;
                    double x = u * sx;
                    double y = v * sy;
                    double z = curved ? 0.35 * Math.Sin(Math.PI * u) * Math.Cos(Math.PI * v) : 0.0;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        static DMesh3 MakeOpenCylinder(double r, double h, int nCirc, int nH)
        {
            var m = new DMesh3(false, false, false, false);
            var vid = new int[nH + 1, nCirc];
            for (int ih = 0; ih <= nH; ++ih) {
                double z = h * ih / nH;
                for (int ic = 0; ic < nCirc; ++ic) {
                    double a = 2.0 * Math.PI * ic / nCirc;
                    vid[ih, ic] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
                }
            }
            for (int ih = 0; ih < nH; ++ih) {
                for (int ic = 0; ic < nCirc; ++ic) {
                    int icn = (ic + 1) % nCirc;
                    int v00 = vid[ih, ic], v10 = vid[ih, icn], v11 = vid[ih + 1, icn], v01 = vid[ih + 1, ic];
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }
            }
            return m;
        }

        static DMesh3 MakeClosedCylinder(double r, double h, int nCirc, int nH)
        {
            DMesh3 m = MakeOpenCylinder(r, h, nCirc, nH);
            // Bottom ring vertices are 0..nCirc-1, top ring are nH*nCirc .. (nH+1)*nCirc-1
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, h));
            int topOff = nH * nCirc;
            for (int ic = 0; ic < nCirc; ++ic) {
                int icn = (ic + 1) % nCirc;
                m.AppendTriangle(cBot, icn, ic);
                m.AppendTriangle(cTop, topOff + ic, topOff + icn);
            }
            return m;
        }

        static void AssignSpatialFaceGroups(DMesh3 m, ShapeKind kind)
        {
            m.EnableTriangleGroups(1);
            AxisAlignedBox3d b = m.CachedBounds;
            Vector3d c = b.Center;
            foreach (int tid in m.TriangleIndices()) {
                Vector3d n = m.GetTriNormal(tid);
                Vector3d tc = m.GetTriCentroid(tid);
                int g;
                if (kind == ShapeKind.SmoothSphere || kind == ShapeKind.TorusGenus1) {
                    g = (tc.z >= c.z ? 1 : 2) + (tc.x >= c.x ? 0 : 2); // 4 quadrant groups
                } else if (kind == ShapeKind.OpenSheetGrid || kind == ShapeKind.OpenAnnulusTwoHoles) {
                    g = (tc.x >= c.x ? 1 : 2);
                } else if (kind == ShapeKind.OpenTubeUVSeam || kind == ShapeKind.ClosedCylinderWithCaps) {
                    if (Math.Abs(n.z) > 0.7) g = n.z > 0 ? 1 : 2;
                    else g = (tc.z >= c.z) ? 3 : 4;
                } else {
                    double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
                    if (ax >= ay && ax >= az) g = n.x >= 0 ? 1 : 2;
                    else if (ay >= az) g = n.y >= 0 ? 3 : 4;
                    else g = n.z >= 0 ? 5 : 6;
                }
                m.SetTriangleGroup(tid, g);
            }
        }

        static void AttachSmoothAttributes(DMesh3 m, Vector3d lo, Vector3d hi, bool uvSeam)
        {
            MeshNormals.QuickCompute(m);
            m.EnableVertexColors(Vector3f.Zero);
            m.EnableVertexUVs(Vector2f.Zero);
            Vector3d ext = hi - lo;
            double ex = Math.Max(1e-9, ext.x), ey = Math.Max(1e-9, ext.y), ez = Math.Max(1e-9, ext.z);
            double cx = 0.5 * (lo.x + hi.x);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                float r = (float)Math.Max(0, Math.Min(1, (p.x - lo.x) / ex));
                float g = (float)Math.Max(0, Math.Min(1, (p.y - lo.y) / ey));
                float b = (float)Math.Max(0, Math.Min(1, (p.z - lo.z) / ez));
                m.SetVertexColor(vid, new Vector3f(r, g, b));
                if (uvSeam) {
                    // Explicit UV discontinuity seam across plane x = cx
                    if (p.x < cx)
                        m.SetVertexUV(vid, new Vector2f(r * 0.45f, g * 0.45f));
                    else
                        m.SetVertexUV(vid, new Vector2f(0.55f + r * 0.45f, 0.55f + g * 0.45f));
                } else {
                    m.SetVertexUV(vid, new Vector2f(r, g));
                }
            }
        }
    }
}

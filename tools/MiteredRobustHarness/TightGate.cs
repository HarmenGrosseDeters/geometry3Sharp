using System;
using System.Collections.Generic;
using System.Globalization;
using g3;
using gs;

namespace MiteredRobustHarness
{
    static class TightGate
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        // Exact 26-triangle chamfered box from #3134 comment 8148778202.
        public static DMesh3 MakeChamferBox26(double dxMid, double dyMid)
        {
            double[] xs = { -4.0, 0.0, 4.0 };
            (double y, double z)[] prof = {
                (0.0, 0.25),
                (0.0, 0.0),
                (0.125, -0.125),
                (4.0, -0.125),
                (4.0, 0.25),
            };
            var m = new DMesh3();
            var vid = new int[3, 5];
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 5; j++) {
                    double x = xs[i], y = prof[j].y, z = prof[j].z;
                    if (i == 1 && j == 2) { x += dxMid; y -= dyMid; }
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < 2; i++) {
                for (int j = 0; j < 5; j++) {
                    int k = (j + 1) % 5;
                    m.AppendTriangle(vid[i, j], vid[i, k], vid[i + 1, k]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, k], vid[i + 1, j]);
                }
            }
            for (int j = 1; j <= 3; j++) {
                m.AppendTriangle(vid[0, 0], vid[0, j + 1], vid[0, j]);
                m.AppendTriangle(vid[2, 0], vid[2, j], vid[2, j + 1]);
            }
            return m;
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeWedgePrism(double angleDeg, double length = 20.0, double width = 10.0)
        {
            double halfRad = 0.5 * angleDeg * Math.PI / 180.0;
            double h = width * Math.Tan(halfRad);
            // Cross section in (x, y) extruded along z in [0, length]
            // Apex at (0, 0), base at x = width, y in [-h, +h]
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b0 = m.AppendVertex(new Vector3d(width, -h, 0));
            int c0 = m.AppendVertex(new Vector3d(width, h, 0));
            int a1 = m.AppendVertex(new Vector3d(0, 0, length));
            int b1 = m.AppendVertex(new Vector3d(width, -h, length));
            int c1 = m.AppendVertex(new Vector3d(width, h, length));
            // Bottom z=0 (outward -Z)
            m.AppendTriangle(a0, c0, b0);
            // Top z=length (outward +Z)
            m.AppendTriangle(a1, b1, c1);
            // Side a-b
            m.AppendTriangle(a0, b0, b1); m.AppendTriangle(a0, b1, a1);
            // Side b-c
            m.AppendTriangle(b0, c0, c1); m.AppendTriangle(b0, c1, b1);
            // Side c-a
            m.AppendTriangle(c0, a0, a1); m.AppendTriangle(c0, a1, c1);
            return m;
        }

        static DMesh3 MakeLBlock()
        {
            // Extrude L-shape in (x,y) along z in [0, 10]
            (double x, double y)[] pts = {
                (0, 0), (20, 0), (20, 10), (10, 10), (10, 20), (0, 20)
            };
            var m = new DMesh3();
            int n = pts.Length;
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; i++) {
                bot[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 0));
                top[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 10));
            }
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Fan from corner 0 (which is visible from every vertex of the L!)
            for (int i = 1; i < n - 1; i++) {
                m.AppendTriangle(bot[0], bot[i + 1], bot[i]);
                m.AppendTriangle(top[0], top[i], top[i + 1]);
            }
            return m;
        }

        static DMesh3 MakeHipRoof()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(20, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(20, 12, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 12, 0));
            int r0 = m.AppendVertex(new Vector3d(5, 6, 6));
            int r1 = m.AppendVertex(new Vector3d(15, 6, 6));
            // Base z=0 (outward -Z)
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            // Front slope
            m.AppendTriangle(v0, v1, r1); m.AppendTriangle(v0, r1, r0);
            // Right hip
            m.AppendTriangle(v1, v2, r1);
            // Back slope
            m.AppendTriangle(v2, v3, r0); m.AppendTriangle(v2, r0, r1);
            // Left hip
            m.AppendTriangle(v3, v0, r0);
            return m;
        }

        static DMesh3 MakeHollowCube(double outer, double inner)
        {
            var m = MakeBox(-outer, -outer, -outer, outer, outer, outer);
            var cav = MakeBox(-inner, -inner, -inner, inner, inner, inner);
            cav.ReverseOrientation();
            MeshEditor.Append(m, cav);
            return m;
        }

        static DMesh3 MakeWaveSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var vid = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; i++) {
                double u = (double)i / nx;
                for (int j = 0; j <= ny; j++) {
                    double v = (double)j / ny;
                    double z = 0.08 * (u - 0.5) * (v - 0.5) * 4.0 + 0.03 * ((i + j) & 1);
                    vid[i, j] = m.AppendVertex(new Vector3d(u, v, z));
                }
            }
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            return m;
        }

        static DMesh3 MakeIcosphere(double radius, int subdivisions)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            var verts = new List<Vector3d> {
                new Vector3d(-1, phi, 0), new Vector3d(1, phi, 0), new Vector3d(-1, -phi, 0), new Vector3d(1, -phi, 0),
                new Vector3d(0, -1, phi), new Vector3d(0, 1, phi), new Vector3d(0, -1, -phi), new Vector3d(0, 1, -phi),
                new Vector3d(phi, 0, -1), new Vector3d(phi, 0, 1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0, 1),
            };
            for (int i = 0; i < verts.Count; i++) verts[i] = verts[i].Normalized;
            var tris = new List<(int a, int b, int c)> {
                (0,11,5),(0,5,1),(0,1,7),(0,7,10),(0,10,11),
                (1,5,9),(5,11,4),(11,10,2),(10,7,6),(7,1,8),
                (3,9,4),(3,4,2),(3,2,6),(3,6,8),(3,8,9),
                (4,9,5),(2,4,11),(6,2,10),(8,6,7),(9,8,1),
            };
            for (int s = 0; s < subdivisions; s++) {
                var midCache = new Dictionary<(int, int), int>();
                int Mid(int i, int j) {
                    var key = i < j ? (i, j) : (j, i);
                    if (midCache.TryGetValue(key, out int id)) return id;
                    id = verts.Count;
                    verts.Add(((verts[i] + verts[j]) * 0.5).Normalized);
                    midCache[key] = id;
                    return id;
                }
                var next = new List<(int a, int b, int c)>(tris.Count * 4);
                foreach (var (a, b, c) in tris) {
                    int ab = Mid(a, b), bc = Mid(b, c), ca = Mid(c, a);
                    next.Add((a, ab, ca)); next.Add((b, bc, ab));
                    next.Add((c, ca, bc)); next.Add((ab, bc, ca));
                }
                tris = next;
            }
            var m = new DMesh3();
            foreach (var v in verts) m.AppendVertex(v * radius);
            foreach (var (a, b, c) in tris) m.AppendTriangle(a, b, c);
            return m;
        }

        static DMesh3 RunOffset(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, out MeshMiteredOffset op)
        {
            op = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = ml };
            op.Compute();
            return op.Result;
        }

        public static int Run()
        {
            int pass = 0, fail = 0;
            void Check(string name, bool cond, string detail)
            {
                if (cond) { pass++; Console.WriteLine($"PASS {name}: {detail}"); }
                else { fail++; Console.WriteLine($"FAIL {name}: {detail}"); }
            }

            Console.WriteLine("=== 1. 26-triangle chamfered box (#3134 comment 8148778202) ===");
            foreach (var (dx, dy, ml, mode, expectPass) in new[] {
                (0.0,  0.0,    4.0, MeshMiteredOffset.OffsetModes.Outward,     true),
                (0.25, 1e-6,   4.0, MeshMiteredOffset.OffsetModes.Outward,     true),
                (0.25, 0.0001, 4.0, MeshMiteredOffset.OffsetModes.Outward,     false),
                (0.25, 0.001,  4.0, MeshMiteredOffset.OffsetModes.Outward,     false),
                (0.25, 0.01,   4.0, MeshMiteredOffset.OffsetModes.Outward,     false),
                (0.25, 0.0001, 4.0, MeshMiteredOffset.OffsetModes.DoubleSided, false),
                (0.25, 0.0001, 2.0, MeshMiteredOffset.OffsetModes.Outward,     false),
            }) {
                var box = MakeChamferBox26(dx, dy);
                if (box.TriangleCount != 26) throw new Exception($"expected 26 tris, got {box.TriangleCount}");
                var res = RunOffset(box, mode, 1.0, ml, out var op);
                double minY = res != null ? res.CachedBounds.Min.y : double.NaN;
                double vol = res != null ? MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x : double.NaN;
                var j = MiteredIndependentJudge.VerifySuccess(box, res, mode, 1.0, ml);
                bool ok = (op.Status == MeshMiteredOffset.OffsetStatus.Success) && (expectPass ? j.Passed : (!j.Passed && j.IsSpike));
                Check($"box26_dx{dx}_dy{dy}_ml{ml}_{mode}", ok,
                    $"status={op.Status} minY={minY:F3} vol={vol:F3} judge={j.Summary}");
            }

            Console.WriteLine("=== 2. All 6 planted faults from comment 8148778202 ===");
            var cube = MakeBox(0, 0, 0, 100, 100, 100);
            double d = 2.0;
            foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                var wrong105 = RunOffset(cube, mode, 1.05 * d, 4.0, out _);
                var j105 = MiteredIndependentJudge.VerifySuccess(cube, wrong105, mode, d, 4.0);
                Check($"planted_1.05d_{mode}", !j105.Passed, j105.Summary);

                var wrong200 = RunOffset(cube, mode, 2.0 * d, 4.0, out _);
                var j200 = MiteredIndependentJudge.VerifySuccess(cube, wrong200, mode, d, 4.0);
                Check($"planted_2.0d_{mode}", !j200.Passed, j200.Summary);
            }
            // Lost 12d-thick block
            var twoBlocks = MakeBox(0, 0, 0, 12, 12, 12);
            MeshEditor.Append(twoBlocks, MakeBox(40, 0, 0, 52, 12, 12));
            var oneBlockOut = RunOffset(MakeBox(0, 0, 0, 12, 12, 12), MeshMiteredOffset.OffsetModes.Outward, 1.0, 4.0, out _);
            var jLost = MiteredIndependentJudge.VerifySuccess(twoBlocks, oneBlockOut, MeshMiteredOffset.OffsetModes.Outward, 1.0, 4.0);
            Check("planted_lost_12d_block_Outward", !jLost.Passed, jLost.Summary);
            var oneBlockIn = RunOffset(MakeBox(0, 0, 0, 12, 12, 12), MeshMiteredOffset.OffsetModes.Inward, 1.0, 4.0, out _);
            var jLostIn = MiteredIndependentJudge.VerifySuccess(twoBlocks, oneBlockIn, MeshMiteredOffset.OffsetModes.Inward, 1.0, 4.0);
            Check("planted_lost_12d_block_Inward", !jLostIn.Passed, jLostIn.Summary);
            // 12d-thick bar called Empty
            var bar12 = MakeBox(0, 0, 0, 12, 12, 40);
            var jEmpty = MiteredIndependentJudge.VerifyEmpty(bar12, MeshMiteredOffset.OffsetModes.Inward, 1.0, 4.0, new DMesh3());
            Check("planted_12d_bar_empty", !jEmpty.Passed, jEmpty.Summary);
            // Loose plate 3..6d over flat face
            var plateOut = RunOffset(cube, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, out _);
            MeshEditor.Append(plateOut, MakeBox(30, 30, 100 + 3 * d, 70, 70, 100 + 6 * d));
            var jPlate = MiteredIndependentJudge.VerifySuccess(cube, plateOut, MeshMiteredOffset.OffsetModes.Outward, d, 4.0);
            Check("planted_loose_plate_3_6d_Outward", !jPlate.Passed, jPlate.Summary);
            var plateDs = RunOffset(cube, MeshMiteredOffset.OffsetModes.DoubleSided, d, 4.0, out _);
            MeshEditor.Append(plateDs, MakeBox(30, 30, 100 + 3 * d, 70, 70, 100 + 6 * d));
            var jPlateDs = MiteredIndependentJudge.VerifySuccess(cube, plateDs, MeshMiteredOffset.OffsetModes.DoubleSided, d, 4.0);
            Check("planted_loose_plate_3_6d_DoubleSided", !jPlateDs.Passed, jPlateDs.Summary);
            // Filled 12d-wide hollow
            var hollow = MakeHollowCube(20, 6); // hollow width = 12, d = 1
            var filledHollow = MakeBox(-21, -21, -21, 21, 21, 21);
            var jHollow = MiteredIndependentJudge.VerifySuccess(hollow, filledHollow, MeshMiteredOffset.OffsetModes.Outward, 1.0, 4.0);
            Check("planted_filled_12d_hollow", !jHollow.Passed, jHollow.Summary);

            Console.WriteLine("=== 3. Valid true miters & clean cases (zero false positives) ===");
            foreach (var (name, mesh, mode, dist, ml) in new[] {
                ("cube_Outward",      MakeBox(0,0,0,100,100,100),   MeshMiteredOffset.OffsetModes.Outward,     2.0,  4.0),
                ("cube_Inward",       MakeBox(0,0,0,100,100,100),   MeshMiteredOffset.OffsetModes.Inward,      2.0,  4.0),
                ("cube_DoubleSided",  MakeBox(0,0,0,100,100,100),   MeshMiteredOffset.OffsetModes.DoubleSided, 2.0,  4.0),
                ("wedge30_Outward",   MakeWedgePrism(30.0),         MeshMiteredOffset.OffsetModes.Outward,     0.5,  4.0),
                ("wedge10_Outward",   MakeWedgePrism(10.0),         MeshMiteredOffset.OffsetModes.Outward,     0.5,  4.0),
                ("Lblock_Outward",    MakeLBlock(),                 MeshMiteredOffset.OffsetModes.Outward,     0.5,  4.0),
                ("Lblock_Inward",     MakeLBlock(),                 MeshMiteredOffset.OffsetModes.Inward,      0.5,  4.0),
                ("Lblock_DoubleSided",MakeLBlock(),                 MeshMiteredOffset.OffsetModes.DoubleSided, 0.5,  4.0),
                ("hiproof_Outward",   MakeHipRoof(),                MeshMiteredOffset.OffsetModes.Outward,     0.5,  4.0),
                ("ico_Outward",       MakeIcosphere(50.0, 2),       MeshMiteredOffset.OffsetModes.Outward,     1.5,  4.0),
                ("ico_Inward",        MakeIcosphere(50.0, 2),       MeshMiteredOffset.OffsetModes.Inward,      1.5,  4.0),
                ("ico_DoubleSided",   MakeIcosphere(50.0, 2),       MeshMiteredOffset.OffsetModes.DoubleSided, 1.5,  4.0),
                ("wave_DoubleSided",  MakeWaveSheet(8, 8),          MeshMiteredOffset.OffsetModes.DoubleSided, 0.01 * MakeWaveSheet(8,8).CachedBounds.DiagonalLength, 4.0),
            }) {
                var res = RunOffset(mesh, mode, dist, ml, out var op);
                var j = MiteredIndependentJudge.VerifySuccess(mesh, res, mode, dist, ml);
                Check($"valid_{name}", op.Status == MeshMiteredOffset.OffsetStatus.Success && j.Passed,
                    $"status={op.Status} maxD={j.MaxSurfDistOverD:F3} judge={j.Summary}");
            }
            var thinPlate = MakeBox(0, 0, 0, 100, 100, 1);
            var tpRes = RunOffset(thinPlate, MeshMiteredOffset.OffsetModes.Inward, 1.0, 4.0, out var tpOp);
            var jTp = MiteredIndependentJudge.VerifyEmpty(thinPlate, MeshMiteredOffset.OffsetModes.Inward, 1.0, 4.0, tpRes);
            Check("valid_1d_plate_empty", tpOp.Status == MeshMiteredOffset.OffsetStatus.Empty && jTp.Passed,
                $"status={tpOp.Status} maxDepth={jTp.MaxInteriorDepthOverD:F3} judge={jTp.Summary}");

            Console.WriteLine($"TIGHT GATE SUMMARY: {pass} passed, {fail} failed");
            return fail == 0 ? 0 : 1;
        }
    }
}

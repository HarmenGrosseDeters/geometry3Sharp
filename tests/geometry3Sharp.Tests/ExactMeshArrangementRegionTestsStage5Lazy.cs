using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Stage 5 (#2193) Approach A + B1 + LongHoleGrid tests:
    /// per-mesh isolated broad-phase pre-filter, exact-plane B1 / large non-fan skip,
    /// lazy Step 4b CoplanarRegionIndex.TryBuild, build-order independence, fault-injection fallback,
    /// reuse, serial-order determinism, and Similarity.All() invariance.
    /// </summary>
    public class ExactMeshArrangementRegionTestsStage5Lazy
    {
        static string MeshHash(DMesh3 mesh)
        {
            if (mesh == null)
                return "null";
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                void PutDouble(double d)
                {
                    long bits = BitConverter.DoubleToInt64Bits(d);
                    for (int s = 0; s < 64; s += 8)
                        buf.Add((byte)(bits >> s));
                }
                PutInt(mesh.VertexCount);
                PutInt(mesh.TriangleCount);
                foreach (int vid in mesh.VertexIndices()) {
                    PutInt(vid);
                    Vector3d p = mesh.GetVertex(vid);
                    PutDouble(p.x); PutDouble(p.y); PutDouble(p.z);
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    PutInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    PutInt(t.a); PutInt(t.b); PutInt(t.c);
                }
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
            }
        }

        static string ArrangementHash(ExactMeshArrangement arr)
        {
            if (arr == null)
                return "null";
            var exactCache = new Dictionary<int, byte[]>();
            byte[] EncodePoint(int pid)
            {
                if (exactCache.TryGetValue(pid, out byte[] cached))
                    return cached;
                ExactPoint3 p = arr.Exact(pid);
                byte[] bx = p.X.ToByteArray();
                byte[] by = p.Y.ToByteArray();
                byte[] bz = p.Z.ToByteArray();
                byte[] bw = p.W.ToByteArray();
                var bytes = new byte[16 + bx.Length + by.Length + bz.Length + bw.Length];
                int off = 0;
                void WritePart(byte[] part)
                {
                    int len = part.Length;
                    bytes[off++] = (byte)len;
                    bytes[off++] = (byte)(len >> 8);
                    bytes[off++] = (byte)(len >> 16);
                    bytes[off++] = (byte)(len >> 24);
                    Buffer.BlockCopy(part, 0, bytes, off, len);
                    off += len;
                }
                WritePart(bx); WritePart(by); WritePart(bz); WritePart(bw);
                exactCache[pid] = bytes;
                return bytes;
            }

            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(arr.Output.Count * 48 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                PutInt(arr.ScaleExp);
                PutInt(arr.Output.Count);
                for (int i = 0; i < arr.Output.Count; ++i) {
                    var o = arr.Output[i];
                    PutInt(o.Mesh);
                    PutInt(o.Source);
                    buf.AddRange(EncodePoint(o.A));
                    buf.AddRange(EncodePoint(o.B));
                    buf.AddRange(EncodePoint(o.C));
                }
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
            }
        }

        static DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
        {
            return new GridBox3Generator() {
                Box = new Box3d(
                    new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                    new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
                EdgeVertices = n
            }.Generate().MakeDMesh();
        }

        static DMesh3 GridSheetZ(double x0, double y0, double x1, double y1, double z, int nx, int ny)
        {
            var m = new DMesh3();
            int[,] vid = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                double x = x0 + (x1 - x0) * ix / nx;
                for (int iy = 0; iy <= ny; ++iy) {
                    double y = y0 + (y1 - y0) * iy / ny;
                    vid[ix, iy] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            }
            return m;
        }

        static DMesh3 GridSlab(double x0, double y0, double z0, double x1, double y1, double z1, int nx, int ny)
        {
            var m = new DMesh3();
            int[,] bot = new int[nx + 1, ny + 1];
            int[,] top = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                double x = x0 + (x1 - x0) * ix / nx;
                for (int iy = 0; iy <= ny; ++iy) {
                    double y = y0 + (y1 - y0) * iy / ny;
                    bot[ix, iy] = m.AppendVertex(new Vector3d(x, y, z0));
                    top[ix, iy] = m.AppendVertex(new Vector3d(x, y, z1));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy], top[ix + 1, iy + 1]);
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy + 1], top[ix, iy + 1]);
                    m.AppendTriangle(bot[ix, iy], bot[ix + 1, iy + 1], bot[ix + 1, iy]);
                    m.AppendTriangle(bot[ix, iy], bot[ix, iy + 1], bot[ix + 1, iy + 1]);
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                m.AppendTriangle(bot[ix, 0], bot[ix + 1, 0], top[ix + 1, 0]);
                m.AppendTriangle(bot[ix, 0], top[ix + 1, 0], top[ix, 0]);
                m.AppendTriangle(bot[ix + 1, ny], bot[ix, ny], top[ix, ny]);
                m.AppendTriangle(bot[ix + 1, ny], top[ix, ny], top[ix + 1, ny]);
            }
            for (int iy = 0; iy < ny; ++iy) {
                m.AppendTriangle(bot[nx, iy], bot[nx, iy + 1], top[nx, iy + 1]);
                m.AppendTriangle(bot[nx, iy], top[nx, iy + 1], top[nx, iy]);
                m.AppendTriangle(bot[0, iy + 1], bot[0, iy], top[0, iy]);
                m.AppendTriangle(bot[0, iy + 1], top[0, iy], top[0, iy + 1]);
            }
            return m;
        }

        static DMesh3 ZCappedCylinder(int n, double r, double z0, double z1, double cx = 0, double cy = 0)
        {
            var m = new DMesh3();
            int cBot = m.AppendVertex(new Vector3d(cx, cy, z0));
            int cTop = m.AppendVertex(new Vector3d(cx, cy, z1));
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n;
                double x = cx + r * Math.Cos(ang);
                double y = cy + r * Math.Sin(ang);
                bot[i] = m.AppendVertex(new Vector3d(x, y, z0));
                top[i] = m.AppendVertex(new Vector3d(x, y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static DMesh3 RadialFanSheetZ(int n, double r, double z, double cx, double cy)
        {
            var m = new DMesh3();
            int vc = m.AppendVertex(new Vector3d(cx, cy, z));
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n;
                ring[i] = m.AppendVertex(new Vector3d(cx + r * Math.Cos(ang), cy + r * Math.Sin(ang), z));
            }
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(vc, ring[i], ring[(i + 1) % n]);
            return m;
        }

        static List<DMesh3> MakeDisjointSheets(int count, double zStart = 10.0)
        {
            var list = new List<DMesh3>(count);
            for (int k = 0; k < count; ++k) {
                double z = zStart + k * 2.0;
                var m = new DMesh3();
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(2, 0, z));
                int v2 = m.AppendVertex(new Vector3d(2, 2, z));
                int v3 = m.AppendVertex(new Vector3d(0, 2, z));
                int vc = m.AppendVertex(new Vector3d(1, 1, z));
                m.AppendTriangle(v0, v1, vc);
                m.AppendTriangle(v1, v2, vc);
                m.AppendTriangle(v2, v3, vc);
                m.AppendTriangle(v3, v0, vc);
                list.Add(m);
            }
            return list;
        }

        [Fact]
        public void MixedIsolatedSheetsAndCoplanarCluster_SkipsIsolatedPerMeshAndKeepsClusterOnStage5()
        {
            // Coordinator req 1: isolation is strictly per mesh, never per run.
            // 2,000 isolated 4-triangle sheets + one coplanar cluster of two shifted 20-slice cylinders.
            List<DMesh3> inputs = MakeDisjointSheets(2000, zStart: 10.0);
            inputs.Add(ZCappedCylinder(20, 1.0, 0.0, 1.0, 0.0, 0.0));
            inputs.Add(ZCappedCylinder(20, 1.0, 0.0, 1.0, 0.25, 0.0));

            var leg = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            leg.Compute();

            var lin = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            lin.Compute();

            Assert.Equal(ArrangementHash(leg), ArrangementHash(lin));
            Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
            Assert.True(lin.UsedLinearCoplanarPairs);
            Assert.True(lin.HasActiveCoplanarPlanes);
            Assert.Equal(2000, lin.Stage5MeshesSkippedIsolated);
            Assert.True(lin.Stage5EntriesCertified >= 4);
            Assert.True(lin.IntersectingPairs <= leg.IntersectingPairs);

            // Exact SmallIsolatedMeshMaxTris (16) boundary in a multi-mesh scene:
            // 16-tri isolated sheet IS skipped, 17-tri isolated mesh is NOT skipped (kills <= -> < and 16 -> 17).
            DMesh3 sheet17 = GridSheetZ(0, 0, 4, 2, 20.0, 4, 2); // 16 tris
            int e0 = sheet17.AppendVertex(new Vector3d(4, 0, 20.0));
            int e1 = sheet17.AppendVertex(new Vector3d(5, 1, 20.0));
            int e2 = sheet17.AppendVertex(new Vector3d(4, 2, 20.0));
            sheet17.AppendTriangle(e0, e1, e2); // 17 tris total
            var boundInputs = new List<DMesh3> {
                GridSheetZ(0, 0, 4, 2, 10.0, 4, 2), // 16 tris, isolated -> skipped
                sheet17,                             // 17 tris, isolated -> certified (not skipped)
                FineBox(0, 0, 0, 2, 2, 1, 3),
                FineBox(0.5, 0.5, 0, 2.5, 2.5, 1, 3)
            };
            var bLeg = new ExactMeshArrangement(boundInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var bLin = new ExactMeshArrangement(boundInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            bLeg.Compute();
            bLin.Compute();
            Assert.Equal(ArrangementHash(bLeg), ArrangementHash(bLin));
            Assert.Equal(bLeg.SelfIntersectingPairs, bLin.SelfIntersectingPairs);
            Assert.True(bLin.UsedLinearCoplanarPairs);
            Assert.Equal(1, bLin.Stage5MeshesSkippedIsolated);

            // Review finding 1: isolated small meshes lying on the SAME infinite plane z = 0 as an active coplanar cluster
            // (including one isolated sheet on z = 0 with a self-piercing triangle) must stay skipped in Step 3 so they
            // neither run Step 4a/4b/8 nor break RegionOf/flatMask consistency (kills M19: omitting meshSkippedIsolated in Step 3).
            var samePlaneIso = new List<DMesh3> {
                GridSheetZ(0, 0, 2, 2, 0.0, 2, 2),
                GridSheetZ(0.5, 0.5, 2.5, 2.5, 0.0, 2, 2)
            };
            for (int k = 0; k < 20; ++k)
                samePlaneIso.Add(GridSheetZ(20.0 + k * 4.0, 0.0, 22.0 + k * 4.0, 2.0, 0.0, 2, 1)); // 4 tris on z = 0, isolated
            DMesh3 isoPierced = GridSheetZ(200.0, 0.0, 202.0, 2.0, 0.0, 2, 1); // 4 tris on z = 0
            int ip0 = isoPierced.AppendVertex(new Vector3d(201.0, 1.0, -1.0));
            int ip1 = isoPierced.AppendVertex(new Vector3d(201.5, 1.5, 1.0));
            int ip2 = isoPierced.AppendVertex(new Vector3d(200.5, 1.5, 1.0));
            isoPierced.AppendTriangle(ip0, ip1, ip2); // 5 tris total, self-piercing, isolated on z = 0
            samePlaneIso.Add(isoPierced);

            var spIsoLeg = new ExactMeshArrangement(samePlaneIso) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var spIsoLin = new ExactMeshArrangement(samePlaneIso) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            spIsoLeg.Compute();
            spIsoLin.Compute();
            Assert.Equal(ArrangementHash(spIsoLeg), ArrangementHash(spIsoLin));
            Assert.Equal(spIsoLeg.SelfIntersectingPairs, spIsoLin.SelfIntersectingPairs);
            Assert.True(spIsoLin.SelfIntersectingPairs > 0);
            Assert.Equal(spIsoLeg.RegionOf, spIsoLin.RegionOf);
            Assert.True(spIsoLin.UsedLinearCoplanarPairs);
            Assert.True(spIsoLin.HasActiveCoplanarPlanes);
            Assert.Equal(21, spIsoLin.Stage5MeshesSkippedIsolated);
            Assert.Equal(2, spIsoLin.Stage5EntriesCertified);
            Assert.Equal(2, spIsoLin.Stage5IndicesBuilt);

            // Single-mesh (nM == 1) 8-tri isolated sheet must NOT be skipped by the multi-mesh pre-filter (kills M1: dropping nM > 1).
            var singleInputs = new List<DMesh3> { GridSheetZ(0, 0, 2, 2, 0.0, 2, 2) };
            var singleLeg = new ExactMeshArrangement(singleInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            var single = new ExactMeshArrangement(singleInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            singleLeg.Compute();
            single.Compute();
            Assert.Equal(ArrangementHash(singleLeg), ArrangementHash(single));
            Assert.True(single.UsedLinearCoplanarPairs);
            Assert.Equal(0, single.Stage5MeshesSkippedIsolated);

            // Two overlapping 8-tri (<= SmallIsolatedMeshMaxTris) coplanar sheets on z = 0 (meshHasNeighbor == true):
            // neither skips (kills M2: dropping meshHasNeighbor == false) and only planeActive[z=0] marks NeedsIndex
            // (zero walks; kills M15: omitting planeActive NeedsIndex marking).
            var smallPair = new List<DMesh3> {
                GridSheetZ(0, 0, 2, 2, 0.0, 2, 2),
                GridSheetZ(0.5, 0.5, 2.5, 2.5, 0.0, 2, 2)
            };
            var spLeg = new ExactMeshArrangement(smallPair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var spLin = new ExactMeshArrangement(smallPair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            spLeg.Compute();
            spLin.Compute();
            Assert.Equal(ArrangementHash(spLeg), ArrangementHash(spLin));
            Assert.Equal(spLeg.SelfIntersectingPairs, spLin.SelfIntersectingPairs);
            Assert.True(spLin.UsedLinearCoplanarPairs);
            Assert.True(spLin.HasActiveCoplanarPlanes);
            Assert.Equal(0, spLin.Stage5MeshesSkippedIsolated);
            Assert.Equal(2, spLin.Stage5IndicesBuilt);

            // Pure unwelded-duplicate-vertex 8-tri sheet (each triangle gets 3 distinct vertex IDs -> zero DMesh3
            // shared edges): only posBits duplicate detection + Dictionary fallback finds the 8-tri flat component
            // (kills M5: omitting posBits[word] bit set).
            DMesh3 welded = GridSheetZ(0, 0, 2, 2, 0.0, 2, 2);
            var unwelded = new DMesh3();
            foreach (int tid in welded.TriangleIndices()) {
                Index3i t = welded.GetTriangle(tid);
                int v0 = unwelded.AppendVertex(welded.GetVertex(t.a));
                int v1 = unwelded.AppendVertex(welded.GetVertex(t.b));
                int v2 = unwelded.AppendVertex(welded.GetVertex(t.c));
                unwelded.AppendTriangle(v0, v1, v2);
            }
            var uwLeg = new ExactMeshArrangement(new List<DMesh3> { unwelded }) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var uwLin = new ExactMeshArrangement(new List<DMesh3> { unwelded }) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            uwLeg.Compute();
            uwLin.Compute();
            Assert.Equal(ArrangementHash(uwLeg), ArrangementHash(uwLin));
            Assert.Equal(uwLeg.SelfIntersectingPairs, uwLin.SelfIntersectingPairs);
            Assert.True(uwLin.UsedLinearCoplanarPairs);
            Assert.Equal(1, uwLin.Stage5EntriesCertified);
        }

        [Fact]
        public void ExactPlaneB1Boundary_TwoMeshesSharingPlaneNeverSkip_OuterFacesSkipAtExactThreshold()
        {
            // Coordinator req 1: B1 relies on exact NormalizedPlaneKey over all meshes.
            // Mesh A has an 8-tri face on z = 0 (<= SmallFaceCertSkip = 24), Mesh B has a 32-tri face on z = 0:
            // neither may skip on z = 0, while non-overlapping small outer faces (entries.Count == 1) do skip.
            DMesh3 boxA = FineBox(0, 0, 0, 2, 2, 1, 3);    // 8 tris/face
            DMesh3 boxB = FineBox(0.5, 0.5, -1, 3.5, 3.5, 0, 5); // 32 tris/face
            var inputs = new List<DMesh3> { boxA, boxB };

            var leg = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var lin = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            leg.Compute();
            lin.Compute();

            Assert.Equal(ArrangementHash(leg), ArrangementHash(lin));
            Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
            Assert.True(lin.UsedLinearCoplanarPairs);
            Assert.True(lin.HasActiveCoplanarPlanes);
            Assert.True(lin.Stage5SingleMeshPlanesSkipped >= 1, "non-overlapping outer faces of boxA should skip");
            Assert.Equal(0, lin.Stage5LocalizedPlanesSkipped);

            var bLeg = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
            var bLin = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0 };
            Assert.True(bLeg.Compute(), bLeg.Error);
            Assert.True(bLin.Compute(), bLin.Error);
            ResultChecks.AssertClean(bLin.Result);
            Assert.Equal(MeshHash(bLeg.Result), MeshHash(bLin.Result));

            // SmallFaceCertSkip (24) exact boundary + hitsOtherMesh == false guard:
            // - m24 has 24-tri top face z = 2 and 4 side faces (6..8 tris) disjoint from smallCross -> all 5 skipped;
            //   bottom face z = 0 (24 tris) overlaps smallCross -> certified (kills M6: dropping hitsOtherMesh == false).
            // - m26 has 26-tri top/side faces exceeding SmallFaceCertSkip = 24 -> 0 skipped (kills M7/M8: <= 24 -> < 24 or 26).
            DMesh3 m24 = GridSlab(0, 0, 0, 4, 3, 2, 4, 3); // top/bot = 24 tris, sides = 8, 8, 6, 6 tris
            DMesh3 m26 = GridSlab(0, 0, 0, 4, 3, 2, 13, 1); // top/bot = 26 tris, sides = 26, 26, 2, 2 tris
            DMesh3 smallCross = FineBox(0.5, 0.5, -1, 1.5, 1.5, 0.5, 2); // crosses z = 0 strictly inside [0.5, 1.5]
            var inputs24 = new List<DMesh3> { m24, smallCross };
            var inputs26 = new List<DMesh3> { m26, smallCross };
            var leg24 = new ExactMeshArrangement(inputs24) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var arr24 = new ExactMeshArrangement(inputs24) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            var leg26 = new ExactMeshArrangement(inputs26) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var arr26 = new ExactMeshArrangement(inputs26) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            leg24.Compute();
            arr24.Compute();
            leg26.Compute();
            arr26.Compute();
            Assert.Equal(ArrangementHash(leg24), ArrangementHash(arr24));
            Assert.Equal(ArrangementHash(leg26), ArrangementHash(arr26));
            Assert.Equal(5, arr24.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(1, arr24.Stage5EntriesCertified);
            Assert.Equal(0, arr26.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(4, arr26.Stage5EntriesCertified);
        }

        [Fact]
        public void LargeNonFanPlateAndLocalizedCap_SkipsPlate_RadialFanAndFullOverlapStayCertified()
        {
            // (1) LongHoleGrid-style large non-fan perforated/grid plate (12x12 = 288 tris on z = 0 and z = 5)
            //     with a small 20-slice cylinder whose top cap lies on z = 5 in a localized patch.
            DMesh3 plate = GridSlab(0, 0, 0, 16, 16, 5, 12, 12);
            DMesh3 cyl = ZCappedCylinder(20, 1.0, -1.0, 5.0, 5.0, 5.0);
            var holeInputs = new List<DMesh3> { plate, cyl };

            var hLeg = new ExactMeshBoolean(holeInputs, Ops.Difference) { ArrangementLinearCoplanarPairs = false };
            var hLin = new ExactMeshBoolean(holeInputs, Ops.Difference) { ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0 };
            Assert.True(hLeg.Compute(), hLeg.Error);
            Assert.True(hLin.Compute(), hLin.Error);
            ResultChecks.AssertClean(hLin.Result);
            Assert.Equal(MeshHash(hLeg.Result), MeshHash(hLin.Result));
            Assert.Equal(hLeg.SelfIntersectingPairs, hLin.SelfIntersectingPairs);
            Assert.True(hLin.Arrangement.Stage5SingleMeshPlanesSkipped >= 1, "large non-fan z=0 plate should skip");
            Assert.True(hLin.Arrangement.Stage5LocalizedPlanesSkipped >= 1, "localized 2-mesh z=5 plate+cap should skip");

            // (2) Full-overlap large non-fan plates (128 tris each on z = 0): NOT localized -> must stay active on Stage 5!
            DMesh3 plateA = GridSlab(0, 0, 0, 16, 16, 5, 8, 8);
            DMesh3 plateB = GridSlab(0.5, 0.5, 0, 16.5, 16.5, 5, 8, 8);
            var fullInputs = new List<DMesh3> { plateA, plateB };
            var fLeg = new ExactMeshArrangement(fullInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var fLin = new ExactMeshArrangement(fullInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            fLeg.Compute();
            fLin.Compute();
            Assert.Equal(ArrangementHash(fLeg), ArrangementHash(fLin));
            Assert.True(fLin.UsedLinearCoplanarPairs);
            Assert.True(fLin.HasActiveCoplanarPlanes);
            Assert.Equal(0, fLin.Stage5LocalizedPlanesSkipped);

            // (2b) M11 boundary: non-localized (half-plate overlap: kA = 32, kA*4 >= 64, kB = 4) with estPairs = 128 <= 2*(64+4)=136:
            //      must NOT skip (kills dropping the localized guard).
            var halfInputs = new List<DMesh3> {
                GridSheetZ(0, 0, 8, 4, 0.0, 8, 4),   // 64 tris (columns at integer x = 0..8)
                GridSheetZ(0, 0, 3.5, 4, 0.0, 2, 1)  // 4 tris covering [0,3.5]x[0,4] -> kA = 32 (cols 0..3), kB = 4, estPairs = 128 <= 136
            };
            var halfLeg = new ExactMeshArrangement(halfInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var halfArr = new ExactMeshArrangement(halfInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            halfLeg.Compute();
            halfArr.Compute();
            Assert.Equal(ArrangementHash(halfLeg), ArrangementHash(halfArr));
            Assert.True(halfArr.UsedLinearCoplanarPairs);
            Assert.True(halfArr.HasActiveCoplanarPlanes);
            Assert.Equal(0, halfArr.Stage5LocalizedPlanesSkipped);

            // (2c) M12 boundary: localized (< 25% of each 288-tri plate: 4x4 corner overlap -> kA = kB ~ 50, 50*4 < 288)
            //      with high estPairs (~2500 > 2*(288+288)=1152): must NOT skip (kills dropping the estPairs bound).
            var cornerInputs = new List<DMesh3> {
                GridSheetZ(0, 0, 12, 12, 0.0, 12, 12),   // 288 tris
                GridSheetZ(8, 8, 20, 20, 0.0, 12, 12)    // 288 tris, overlap [8,12]x[8,12]
            };
            var cornerLeg = new ExactMeshArrangement(cornerInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var cornerArr = new ExactMeshArrangement(cornerInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            cornerLeg.Compute();
            cornerArr.Compute();
            Assert.Equal(ArrangementHash(cornerLeg), ArrangementHash(cornerArr));
            Assert.True(cornerArr.UsedLinearCoplanarPairs);
            Assert.True(cornerArr.HasActiveCoplanarPlanes);
            Assert.Equal(0, cornerArr.Stage5LocalizedPlanesSkipped);

            // (3) Large radial fan (>= 64 tris, maxDeg == 64): NEVER skipped on single-mesh OR 2-mesh planes.
            DMesh3 fanA = ZCappedCylinder(64, 2.0, 0.0, 1.0, 0.0, 0.0);
            DMesh3 fanB = ZCappedCylinder(64, 2.0, 0.0, 1.0, 0.25, 0.0);
            var fanPairInputs = new List<DMesh3> { fanA, fanB };
            var fanPairLeg = new ExactMeshArrangement(fanPairInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            var fanPair = new ExactMeshArrangement(fanPairInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            fanPairLeg.Compute();
            fanPair.Compute();
            Assert.Equal(ArrangementHash(fanPairLeg), ArrangementHash(fanPair));
            Assert.True(fanPair.UsedLinearCoplanarPairs);
            Assert.True(fanPair.HasActiveCoplanarPlanes);
            Assert.Equal(0, fanPair.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(0, fanPair.Stage5LocalizedPlanesSkipped);

            var piercer = new DMesh3();
            int p0 = piercer.AppendVertex(new Vector3d(0, 0, -1));
            int p1 = piercer.AppendVertex(new Vector3d(1, 0, 2));
            int p2 = piercer.AppendVertex(new Vector3d(0, 1, 2));
            piercer.AppendTriangle(p0, p1, p2);
            var fanSingleInputs = new List<DMesh3> { fanA, piercer };
            var fanSingleLeg = new ExactMeshArrangement(fanSingleInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            var fanSingle = new ExactMeshArrangement(fanSingleInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            fanSingleLeg.Compute();
            fanSingle.Compute();
            Assert.Equal(ArrangementHash(fanSingleLeg), ArrangementHash(fanSingle));
            Assert.True(fanSingle.UsedLinearCoplanarPairs);
            Assert.Equal(0, fanSingle.Stage5SingleMeshPlanesSkipped);
            Assert.True(fanSingle.Stage5EntriesCertified >= 2);

            // (4) Exact LargeNonFanMinTris (64) and fan-ratio (maxDeg * 4 < tris.Count) boundaries:
            //     - 64-tri non-fan single-mesh sheet (8x4 grid, maxDeg = 6) skips (>= 64 -> > 64 killed).
            //     - 62-tri non-fan single-mesh sheet (31x1 grid, maxDeg = 4) does NOT skip.
            //     - 64-tri single-mesh sheet with a 16-wedge fan hub (maxDeg = 16 -> 16 * 4 == 64, NOT < 64)
            //       plus 48 grid tris does NOT skip (kills < -> <= and * 4 -> * 2).
            var nf64Inputs = new List<DMesh3> { GridSheetZ(0, 0, 8, 4, 0.0, 8, 4) };
            var nf64Leg = new ExactMeshArrangement(nf64Inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var nf64 = new ExactMeshArrangement(nf64Inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            nf64Leg.Compute();
            nf64.Compute();
            Assert.Equal(ArrangementHash(nf64Leg), ArrangementHash(nf64));
            Assert.Equal(1, nf64.Stage5SingleMeshPlanesSkipped);

            var nf62Inputs = new List<DMesh3> { GridSheetZ(0, 0, 31, 1, 0.0, 31, 1) };
            var nf62Leg = new ExactMeshArrangement(nf62Inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var nf62 = new ExactMeshArrangement(nf62Inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            nf62Leg.Compute();
            nf62.Compute();
            Assert.Equal(ArrangementHash(nf62Leg), ArrangementHash(nf62));
            Assert.Equal(0, nf62.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(1, nf62.Stage5EntriesCertified);

            // 64-tri sheet on z = 0 composed of a 16-wedge fan (maxDeg == 16) plus a disjoint 24x1 grid (48 tris):
            // total = 64 tris, maxDeg = 16, 16 * 4 == 64 (not < 64) -> must NOT skip!
            DMesh3 hub64 = GridSheetZ(10, 0, 34, 1, 0.0, 24, 1); // 48 tris, maxDeg <= 4
            int hc = hub64.AppendVertex(new Vector3d(0, 0, 0));
            var hring = new int[16];
            for (int i = 0; i < 16; ++i) {
                double ang = 2.0 * Math.PI * i / 16;
                hring[i] = hub64.AppendVertex(new Vector3d(Math.Cos(ang), Math.Sin(ang), 0));
            }
            for (int i = 0; i < 16; ++i)
                hub64.AppendTriangle(hc, hring[i], hring[(i + 1) % 16]);
            var hubInputs = new List<DMesh3> { hub64 };
            var hubLeg = new ExactMeshArrangement(hubInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var hubArr = new ExactMeshArrangement(hubInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            hubLeg.Compute();
            hubArr.Compute();
            Assert.Equal(ArrangementHash(hubLeg), ArrangementHash(hubArr));
            Assert.Equal(0, hubArr.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(1, hubArr.Stage5EntriesCertified);
        }

        [Fact]
        public void LocalizedSkipBoundaries_OneSidedFanAndExact25PercentOverlap_DoNotSkip()
        {
            // K1: 2-mesh plane where exactly one side is a 64-tri radial fan and the other is a 288-tri non-fan grid,
            // with localized overlap (k_plate = 2 < 288/4, k_fan = 64, estPairs = 128 <= 2*(288+64)=704):
            // must NOT skip in either mesh order (kills && -> ||, dropping eA non-fan check, or dropping eB non-fan check).
            DMesh3 plate = GridSheetZ(0, 0, 16, 16, 0.0, 12, 12);         // 288 tris, cell size 4/3, maxDeg = 6
            DMesh3 fan = RadialFanSheetZ(64, 0.15, 0.0, 0.2, 0.2);        // 64 tris strictly inside cell (0, 0), maxDeg = 64
            foreach (var pair in new[] { new List<DMesh3> { fan, plate }, new List<DMesh3> { plate, fan } }) {
                var leg = new ExactMeshArrangement(pair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
                var lin = new ExactMeshArrangement(pair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
                leg.Compute();
                lin.Compute();
                Assert.Equal(ArrangementHash(leg), ArrangementHash(lin));
                Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
                Assert.True(lin.UsedLinearCoplanarPairs);
                Assert.True(lin.HasActiveCoplanarPlanes);
                Assert.Equal(0, lin.Stage5LocalizedPlanesSkipped);
            }

            // K5: 2-mesh non-fan plane with overlap of EXACTLY 25% on one side (k_plate = 16 out of 64 -> 16 * 4 == 64)
            // and full overlap on the other (k_strip = 4 out of 4), with estPairs = 16 * 4 = 64 <= 2*(64+4) = 136:
            // must NOT skip in either mesh order (pins strict < on both kA * 4 < |A| and kB * 4 < |B|).
            DMesh3 plate64 = GridSheetZ(0, 0, 8, 4, 0.0, 8, 4);           // 64 tris, 8 tris per unit-x column
            DMesh3 strip25 = GridSheetZ(0, 0, 1.5, 4, 0.0, 2, 1);         // 4 tris, overlaps exactly cols 0..1 -> k = 16 (25%)
            foreach (var pair in new[] { new List<DMesh3> { plate64, strip25 }, new List<DMesh3> { strip25, plate64 } }) {
                var leg = new ExactMeshArrangement(pair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
                var lin = new ExactMeshArrangement(pair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
                leg.Compute();
                lin.Compute();
                Assert.Equal(ArrangementHash(leg), ArrangementHash(lin));
                Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
                Assert.True(lin.UsedLinearCoplanarPairs);
                Assert.True(lin.HasActiveCoplanarPlanes);
                Assert.Equal(0, lin.Stage5LocalizedPlanesSkipped);
            }

            // Contrast strictly below 25%: k_plate = 8 out of 64 (8 * 4 = 32 < 64), estPairs = 32 <= 136 -> DOES skip.
            DMesh3 strip125 = GridSheetZ(0, 0, 0.5, 4, 0.0, 2, 1);        // 4 tris, overlaps only col 0 -> k = 8 (12.5%)
            var subPair = new List<DMesh3> { plate64, strip125 };
            var subLeg = new ExactMeshArrangement(subPair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var subLin = new ExactMeshArrangement(subPair) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            subLeg.Compute();
            subLin.Compute();
            Assert.Equal(ArrangementHash(subLeg), ArrangementHash(subLin));
            Assert.Equal(subLeg.SelfIntersectingPairs, subLin.SelfIntersectingPairs);
            Assert.Equal(1, subLin.Stage5LocalizedPlanesSkipped);
        }

        [Fact]
        public void LazyRegionIndex_SkipsUnusedEntries_OrderIndependent_ReuseAndSimilarityInvariant()
        {
            // Scene exercising all three lazy index consumers (walkTriPlane, walkPlanePlane, planeActive[p])
            // while ALSO containing non-isolated certified planes whose 2D CoplanarRegionIndex is never needed:
            // innerBox (18 tris/face; 18*18=324 <= SmallProxyPairExpand) sits strictly inside boxA's 3D box so all 6
            // of its faces hit boxA in broad-phase (certified, not isolated), touch zero other triangles, and expand
            // adjacent-face pairs via leaves -> NeedsIndex stays false for all 6 innerBox faces!
            // Meanwhile z = 2 is active (planeActive), boxC (50 tris/face) triggers walkPlanePlane, and sp pierces
            // boxA's non-active x = 0 face (uniquely requiring walkTriPlane marking).
            DMesh3 boxA = FineBox(0, 0, 0, 4, 4, 2, 4);               // 18 tris/face
            DMesh3 innerBox = FineBox(0.5, 0.5, 0.25, 1.5, 1.5, 1.75, 4); // 18 tris/face; strictly inside boxA -> 6 certified, 0 indexed
            DMesh3 boxB = FineBox(1, 1, 2, 3, 3, 4, 4);               // 18 tris/face; shares z = 2 with boxA (active plane!)
            DMesh3 boxC = FineBox(2.5, 2.5, 1, 5.5, 5.5, 3, 6);       // 50 tris/face; crosses boxA & boxB (walkPlanePlane!)
            DMesh3 sp = new Sphere3Generator_NormalizedCube() { Radius = 0.4, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sp, new Vector3d(0.0, 0.5, 1.0)); // pierces boxA x = 0 only (walkTriPlane!)
            var inputs = new List<DMesh3> { boxA, innerBox, boxB, boxC, sp };

            var arrLeg = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false, KeepCandidatePairs = true
            };
            arrLeg.Compute();
            string hLeg = ArrangementHash(arrLeg);

            var arrLin = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, KeepCandidatePairs = true
            };
            arrLin.Compute();
            Assert.Equal(hLeg, ArrangementHash(arrLin));
            Assert.Equal(arrLeg.SelfIntersectingPairs, arrLin.SelfIntersectingPairs);
            Assert.True(arrLin.UsedLinearCoplanarPairs);
            Assert.True(arrLin.HasActiveCoplanarPlanes);
            Assert.True(arrLin.Stage5EntriesCertified > 0);
            Assert.True(arrLin.Stage5IndicesBuilt > 0);
            Assert.True(arrLin.Stage5IndicesBuilt < arrLin.Stage5EntriesCertified,
                $"Expected lazy index build to skip unused certified entries, got built={arrLin.Stage5IndicesBuilt} vs certified={arrLin.Stage5EntriesCertified}");

            // Build-order independence (coordinator req 3): reverse lazy build order in both parallel and serial modes.
            var arrRevPar = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0,
                KeepCandidatePairs = true, ReverseLazyIndexBuildOrderForTests = true
            };
            arrRevPar.Compute();
            Assert.Equal(hLeg, ArrangementHash(arrRevPar));
            Assert.Equal(arrLin.SelfIntersectingPairs, arrRevPar.SelfIntersectingPairs);
            Assert.Equal(arrLin.Stage5IndicesBuilt, arrRevPar.Stage5IndicesBuilt);
            Assert.Equal(arrLin.IntersectingPairs, arrRevPar.IntersectingPairs);
            Assert.NotNull(arrLin.ActivePlaneCutLists);
            Assert.NotNull(arrRevPar.ActivePlaneCutLists);
            Assert.Equal(arrLin.ActivePlaneCutLists.Length, arrRevPar.ActivePlaneCutLists.Length);
            for (int ap = 0; ap < arrLin.ActivePlaneCutLists.Length; ++ap)
                Assert.Equal(arrLin.ActivePlaneCutLists[ap], arrRevPar.ActivePlaneCutLists[ap]);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                var arrSerAsc = new ExactMeshArrangement(inputs) {
                    SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0,
                    ReverseLazyIndexBuildOrderForTests = false
                };
                var arrSerDesc = new ExactMeshArrangement(inputs) {
                    SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0,
                    ReverseLazyIndexBuildOrderForTests = true
                };
                arrSerAsc.Compute();
                arrSerDesc.Compute();
                Assert.Equal(hLeg, ArrangementHash(arrSerAsc));
                Assert.Equal(hLeg, ArrangementHash(arrSerDesc));
                Assert.Equal(arrSerAsc.IntersectingPairs, arrSerDesc.IntersectingPairs);
                Assert.Equal(arrSerAsc.Stage5IndicesBuilt, arrSerDesc.Stage5IndicesBuilt);

                foreach (int order in new[] { -1, 1 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    var arrOrd = new ExactMeshArrangement(inputs) {
                        SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
                    };
                    arrOrd.Compute();
                    Assert.Equal(hLeg, ArrangementHash(arrOrd));
                    Assert.Equal(arrLin.SelfIntersectingPairs, arrOrd.SelfIntersectingPairs);
                    Assert.Equal(arrLin.IntersectingPairs, arrOrd.IntersectingPairs);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Instance reuse: toggling LinearCoplanarPairs off must reset all Stage 5 counters to 0 (kills omitting reset).
            int origCert = arrLin.Stage5EntriesCertified;
            int origBuilt = arrLin.Stage5IndicesBuilt;
            arrLin.LinearCoplanarPairs = false;
            arrLin.Compute();
            Assert.Equal(hLeg, ArrangementHash(arrLin));
            Assert.False(arrLin.UsedLinearCoplanarPairs);
            Assert.Equal(0, arrLin.Stage5EntriesCertified);
            Assert.Equal(0, arrLin.Stage5IndicesBuilt);
            Assert.Equal(0, arrLin.Stage5MeshesSkippedIsolated);
            Assert.Equal(0, arrLin.Stage5SingleMeshPlanesSkipped);
            Assert.Equal(0, arrLin.Stage5LocalizedPlanesSkipped);

            arrLin.LinearCoplanarPairs = true; arrLin.LinearProxyCostRatio = 0;
            arrLin.Compute();
            Assert.Equal(hLeg, ArrangementHash(arrLin));
            Assert.True(arrLin.UsedLinearCoplanarPairs);
            Assert.Equal(origCert, arrLin.Stage5EntriesCertified);
            Assert.Equal(origBuilt, arrLin.Stage5IndicesBuilt);

            // Review finding 2: cancelling a reused instance before find_intersections() must still clear
            // UsedLinearCoplanarPairs and all Stage 5 diagnostics (kills M20: omitting reset in reset_run_state).
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                arrLin.Cancellation = cts.Token;
                arrLin.Compute();
                Assert.False(arrLin.UsedLinearCoplanarPairs);
                Assert.Equal(0, arrLin.Stage5EntriesCertified);
                Assert.Equal(0, arrLin.Stage5IndicesBuilt);
                Assert.Equal(0, arrLin.Stage5MeshesSkippedIsolated);
                Assert.Equal(0, arrLin.Stage5SingleMeshPlanesSkipped);
                Assert.Equal(0, arrLin.Stage5LocalizedPlanesSkipped);
                Assert.Equal(0, arrLin.Stage5ParallelDispatches);
                Assert.Equal(0, arrLin.SmallProxyPairsExpanded);
                Assert.Null(arrLin.ActivePlaneCutLists);
            }
            arrLin.Cancellation = CancellationToken.None;
            arrLin.Compute();
            Assert.Equal(hLeg, ArrangementHash(arrLin));
            Assert.True(arrLin.UsedLinearCoplanarPairs);
            Assert.Equal(origCert, arrLin.Stage5EntriesCertified);
            Assert.Equal(origBuilt, arrLin.Stage5IndicesBuilt);

            // ExactMeshBoolean output bits, clean check, and full Similarity.All() invariance (including UTM & rotated frames).
            var bLeg = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
            var bLin = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0 };
            Assert.True(bLeg.Compute(), bLeg.Error);
            Assert.True(bLin.Compute(), bLin.Error);
            ResultChecks.AssertClean(bLin.Result);
            string hBool = MeshHash(bLeg.Result);
            Assert.Equal(hBool, MeshHash(bLin.Result));

            foreach (Similarity s in Similarity.All()) {
                if (s == Similarity.Identity)
                    continue;
                var xInputs = inputs.Select(m => Invariance.Transformed(m, s)).ToList();
                var xLeg = new ExactMeshBoolean(xInputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
                var xBool = new ExactMeshBoolean(xInputs, Ops.Union) { ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0 };
                Assert.True(xLeg.Compute(), $"{s.Name} legacy: {xLeg.Error}");
                Assert.True(xBool.Compute(), $"{s.Name} stage5: {xBool.Error}");
                ResultChecks.AssertClean(xBool.Result);
                Assert.Equal(MeshHash(xLeg.Result), MeshHash(xBool.Result));
                if (s.IsExact) {
                    Assert.Equal(origCert, xBool.Arrangement.Stage5EntriesCertified);
                    Assert.Equal(origBuilt, xBool.Arrangement.Stage5IndicesBuilt);
                    Assert.Equal(hBool, MeshHash(Invariance.MappedBack(xBool.Result, s)));
                }
            }
        }

        [Fact]
        public void FaultInjection_LazyIndexFailure_FallsBackCleanlyToLegacy_BitIdentical()
        {
            // Coordinator req 3: force lazy TryBuild == null on a scene that already emitted self and leaf pairs
            // before Step 4b; verify clean fallback (pairs.Clear(), selfCount = 0) produces bit-identical results.
            DMesh3 selfMesh = FineBox(0, 0, 0, 3, 3, 2, 3);
            MeshEditor.Append(selfMesh, FineBox(1, 1, 0.5, 4, 4, 2.5, 3));
            DMesh3 topBox = FineBox(0.5, 0.5, 2, 3.5, 3.5, 4, 6);
            DMesh3 sp = new Sphere3Generator_NormalizedCube() { Radius = 0.7, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sp, new Vector3d(1.5, 1.5, 2.0));
            var inputs = new List<DMesh3> { selfMesh, topBox, sp };

            var leg = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            leg.Compute();

            var ok = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            ok.Compute();
            Assert.Equal(ArrangementHash(leg), ArrangementHash(ok));
            Assert.True(ok.UsedLinearCoplanarPairs);
            Assert.True(ok.Stage5IndicesBuilt > 0);
            Assert.True(ok.SelfIntersectingPairs > 0);

            var fault = new ExactMeshArrangement(inputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0,
                ForceLazyIndexFailureForTests = true
            };
            fault.Compute();
            Assert.Equal(ArrangementHash(leg), ArrangementHash(fault));
            Assert.Equal(leg.SelfIntersectingPairs, fault.SelfIntersectingPairs);
            Assert.Equal(leg.IntersectingPairs, fault.IntersectingPairs);
            Assert.Equal(leg.CandidatePairs, fault.CandidatePairs);
            Assert.False(fault.UsedLinearCoplanarPairs);
            Assert.True(fault.Stage5EntriesCertified > 0);
            Assert.Equal(0, fault.Stage5IndicesBuilt);

            // Reuse recovery after fault-injection: clearing the hook restores Stage 5 cleanly.
            fault.ForceLazyIndexFailureForTests = false;
            fault.Compute();
            Assert.Equal(ArrangementHash(leg), ArrangementHash(fault));
            Assert.True(fault.UsedLinearCoplanarPairs);
            Assert.Equal(ok.Stage5IndicesBuilt, fault.Stage5IndicesBuilt);
        }
    }
}

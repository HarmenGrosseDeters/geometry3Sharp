using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="LayeredTetMesher"/> (exact 2.5D layered prism-to-tet mesher, issue #2964):
    /// zero thin-slab volume drift, zero boundary deviation (vertices + centroids), exact conforming
    /// inter-layer interfaces, pinch-outs (including disconnected vertex/edge-touching islands),
    /// node-wise terrain cuts, Similarity.All2D() invariance, determinism, MaxTets cap, and real Hambach DGM1.
    /// </summary>
    public class LigniteLayeredTetTests
    {
        readonly ITestOutputHelper _out;
        public LigniteLayeredTetTests(ITestOutputHelper o) { _out = o; }

        static GeoGrid MakeGrid(double x0, double y0, double cell, int nx, int ny, Func<double, double, double> zFn)
        {
            var g = new GeoGrid(x0, y0, cell, nx, ny);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    g.Z[j * nx + i] = (float)zFn(x0 + i * cell, y0 + j * cell);
            return g;
        }

        /// <summary> Independent analytical prism-volume oracle matching GeoGrid.ToMesh() diagonals. </summary>
        static double PrismOracle(GeoLayer l, Func<double, double, double> terrainTopZ = null, double minThicknessM = 0.0)
        {
            double cell2 = l.Top.Cell * l.Top.Cell, s = 0.0;
            int nx = l.Top.Nx, ny = l.Top.Ny;
            double T(int q)
            {
                int i = q % nx, j = q / nx;
                double x = l.Top.X0 + i * l.Top.Cell, y = l.Top.Y0 + j * l.Top.Cell;
                double zt = l.Top.Z[q];
                double zb = l.Base != null ? l.Base.Z[q] : zt - GeologyModel.FloorBelowM;
                if (terrainTopZ != null) {
                    double tz = terrainTopZ(x, y);
                    zt = Math.Min(zt, tz);
                    zb = Math.Min(zb, tz);
                }
                double th = zt - zb;
                return th > minThicknessM ? th : 0.0;
            }
            for (int j = 0; j + 1 < ny; ++j) {
                for (int i = 0; i + 1 < nx; ++i) {
                    int q00 = j * nx + i, q10 = q00 + 1, q01 = q00 + nx, q11 = q01 + 1;
                    s += 0.5 * cell2 * (T(q00) + T(q10) + T(q11)) / 3.0;
                    s += 0.5 * cell2 * (T(q00) + T(q11) + T(q01)) / 3.0;
                }
            }
            return s;
        }

        static (double vol, int inverted) TetMeshVolume(TetMesh3 tets)
        {
            double vol = 0.0, comp = 0.0;
            int inverted = 0;
            foreach (var t in tets.Tets) {
                Vector3d a = tets.Vertices[t.a];
                double tv = (tets.Vertices[t.b] - a).Cross(tets.Vertices[t.c] - a).Dot(tets.Vertices[t.d] - a) / 6.0;
                if (tv <= 0.0) inverted++;
                double s = vol + tv;
                comp += Math.Abs(vol) >= Math.Abs(tv) ? (vol - s) + tv : (tv - s) + vol;
                vol = s;
            }
            return (vol + comp, inverted);
        }

        static double Dist(DMeshAABBTree3 tree, Vector3d p)
        {
            tree.FindNearestTriangle(p, out double d2);
            return Math.Sqrt(d2);
        }

        static void AssertValidZeroDrift(TetMesh3 tets, DMesh3 refSolid, double oracleVol, string tag)
        {
            string why = TetMeshQuality.NotValidReason(tets);
            Assert.True(why == null, $"{tag}: invalid tet mesh: {why}");
            Assert.True(tets.Tets.Count > 0, $"{tag}: empty tet mesh");

            var (vol, inverted) = TetMeshVolume(tets);
            Assert.Equal(0, inverted);
            double drift = Math.Abs(vol - oracleVol) / Math.Max(1e-12, oracleVol);
            Assert.True(drift < 1e-12, $"{tag}: volume drift {drift:E3} (got {vol:F3}, expected {oracleVol:F3})");

            // Boundary deviation in both directions (vertices AND triangle centroids) against the layer solid
            var surf = tets.ToSurfaceMesh();
            var treeIn = new DMeshAABBTree3(refSolid, true);
            var treeOut = new DMeshAABBTree3(surf, true);
            double devOut = 0.0, devIn = 0.0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int v in surf.VertexIndices()) devOut = Math.Max(devOut, Dist(treeIn, surf.GetVertex(v)));
            foreach (int t in surf.TriangleIndices()) {
                surf.GetTriVertices(t, ref a, ref b, ref c);
                devOut = Math.Max(devOut, Dist(treeIn, (a + b + c) / 3.0));
            }
            foreach (int v in refSolid.VertexIndices()) devIn = Math.Max(devIn, Dist(treeOut, refSolid.GetVertex(v)));
            foreach (int t in refSolid.TriangleIndices()) {
                refSolid.GetTriVertices(t, ref a, ref b, ref c);
                devIn = Math.Max(devIn, Dist(treeOut, (a + b + c) / 3.0));
            }
            double diag = Math.Max(1.0, refSolid.CachedBounds.DiagonalLength);
            double tol = 1e-8 * diag;
            Assert.True(devOut < tol, $"{tag}: boundary->input deviation {devOut:E3} m (tol {tol:E3} m)");
            Assert.True(devIn < tol, $"{tag}: input->boundary deviation {devIn:E3} m (tol {tol:E3} m)");
        }

        [Fact]
        public void ThinSlab_ZeroVolumeDrift_ZeroBoundaryDeviation_AndValidTetMesh()
        {
            // Exact #2964 geometry: 6000 x 6000 x 70 m flat slab (alpha-wrap had 15.5% drift & 9.19 m deviation).
            var layer = new GeoLayer {
                Name = "Seam", Cls = 3,
                Top = MakeGrid(0.0, 0.0, 1000.0, 7, 7, (x, y) => 70.0),
                Base = MakeGrid(0.0, 0.0, 1000.0, 7, 7, (x, y) => 0.0)
            };
            var model = new GeologyModel();
            model.Layers.Add(layer);

            var sw = Stopwatch.StartNew();
            var res = LayeredTetMesher.Build(model);
            sw.Stop();

            double oracle = 6000.0 * 6000.0 * 70.0;
            Assert.Equal(6 * 6 * 2 * 3, res.Mesh.Tets.Count); // 216 tets
            Assert.Equal(0, res.DegenerateSkipped);
            Assert.All(res.TetMaterialClass, c => Assert.Equal(3, c));
            AssertValidZeroDrift(res.Mesh, model.BuildLayerSolid(0), oracle, "ThinSlab 6000x6000x70");
            Assert.True(Math.Abs(res.LayerVolumeM3[0] - oracle) / oracle < 1e-12);

            // BuildSingleLayer convenience helper matches Build bit-for-bit
            var single = LayeredTetMesher.BuildSingleLayer(layer);
            Assert.Equal(res.Mesh.Vertices, single.Mesh.Vertices);
            Assert.Equal(res.Mesh.Tets, single.Mesh.Tets);
            Assert.Equal(res.Mesh.BoundaryTriangles, single.Mesh.BoundaryTriangles);
            _out.WriteLine($"ThinSlab 6000x6000x70: {res.Mesh.Tets.Count} tets in {sw.Elapsed.TotalMilliseconds:F2} ms, drift=0%, dev=0 m");
        }

        [Fact]
        public void MultiLayerColumn_SharesExactInterfaces_AndExtractsValidLayers()
        {
            double x0 = 100.0, y0 = 200.0, cell = 50.0;
            int nx = 7, ny = 6;
            Func<double, double, double> h0 = (x, y) => 120.0 + 5.0 * Math.Sin(x * 0.02) + 3.0 * Math.Cos(y * 0.025);
            Func<double, double, double> h1 = (x, y) => 60.0 + 4.0 * Math.Sin(x * 0.02);
            Func<double, double, double> h2 = (x, y) => h1(x, y) - 25.0; // Upper seam
            Func<double, double, double> h3 = (x, y) => h2(x, y) - 4.0;  // Thin 4 m parting
            Func<double, double, double> h4 = (x, y) => h3(x, y) - 41.0; // Lower seam

            var g0 = MakeGrid(x0, y0, cell, nx, ny, h0);
            var g1 = MakeGrid(x0, y0, cell, nx, ny, h1);
            var g2 = MakeGrid(x0, y0, cell, nx, ny, h2);
            var g3 = MakeGrid(x0, y0, cell, nx, ny, h3);
            var g4 = MakeGrid(x0, y0, cell, nx, ny, h4);

            var model = new GeologyModel();
            model.Layers.Add(new GeoLayer { Name = "Overburden", Cls = 1, Top = g0, Base = g1 });
            model.Layers.Add(new GeoLayer { Name = "SeamUpper", Cls = 3, Top = g1, Base = g2 });
            model.Layers.Add(new GeoLayer { Name = "Parting", Cls = 2, Top = g2, Base = g3 });
            model.Layers.Add(new GeoLayer { Name = "SeamLower", Cls = 3, Top = g3, Base = g4 });

            var res = LayeredTetMesher.Build(model);
            Assert.Equal(4, res.LayerCount);
            Assert.Null(TetMeshQuality.NotValidReason(res.Mesh));
            // 5 horizons * nx * ny shared vertices (zero duplicated interface nodes)
            Assert.Equal(5 * nx * ny, res.Mesh.Vertices.Count);
            Assert.Equal(4 * (nx - 1) * (ny - 1) * 6, res.Mesh.Tets.Count);

            // Verify TetMaterialClass matches each tet's layer Cls
            for (int c = 0; c < res.Mesh.Tets.Count; ++c)
                Assert.Equal(model.Layers[res.TetLayerIndex[c]].Cls, res.TetMaterialClass[c]);

            double sumOracle = 0.0;
            for (int k = 0; k < 4; ++k) {
                double ov = PrismOracle(model.Layers[k]);
                sumOracle += ov;
                Assert.True(Math.Abs(res.LayerVolumeM3[k] - ov) / ov < 1e-12, $"layer {k} volume drift");
                var sub = res.ExtractLayer(k);
                AssertValidZeroDrift(sub, model.BuildLayerSolid(k), ov, $"ExtractLayer[{k}] {model.Layers[k].Name}");
            }
            Assert.True(Math.Abs(res.TotalVolumeM3 - sumOracle) / sumOracle < 1e-12);
            Assert.Throws<ArgumentOutOfRangeException>(() => res.ExtractLayer(-1));
            Assert.Throws<ArgumentOutOfRangeException>(() => res.ExtractLayer(4));
        }

        [Fact]
        public void PinchOut_OneTwoThreeCorners_AndDisconnectedIslands_StayValidManifold()
        {
            // 1. Mixed 1-, 2-, and 3-corner pinch-out sandwiched between overburden and bedrock
            var topOB = MakeGrid(0, 0, 100, 3, 2, (x, y) => 100.0);
            var botBR = MakeGrid(0, 0, 100, 3, 2, (x, y) => 0.0);
            var seamTop = MakeGrid(0, 0, 100, 3, 2, (x, y) => (x, y) switch {
                (0, 0) => 40.0, (100, 0) => 40.0, (200, 0) => 40.0,
                (0, 100) => 60.0, (100, 100) => 50.0, _ => 40.0
            });
            var seamBot = MakeGrid(0, 0, 100, 3, 2, (x, y) => 40.0);

            var model = new GeologyModel();
            model.Layers.Add(new GeoLayer { Name = "Overburden", Cls = 1, Top = topOB, Base = seamTop });
            model.Layers.Add(new GeoLayer { Name = "PinchingSeam", Cls = 3, Top = seamTop, Base = seamBot });
            model.Layers.Add(new GeoLayer { Name = "Bedrock", Cls = 2, Top = seamBot, Base = botBR });

            var res = LayeredTetMesher.Build(model);
            Assert.Null(TetMeshQuality.NotValidReason(res.Mesh));
            Assert.True(res.DegenerateSkipped > 0);

            double seamOracle = PrismOracle(model.Layers[1]);
            double sumOracle = PrismOracle(model.Layers[0]) + seamOracle + PrismOracle(model.Layers[2]);
            Assert.Equal(200.0 * 100.0 * 100.0, sumOracle, 6);
            Assert.True(Math.Abs(res.TotalVolumeM3 - sumOracle) / sumOracle < 1e-12);
            Assert.True(Math.Abs(res.LayerVolumeM3[1] - seamOracle) / seamOracle < 1e-12);

            // Independently verify the extracted seam mesh's own volume and validity (fixes duplicate assertion finding)
            var seamSub = res.ExtractLayer(1);
            Assert.Null(TetMeshQuality.NotValidReason(seamSub));
            var (subVol, subInv) = TetMeshVolume(seamSub);
            Assert.Equal(0, subInv);
            Assert.True(Math.Abs(subVol - seamOracle) / seamOracle < 1e-12, $"extracted seam vol {subVol} vs oracle {seamOracle}");

            // 2. Disconnected pinch-out islands touching only at a SINGLE VERTEX (q11 = (100, 100))
            var obTopV = MakeGrid(0, 0, 100, 3, 3, (x, y) => 100.0);
            var brBotV = MakeGrid(0, 0, 100, 3, 3, (x, y) => 0.0);
            var islBotV = MakeGrid(0, 0, 100, 3, 3, (x, y) => 40.0);
            var islTopV = MakeGrid(0, 0, 100, 3, 3, (x, y) => (x == 0 && y == 0) || (x == 200 && y == 200) ? 55.0 : 40.0);
            var islLayerV = new GeoLayer { Name = "VertexIslands", Cls = 3, Top = islTopV, Base = islBotV };
            var islSingleV = LayeredTetMesher.BuildSingleLayer(islLayerV);
            Assert.Null(TetMeshQuality.NotValidReason(islSingleV.Mesh));
            Assert.True(Math.Abs(TetMeshVolume(islSingleV.Mesh).vol - PrismOracle(islLayerV)) / PrismOracle(islLayerV) < 1e-12);

            var islStackV = new GeologyModel();
            islStackV.Layers.Add(new GeoLayer { Name = "OB", Cls = 1, Top = obTopV, Base = islTopV });
            islStackV.Layers.Add(islLayerV);
            islStackV.Layers.Add(new GeoLayer { Name = "BR", Cls = 2, Top = islBotV, Base = brBotV });
            var islStackResV = LayeredTetMesher.Build(islStackV);
            Assert.Null(TetMeshQuality.NotValidReason(islStackResV.Mesh));
            var islExtV = islStackResV.ExtractLayer(1);
            Assert.Null(TetMeshQuality.NotValidReason(islExtV));
            Assert.True(Math.Abs(TetMeshVolume(islExtV).vol - PrismOracle(islLayerV)) / PrismOracle(islLayerV) < 1e-12);

            // 3. Disconnected pinch-out islands touching across a pinched EDGE (q10-q11)
            var islTopE = MakeGrid(0, 0, 100, 3, 2, (x, y) => (x == 0 && y == 0) || (x == 200 && y == 100) ? 55.0 : 40.0);
            var islBotE = MakeGrid(0, 0, 100, 3, 2, (x, y) => 40.0);
            var islLayerE = new GeoLayer { Name = "EdgeIslands", Cls = 3, Top = islTopE, Base = islBotE };
            var islSingleE = LayeredTetMesher.BuildSingleLayer(islLayerE);
            Assert.Null(TetMeshQuality.NotValidReason(islSingleE.Mesh));
            Assert.True(Math.Abs(TetMeshVolume(islSingleE.Mesh).vol - PrismOracle(islLayerE)) / PrismOracle(islLayerE) < 1e-12);
        }

        [Fact]
        public void NegativeZero_MinThickness_NullBase_InvertedClamp_AndLayerGap()
        {
            // -0.0f and +0.0f on touching interface must deduplicate to one shared vertex ID
            var gTop = MakeGrid(0, 0, 50, 3, 3, (x, y) => 20.0);
            var gMidPos = MakeGrid(0, 0, 50, 3, 3, (x, y) => 0.0);
            var gMidNeg = new GeoGrid(0, 0, 50, 3, 3);
            Array.Fill(gMidNeg.Z, -0.0f);
            var gBot = MakeGrid(0, 0, 50, 3, 3, (x, y) => -20.0);
            var negZeroModel = new GeologyModel();
            negZeroModel.Layers.Add(new GeoLayer { Name = "Upper", Cls = 1, Top = gTop, Base = gMidPos });
            negZeroModel.Layers.Add(new GeoLayer { Name = "Lower", Cls = 3, Top = gMidNeg, Base = gBot });
            var nzRes = LayeredTetMesher.Build(negZeroModel);
            Assert.Null(TetMeshQuality.NotValidReason(nzRes.Mesh));
            Assert.Equal(3 * 9, nzRes.Mesh.Vertices.Count); // 27 shared verts (not 36!)

            // Deepest layer with Base == null goes down by FloorBelowM
            var nullBaseModel = new GeologyModel();
            nullBaseModel.Layers.Add(new GeoLayer { Name = "Bedrock", Cls = 1, Top = gTop, Base = null });
            var nbRes = LayeredTetMesher.Build(nullBaseModel);
            Assert.Null(TetMeshQuality.NotValidReason(nbRes.Mesh));
            double nbOracle = 100.0 * 100.0 * GeologyModel.FloorBelowM;
            Assert.True(Math.Abs(nbRes.LayerVolumeM3[0] - nbOracle) / nbOracle < 1e-12);

            // minThicknessM > 0 drops a thin 4 m parting cleanly while keeping surrounding layers valid
            var mThin = new GeologyModel();
            mThin.Layers.Add(new GeoLayer { Name = "Top", Cls = 1, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 50.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 24.0) });
            mThin.Layers.Add(new GeoLayer { Name = "Thin", Cls = 2, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 24.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 20.0) });
            mThin.Layers.Add(new GeoLayer { Name = "Bot", Cls = 3, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 20.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 0.0) });
            var thinRes = LayeredTetMesher.Build(mThin, minThicknessM: 5.0);
            Assert.Null(TetMeshQuality.NotValidReason(thinRes.Mesh));
            Assert.Equal(0.0, thinRes.LayerVolumeM3[1]);
            Assert.True(thinRes.DegenerateSkipped > 0);
            Assert.True(Math.Abs(thinRes.LayerVolumeM3[0] - PrismOracle(mThin.Layers[0], minThicknessM: 5.0)) < 1e-6);

            // Non-adjacent gap between layers remains valid
            var gapModel = new GeologyModel();
            gapModel.Layers.Add(new GeoLayer { Name = "Upper", Cls = 1, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 100.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 70.0) });
            gapModel.Layers.Add(new GeoLayer { Name = "Lower", Cls = 3, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 40.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 10.0) });
            var gapRes = LayeredTetMesher.Build(gapModel);
            Assert.Null(TetMeshQuality.NotValidReason(gapRes.Mesh));
            Assert.Equal(2 * 3 * 3 * 2, gapRes.Mesh.Vertices.Count); // 36 disjoint verts

            // Inverted layer bounds (zb > zt) clamp cleanly to zero thickness
            var invModel = new GeologyModel();
            invModel.Layers.Add(new GeoLayer { Name = "Inv", Cls = 3, Top = MakeGrid(0, 0, 50, 3, 3, (x, y) => 10.0), Base = MakeGrid(0, 0, 50, 3, 3, (x, y) => 20.0) });
            var invRes = LayeredTetMesher.Build(invModel);
            Assert.Empty(invRes.Mesh.Tets);
            Assert.Equal(0.0, invRes.TotalVolumeM3);
            Assert.True(invRes.DegenerateSkipped > 0);
        }

        [Fact]
        public void TerrainCut_ClipsLayersNodeWise_AndExtractsValidLayers()
        {
            var g0 = MakeGrid(0, 0, 50, 5, 5, (x, y) => 100.0);
            var g1 = MakeGrid(0, 0, 50, 5, 5, (x, y) => 60.0);
            var g2 = MakeGrid(0, 0, 50, 5, 5, (x, y) => 20.0);
            var model = new GeologyModel();
            model.Layers.Add(new GeoLayer { Name = "Overburden", Cls = 1, Top = g0, Base = g1 });
            model.Layers.Add(new GeoLayer { Name = "Seam", Cls = 3, Top = g1, Base = g2 });

            // Pit slope cutting linearly from z=110 (uncut) down to z=10 (below seam base)
            Func<double, double, double> terr = (x, y) => 110.0 - 0.5 * x;
            var res = LayeredTetMesher.Build(model, terrainTopZ: terr);
            Assert.Null(TetMeshQuality.NotValidReason(res.Mesh));
            for (int k = 0; k < 2; ++k) {
                double ov = PrismOracle(model.Layers[k], terr);
                Assert.True(Math.Abs(res.LayerVolumeM3[k] - ov) / ov < 1e-12, $"cut layer {k} drift");
                var sub = res.ExtractLayer(k);
                Assert.Null(TetMeshQuality.NotValidReason(sub));
                Assert.True(Math.Abs(TetMeshVolume(sub).vol - ov) / ov < 1e-12, $"cut extract {k} drift");
            }
        }

        [Fact]
        public void Similarity_All2D_NonRotated_AndDeterminism()
        {
            var baseTop = MakeGrid(0, 0, 100, 4, 4, (x, y) => 80.0 + 0.05 * x);
            var baseBot = MakeGrid(0, 0, 100, 4, 4, (x, y) => 30.0);
            var baseModel = new GeologyModel();
            baseModel.Layers.Add(new GeoLayer { Name = "Seam", Cls = 3, Top = baseTop, Base = baseBot });
            var refRes = LayeredTetMesher.Build(baseModel);
            var dupRes = LayeredTetMesher.Build(baseModel);

            // Bit-for-bit determinism
            Assert.Equal(refRes.Mesh.Vertices, dupRes.Mesh.Vertices);
            Assert.Equal(refRes.Mesh.Tets, dupRes.Mesh.Tets);
            Assert.Equal(refRes.Mesh.BoundaryTriangles, dupRes.Mesh.BoundaryTriangles);
            Assert.Equal(refRes.LayerVolumeM3, dupRes.LayerVolumeM3);

            foreach (var s in Similarity.All2D()) {
                if (!s.Rotation.EpsilonEqual(Matrix3d.Identity, 0)) continue;
                double sc = s.Scale;
                var m = new GeologyModel();
                var t = new GeoGrid(s.Translation.x, s.Translation.y, 100.0 * sc, 4, 4);
                var b = new GeoGrid(s.Translation.x, s.Translation.y, 100.0 * sc, 4, 4);
                for (int q = 0; q < 16; ++q) {
                    t.Z[q] = (float)(baseTop.Z[q] * sc + s.Translation.z);
                    b.Z[q] = (float)(baseBot.Z[q] * sc + s.Translation.z);
                }
                m.Layers.Add(new GeoLayer { Name = "Seam", Cls = 3, Top = t, Base = b });
                var r = LayeredTetMesher.Build(m);
                Assert.Null(TetMeshQuality.NotValidReason(r.Mesh));
                Assert.Equal(refRes.Mesh.Tets, r.Mesh.Tets);
                if (s.IsExact) {
                    for (int i = 0; i < refRes.Mesh.Vertices.Count; ++i)
                        Assert.Equal(refRes.Mesh.Vertices[i] * sc, r.Mesh.Vertices[i]);
                    Assert.Equal(refRes.TotalVolumeM3 * sc * sc * sc, r.TotalVolumeM3);
                } else {
                    double expected = refRes.TotalVolumeM3 * sc * sc * sc;
                    Assert.True(Math.Abs(r.TotalVolumeM3 - expected) / expected < 1e-6, s.Name);
                }
            }
        }

        [Fact]
        public void Validation_MaxTets_Overlap_NonFinite_AllGridMismatches_AndOverflow()
        {
            var g0 = MakeGrid(0, 0, 100, 3, 3, (x, y) => 100.0);
            var g1 = MakeGrid(0, 0, 100, 3, 3, (x, y) => 60.0);
            var g2 = MakeGrid(0, 0, 100, 3, 3, (x, y) => 70.0);
            var g3 = MakeGrid(0, 0, 100, 3, 3, (x, y) => 20.0);

            Assert.Equal(20_000_000L, LayeredTetMesher.MaxTets);
            Assert.Throws<ArgumentNullException>(() => LayeredTetMesher.Build(null));
            Assert.Throws<ArgumentNullException>(() => LayeredTetMesher.BuildSingleLayer(null));
            Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(new GeologyModel()));

            // maxTets exact boundary: 3x3 single layer emits exactly 2*2*6 = 24 tets
            var ok = new GeologyModel();
            ok.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = g0, Base = g1 });
            Assert.Equal(24, LayeredTetMesher.Build(ok, maxTets: 24).Mesh.Tets.Count);
            Assert.Throws<ArgumentOutOfRangeException>(() => LayeredTetMesher.Build(ok, maxTets: 23));
            Assert.Throws<ArgumentOutOfRangeException>(() => LayeredTetMesher.Build(ok, maxTets: 0));

            // 2000x2000 single layer exceeds default MaxTets upfront without allocating 4M column lists
            var hugeGrid = new GeoGrid(0, 0, 10, 2000, 2000);
            var hugeModel = new GeologyModel();
            hugeModel.Layers.Add(new GeoLayer { Name = "Huge", Cls = 1, Top = hugeGrid, Base = hugeGrid });
            Assert.Throws<ArgumentOutOfRangeException>(() => LayeredTetMesher.Build(hugeModel));

            // Coordinate extent overflow to Infinity
            var infExtent = new GeoModelHolder(new GeoGrid(1e308, 0, 1e308, 3, 3), new GeoGrid(1e308, 0, 1e308, 3, 3)).Model;
            Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(infExtent));

            // nx < 2 / ny < 2
            var smallX = new GeologyModel();
            smallX.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = MakeGrid(0, 0, 10, 1, 3, (x, y) => 10.0) });
            Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(smallX));
            var smallY = new GeologyModel();
            smallY.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = MakeGrid(0, 0, 10, 3, 1, (x, y) => 10.0) });
            Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(smallY));

            // Vertical overlap
            var overlap = new GeologyModel();
            overlap.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = g0, Base = g1 });
            overlap.Layers.Add(new GeoLayer { Name = "B", Cls = 3, Top = g2, Base = g3 });
            Assert.Throws<InvalidOperationException>(() => LayeredTetMesher.Build(overlap));

            // All 5 CheckGridMatches fields
            foreach (var badBase in new[] {
                MakeGrid(0, 0, 50, 3, 3, (x, y) => 60.0),   // Cell
                MakeGrid(1, 0, 100, 3, 3, (x, y) => 60.0),  // X0
                MakeGrid(0, 1, 100, 3, 3, (x, y) => 60.0),  // Y0
                MakeGrid(0, 0, 100, 4, 3, (x, y) => 60.0),  // Nx
                MakeGrid(0, 0, 100, 3, 4, (x, y) => 60.0),  // Ny
            }) {
                var mismatch = new GeologyModel();
                mismatch.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = g0, Base = badBase });
                Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(mismatch));
            }

            // Non-finite top & base (NaN & Infinity)
            var nanTop = MakeGrid(0, 0, 100, 3, 3, (x, y) => 100.0); nanTop.Z[4] = float.NaN;
            var infBot = MakeGrid(0, 0, 100, 3, 3, (x, y) => 60.0); infBot.Z[4] = float.NegativeInfinity;
            var mNan = new GeologyModel(); mNan.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = nanTop, Base = g1 });
            var mInf = new GeologyModel(); mInf.Layers.Add(new GeoLayer { Name = "A", Cls = 1, Top = g0, Base = infBot });
            Assert.Throws<InvalidOperationException>(() => LayeredTetMesher.Build(mNan));
            Assert.Throws<InvalidOperationException>(() => LayeredTetMesher.Build(mInf));

            Assert.Throws<ArgumentOutOfRangeException>(() => LayeredTetMesher.Build(ok, minThicknessM: -1.0));
            Assert.Throws<ArgumentException>(() => LayeredTetMesher.Build(ok, terrainTopZ: (x, y) => double.NaN));
        }

        readonly struct GeoModelHolder
        {
            public readonly GeologyModel Model;
            public GeoModelHolder(GeoGrid top, GeoGrid bot)
            {
                Model = new GeologyModel();
                Model.Layers.Add(new GeoLayer { Name = "X", Cls = 1, Top = top, Base = bot });
            }
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_AssumedGeology_LayeredTets_ZeroDrift()
        {
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            var model = GeologyModel.BuildAssumed(store, new GeologyModel.AssumedOptions {
                CellM = 200.0, FoldAmplitudeM = 8.0, SecondFaultThrowM = 12.0
            });
            var sw = Stopwatch.StartNew();
            var res = LayeredTetMesher.Build(model);
            sw.Stop();

            string why = TetMeshQuality.NotValidReason(res.Mesh);
            Assert.True(why == null, $"Hambach layered tet mesh invalid: {why}");
            _out.WriteLine($"Hambach 6x6 km assumed geology ({model.Layers.Count} layers, cell 200 m): " +
                           $"{res.Mesh.Vertices.Count} verts, {res.Mesh.Tets.Count} tets, {res.DegenerateSkipped} skipped in {sw.Elapsed.TotalMilliseconds:F1} ms");

            for (int k = 0; k < model.Layers.Count; ++k) {
                double ov = PrismOracle(model.Layers[k]);
                double drift = ov > 0.0 ? Math.Abs(res.LayerVolumeM3[k] - ov) / ov : 0.0;
                _out.WriteLine($"  layer {k} ({model.Layers[k].Name}, cls={model.Layers[k].Cls}): vol={res.LayerVolumeM3[k]:F0} m3, drift={drift:E2}");
                if (ov > 0.0) Assert.True(drift < 1e-12, $"layer {k} drift {drift:E3}");
            }
        }
    }
}

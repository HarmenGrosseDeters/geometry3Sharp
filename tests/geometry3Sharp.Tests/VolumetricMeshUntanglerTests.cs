using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class VolumetricMeshUntanglerTests
    {
        static TetMesh3 MakeTetGrid(int n, out List<int> interiorVids)
        {
            var mesh = new TetMesh3();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;

            interiorVids = new List<int>();
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        mesh.Vertices.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interiorVids.Add(Idx(ix, iy, iz));
                    }

            // 6-tet Kuhn decomposition around diagonal (0,0,0)->(1,1,1): conformal across all grid faces.
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        int v0 = Idx(ix, iy, iz);
                        int v1 = Idx(ix + 1, iy, iz);
                        int v2 = Idx(ix + 1, iy + 1, iz);
                        int v3 = Idx(ix, iy + 1, iz);
                        int v4 = Idx(ix, iy, iz + 1);
                        int v5 = Idx(ix + 1, iy, iz + 1);
                        int v6 = Idx(ix + 1, iy + 1, iz + 1);
                        int v7 = Idx(ix, iy + 1, iz + 1);
                        mesh.Tets.Add(new Index4i(v0, v1, v2, v6));
                        mesh.Tets.Add(new Index4i(v0, v2, v3, v6));
                        mesh.Tets.Add(new Index4i(v0, v3, v7, v6));
                        mesh.Tets.Add(new Index4i(v0, v7, v4, v6));
                        mesh.Tets.Add(new Index4i(v0, v4, v5, v6));
                        mesh.Tets.Add(new Index4i(v0, v5, v1, v6));
                    }

            // Outward boundary triangles matching the Kuhn face diagonals.
            for (int iy = 0; iy < n; iy++)
                for (int ix = 0; ix < n; ix++) {
                    // z = 0 (outward -Z): diagonal v0-v2
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix + 1, iy + 1, 0), Idx(ix + 1, iy, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix, iy + 1, 0), Idx(ix + 1, iy + 1, 0)));
                    // z = n (outward +Z): diagonal v4-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy, n), Idx(ix + 1, iy + 1, n)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy + 1, n), Idx(ix, iy + 1, n)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int ix = 0; ix < n; ix++) {
                    // y = 0 (outward -Y): diagonal v0-v5
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz), Idx(ix + 1, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz + 1), Idx(ix, 0, iz + 1)));
                    // y = n (outward +Y): diagonal v3-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix + 1, n, iz + 1), Idx(ix + 1, n, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix, n, iz + 1), Idx(ix + 1, n, iz + 1)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++) {
                    // x = 0 (outward -X): diagonal v0-v7
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy, iz + 1), Idx(0, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy + 1, iz + 1), Idx(0, iy + 1, iz)));
                    // x = n (outward +X): diagonal v1-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz), Idx(n, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz + 1), Idx(n, iy, iz + 1)));
                }

            return mesh;
        }

        static void MakeHexGrid(int n, out List<Vector3d> verts, out List<int[]> hexes, out List<int> interiorVids)
        {
            verts = new List<Vector3d>();
            hexes = new List<int[]>();
            interiorVids = new List<int>();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;

            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        verts.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interiorVids.Add(Idx(ix, iy, iz));
                    }

            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        hexes.Add(new[] {
                            Idx(ix, iy, iz),
                            Idx(ix + 1, iy, iz),
                            Idx(ix + 1, iy + 1, iz),
                            Idx(ix, iy + 1, iz),
                            Idx(ix, iy, iz + 1),
                            Idx(ix + 1, iy, iz + 1),
                            Idx(ix + 1, iy + 1, iz + 1),
                            Idx(ix, iy + 1, iz + 1)
                        });
                    }
        }

        static void MakeUnitCubeHex(out List<Vector3d> verts, out List<int[]> hexes)
        {
            verts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1)
            };
            hexes = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };
        }

        static TetMesh3 TransformTetMesh(TetMesh3 src, Similarity sim)
        {
            var dst = new TetMesh3();
            foreach (Vector3d v in src.Vertices) dst.Vertices.Add(sim.Apply(v));
            dst.Tets.AddRange(src.Tets);
            dst.BoundaryTriangles.AddRange(src.BoundaryTriangles);
            return dst;
        }

        static double BitDiff(Vector3d a, Vector3d b)
        {
            return Math.Max(Math.Abs(a.x - b.x), Math.Max(Math.Abs(a.y - b.y), Math.Abs(a.z - b.z)));
        }

        [Fact]
        public void TetGrid_SingleInvertedInteriorVertex_UntanglesToValidAndPreservesBoundary()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(2, out interior);
            Assert.Null(TetMeshQuality.NotValidReason(mesh));
            Assert.Single(interior);

            int center = interior[0];
            var origVerts = new List<Vector3d>(mesh.Vertices);
            mesh.Vertices[center] = new Vector3d(1.4, -0.3, 1.3);

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.NotNull(res.TetMesh);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));

            // Input must not be mutated.
            Assert.Equal(new Vector3d(1.4, -0.3, 1.3), mesh.Vertices[center]);

            // Boundary vertices stay bit-identical.
            for (int i = 0; i < origVerts.Count; i++) {
                if (i != center)
                    Assert.Equal(origVerts[i], res.TetMesh.Vertices[i]);
            }
        }

        [Fact]
        public void TetGrid_ScrambledInterior4x4x4_UntanglesToValid()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(4, out interior);
            Assert.Equal(27, interior.Count);

            var rng = new Random(42);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 10);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void RealTetMesh_DeliberatelyTangledInterior_UntanglesToValid()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var mesher = new MeshTetrahedralization(box) {
                RelativeAlpha = 8,
                RelativeOffset = 200,
                TargetEdgeLength = 0.28
            };
            Assert.True(mesher.Compute());
            TetMesh3 src = mesher.Result;
            Assert.Null(TetMeshQuality.NotValidReason(src));

            var bnd = new HashSet<int>();
            foreach (Index3i f in src.BoundaryTriangles) { bnd.Add(f.a); bnd.Add(f.b); bnd.Add(f.c); }
            var interior = new List<int>();
            for (int i = 0; i < src.Vertices.Count; i++)
                if (!bnd.Contains(i)) interior.Add(i);
            Assert.True(interior.Count >= 1);

            var tangled = new TetMesh3();
            tangled.Vertices.AddRange(src.Vertices);
            tangled.Tets.AddRange(src.Tets);
            tangled.BoundaryTriangles.AddRange(src.BoundaryTriangles);
            // Push the first interior vertex across the opposite boundary face.
            tangled.Vertices[interior[0]] = new Vector3d(1.6, 1.4, 0.5);

            var res = new VolumetricMeshUntangler(tangled).Compute();
            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void TetGrid_WithRestVertices_DeformationUntanglingAndSoftTargets()
        {
            List<int> interior;
            TetMesh3 rest = MakeTetGrid(3, out interior);
            var deformed = new TetMesh3();
            foreach (Vector3d p in rest.Vertices) {
                // Stretch along X and shear along Y.
                deformed.Vertices.Add(new Vector3d(p.x * 1.6 + 0.3 * p.y, p.y, p.z));
            }
            deformed.Tets.AddRange(rest.Tets);
            deformed.BoundaryTriangles.AddRange(rest.BoundaryTriangles);

            var rng = new Random(7);
            foreach (int vid in interior) {
                deformed.Vertices[vid] = new Vector3d(
                    0.2 + 1.2 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var targets = new List<Vector3d>(rest.Vertices);
            var untangler = new VolumetricMeshUntangler(deformed) {
                RestVertices = rest.Vertices,
                TargetPositions = targets,
                TargetWeight = 0.05
            };
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void HexGrid_InvertedInteriorVertex_UntanglesToValidWithHighScaledJacobian()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            List<int> interior;
            MakeHexGrid(2, out verts, out hexes, out interior);
            Assert.Null(HexMeshQuality.NotValidReason(verts, hexes));
            Assert.Single(interior);

            int center = interior[0];
            verts[center] = new Vector3d(1.5, 1.3, -0.4);

            var untangler = new VolumetricMeshUntangler(verts, hexes);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(HexMeshQuality.NotValidReason(res.Vertices, hexes));
            Assert.True(res.MinScaledJacobian > 0.5, "expected MinScaledJacobian > 0.5, got " + res.MinScaledJacobian);

            HexQualityStatistics stats = HexMeshQuality.Measure(res.Vertices, hexes);
            Assert.Equal(8, stats.Hexes);
            Assert.Equal(0, stats.Invalid);
            Assert.Equal(res.MinScaledJacobian, stats.MinScaledJacobian);
            Assert.True(Math.Abs(stats.TotalVolume - 1.0) < 1e-12);
        }

        [Fact]
        public void HexMeshQuality_OracleValidAndMutantsIncludingNinthSubtet()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);
            Assert.Null(HexMeshQuality.NotValidReason(verts, hexes));
            HexQualityStatistics s0 = HexMeshQuality.Measure(verts, hexes);
            Assert.Equal(0, s0.Invalid);
            Assert.True(Math.Abs(s0.MinScaledJacobian - 1.0) < 1e-12);
            Assert.True(Math.Abs(s0.TotalVolume - 1.0) < 1e-12);

            // Mutant 1: inverted hex (swap bottom and top)
            var m1Hex = new List<int[]> { new[] { 4, 5, 6, 7, 0, 1, 2, 3 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m1Hex));

            // Mutant 2: collapsed corner vertex
            var m2Verts = new List<Vector3d>(verts);
            m2Verts[6] = Vector3d.Zero;
            Assert.NotNull(HexMeshQuality.NotValidReason(m2Verts, hexes));

            // Mutant 3: NaN vertex
            var m3Verts = new List<Vector3d>(verts);
            m3Verts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.NotNull(HexMeshQuality.NotValidReason(m3Verts, hexes));

            // Mutant 4: repeated vertex index
            var m4Hex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 0 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m4Hex));

            // Mutant 5: out-of-range vertex index
            var m5Hex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 99 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m5Hex));

            // Mutant 6: two positively oriented hexes sharing an internal face with the SAME orientation.
            // Hex 0's LocalFaces[3] is (1,2,6,5); hex 1's LocalFaces[1] (top face) is also (1,2,6,5).
            var m6Verts = new List<Vector3d>(verts);
            m6Verts.AddRange(new[] {
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 1, 1), new Vector3d(0, 0, 1)
            });
            var m6Hex = new List<int[]> {
                new[] { 0, 1, 2, 3, 4, 5, 6, 7 },
                new[] { 8, 9, 10, 11, 1, 2, 6, 5 }
            };
            string r6 = HexMeshQuality.NotValidReason(m6Verts, m6Hex);
            Assert.NotNull(r6);
            Assert.Contains("same orientation", r6);

            // Mutant 7: all 8 corner tets strictly positive (min det = +2), 9th principal-axes subtet negative (det = -32).
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            for (int c = 0; c < 8; c++) {
                int[] ct = HexMeshQuality.CornerTets[c];
                Assert.True(ExactPredicates.Orient3d(w7[ct[3]], w7[ct[0]], w7[ct[1]], w7[ct[2]]) > 0);
            }
            double sj7;
            Assert.False(HexMeshQuality.IsHexValid(w7[0], w7[1], w7[2], w7[3], w7[4], w7[5], w7[6], w7[7], out sj7));
            string r7 = HexMeshQuality.NotValidReason(w7, hexes);
            Assert.NotNull(r7);
            Assert.Contains("principal-axes", r7);
        }

        [Fact]
        public void RefusalsAndEdgeCases()
        {
            // Null / empty
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler((TetMesh3)null).Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(new List<Vector3d>(), new List<Index4i>()).Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(new List<Vector3d>(), new List<int[]>()).Compute().Status);

            // Invalid options
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { ShapeWeight = 0.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { ShapeWeight = 1.5 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { TargetWeight = -1.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { MinimumEpsilon = 0.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { InitialEpsilon = 1e-6, MinimumEpsilon = 1e-3 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { MaxStages = -1 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { SweepsPerStage = 0 }.Compute().Status);

            // Out-of-range & duplicate indices
            var badIdx = new List<Index4i> { new Index4i(0, 1, 2, 999) };
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid.Vertices, badIdx).Compute().Status);
            var dupIdx = new List<Index4i> { new Index4i(0, 1, 2, 0) };
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid.Vertices, dupIdx).Compute().Status);

            // NaN vertex
            var nanVerts = new List<Vector3d>(grid.Vertices);
            nanVerts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(nanVerts, grid.Tets).Compute().Status);

            // Inverted RestVertices refused
            var badRest = new List<Vector3d>(grid.Vertices);
            badRest[interior[0]] = new Vector3d(2.0, 2.0, 2.0);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid) { RestVertices = badRest }.Compute().Status);

            // Impossible all-pinned inverted tet must report InvertedElements, never Success
            var singleVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, -1)
            };
            var singleTet = new List<Index4i> { new Index4i(0, 1, 2, 3) };
            VolumetricUntangleResult impossible = new VolumetricMeshUntangler(singleVerts, singleTet).Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, impossible.Status);
            Assert.False(impossible.Ok);
            Assert.Equal(1, impossible.FinalInvalidElements);

            // CancelF returns Cancelled cleanly
            grid.Vertices[interior[0]] = new Vector3d(1.5, -0.2, 1.4);
            VolumetricUntangleResult cancelled = new VolumetricMeshUntangler(grid) { CancelF = () => true }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Cancelled, cancelled.Status);
        }

        [Fact]
        public void Invariance_SimilarityAll_Pow2BitIdentical()
        {
            List<int> interior;
            TetMesh3 baseMesh = MakeTetGrid(2, out interior);
            int center = interior[0];
            baseMesh.Vertices[center] = new Vector3d(1.3, -0.25, 1.2);

            VolumetricUntangleResult baseline = new VolumetricMeshUntangler(baseMesh).Compute();
            Assert.True(baseline.Ok, baseline.Error);
            Assert.Null(TetMeshQuality.NotValidReason(baseline.TetMesh));

            foreach (Similarity sim in Similarity.All()) {
                TetMesh3 copy = TransformTetMesh(baseMesh, sim);
                VolumetricUntangleResult res = new VolumetricMeshUntangler(copy).Compute();
                Assert.True(res.Ok, sim.Name + ": " + res.Error);
                Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));

                for (int i = 0; i < baseMesh.Vertices.Count; i++) {
                    Vector3d mappedBack = sim.Inverse(res.TetMesh.Vertices[i]);
                    if (sim.IsExact) {
                        Assert.Equal(baseline.TetMesh.Vertices[i], mappedBack);
                    } else {
                        double tol = Math.Max(1e-5, sim.Resolution(1.0) * 1e6);
                        Assert.True(BitDiff(baseline.TetMesh.Vertices[i], mappedBack) <= tol,
                            sim.Name + " v" + i + ": " + baseline.TetMesh.Vertices[i] + " vs " + mappedBack);
                    }
                }
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnSameInstance_BitIdentical()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(3, out interior);
            var rng = new Random(123);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult r1 = untangler.Compute();
            VolumetricUntangleResult r2 = untangler.Compute();

            Assert.True(r1.Ok, r1.Error);
            Assert.True(r2.Ok, r2.Error);
            Assert.Equal(r1.InitialInvalidElements, r2.InitialInvalidElements);
            Assert.Equal(r1.FinalInvalidElements, r2.FinalInvalidElements);
            Assert.Equal(r1.StagesUsed, r2.StagesUsed);
            Assert.Equal(r1.SweepsUsed, r2.SweepsUsed);
            for (int i = 0; i < r1.Vertices.Length; i++)
                Assert.Equal(r1.Vertices[i], r2.Vertices[i]);
        }

        [Fact]
        public void Determinism_ParallelEqualsSerialAndRepeat_BitIdentical()
        {
            // n=6 gives 5^3 = 125 interior vertices; coloring yields classes large enough to exercise gParallel.ForRange.
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(6, out interior);
            var rng = new Random(999);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            VolumetricUntangleResult rPar1 = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            VolumetricUntangleResult rPar2 = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            VolumetricUntangleResult rSer = new VolumetricMeshUntangler(mesh) { EnableParallel = false }.Compute();

            VolumetricUntangleResult rThreadSerial;
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                rThreadSerial = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            Assert.True(rPar1.Ok, rPar1.Error);
            Assert.Null(TetMeshQuality.NotValidReason(rPar1.TetMesh));

            for (int i = 0; i < rPar1.Vertices.Length; i++) {
                Assert.Equal(rPar1.Vertices[i], rPar2.Vertices[i]);
                Assert.Equal(rPar1.Vertices[i], rSer.Vertices[i]);
                Assert.Equal(rPar1.Vertices[i], rThreadSerial.Vertices[i]);
            }
        }

        [Fact]
        public void HexMeshQuality_ExtremePow2Scales_ValidAndUnitScaledJacobian()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);

            foreach (int exp in new[] { -500, 500 }) {
                var scaled = new List<Vector3d>(verts.Count);
                foreach (Vector3d v in verts) {
                    scaled.Add(new Vector3d(
                        ExactPoint3.ScaleB(v.x, exp),
                        ExactPoint3.ScaleB(v.y, exp),
                        ExactPoint3.ScaleB(v.z, exp)));
                }
                double sj;
                Assert.True(HexMeshQuality.IsHexValid(
                    scaled[0], scaled[1], scaled[2], scaled[3],
                    scaled[4], scaled[5], scaled[6], scaled[7], out sj));
                Assert.True(Math.Abs(sj - 1.0) < 1e-12, "exp=" + exp + " sj=" + sj);
                Assert.True(Math.Abs(HexMeshQuality.ScaledJacobian(
                    scaled[0], scaled[1], scaled[2], scaled[3],
                    scaled[4], scaled[5], scaled[6], scaled[7]) - 1.0) < 1e-12);
                Assert.Null(HexMeshQuality.NotValidReason(scaled, hexes));
            }
        }

        [Fact]
        public void MidRunCancellation_StopsAndSameInstanceReusesCleanly()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(4, out interior);
            var rng = new Random(77);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.05 + 0.9 * rng.NextDouble(),
                    0.05 + 0.9 * rng.NextDouble(),
                    0.05 + 0.9 * rng.NextDouble());
            }

            int polls = 0;
            var untangler = new VolumetricMeshUntangler(mesh) {
                CancelF = () => ++polls > 2
            };
            VolumetricUntangleResult cancelled = untangler.Compute();
            Assert.Equal(VolumetricUntangleStatus.Cancelled, cancelled.Status);
            Assert.True(cancelled.SweepsUsed >= 1, "expected at least one sweep before cancellation, got " + cancelled.SweepsUsed);

            // Reuse the same instance after clearing CancelF; result must match a fresh instance bit-for-bit.
            untangler.CancelF = null;
            VolumetricUntangleResult reused = untangler.Compute();
            VolumetricUntangleResult fresh = new VolumetricMeshUntangler(mesh).Compute();
            Assert.True(reused.Ok, reused.Error);
            Assert.True(fresh.Ok, fresh.Error);
            Assert.Null(TetMeshQuality.NotValidReason(reused.TetMesh));
            Assert.Equal(fresh.StagesUsed, reused.StagesUsed);
            Assert.Equal(fresh.SweepsUsed, reused.SweepsUsed);
            for (int i = 0; i < fresh.Vertices.Length; i++)
                Assert.Equal(fresh.Vertices[i], reused.Vertices[i]);
        }

        [Fact]
        public void MaxStagesZero_AndMutant7RestHex_RefuseCleanly()
        {
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            grid.Vertices[interior[0]] = new Vector3d(1.4, -0.3, 1.3);
            VolumetricUntangleResult zeroStages = new VolumetricMeshUntangler(grid) { MaxStages = 0 }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, zeroStages.Status);
            Assert.False(zeroStages.Ok);
            Assert.True(zeroStages.FinalInvalidElements > 0);

            // Mutant-7 hex (all 8 corner tets > 0, 9th principal-axes subtet < 0) passed as RestVertices must fail.
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            VolumetricUntangleResult badRestHex = new VolumetricMeshUntangler(verts, hexes) { RestVertices = w7 }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, badRestHex.Status);
            Assert.False(badRestHex.Ok);
        }

        [Fact]
        public void ReviewFindings_F1_F3_F4_AndMutantsM1_M2_M3_Killed()
        {
            // F1: det < 0 with tiny InitialEpsilon = 1e-9 must not freeze via chi cancellation.
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            grid.Vertices[interior[0]] = new Vector3d(1.4, -0.3, 1.3);
            VolumetricUntangleResult smallEps = new VolumetricMeshUntangler(grid) {
                InitialEpsilon = 1e-9,
                MinimumEpsilon = 1e-12,
                MaxStages = 20,
                SweepsPerStage = 8
            }.Compute();
            Assert.True(smallEps.Ok, smallEps.Error);
            Assert.True(smallEps.InitialInvalidElements > 0);
            Assert.Null(TetMeshQuality.NotValidReason(smallEps.TetMesh));

            // F3: Measure must reject repeated opposite vertex indices h[0] == h[6].
            var dupVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(2, 0, -2), new Vector3d(-1, -2, 2), new Vector3d(-1, -1, 2),
                new Vector3d(-1, 1, -2), new Vector3d(0, 0, -2), new Vector3d(0, -1, -2), new Vector3d(0, -1, -2)
            };
            var dupHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 0, 7 } };
            HexQualityStatistics dupStats = HexMeshQuality.Measure(dupVerts, dupHex);
            Assert.Equal(1, dupStats.Invalid);
            Assert.NotNull(HexMeshQuality.NotValidReason(dupVerts, dupHex));

            // F4: Valid cube in [0, 5e307] would overflow x0/x1/x2 = 2e308 without scaling.
            const double big = 5e307;
            var hugeVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(big, 0, 0), new Vector3d(big, big, 0), new Vector3d(0, big, 0),
                new Vector3d(0, 0, big), new Vector3d(big, 0, big), new Vector3d(big, big, big), new Vector3d(0, big, big)
            };
            var singleHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };
            double hugeSj;
            Assert.True(HexMeshQuality.IsHexValid(
                hugeVerts[0], hugeVerts[1], hugeVerts[2], hugeVerts[3],
                hugeVerts[4], hugeVerts[5], hugeVerts[6], hugeVerts[7], out hugeSj));
            Assert.True(Math.Abs(hugeSj - 1.0) < 1e-12);
            Assert.Null(HexMeshQuality.NotValidReason(hugeVerts, singleHex));

            // M3: ScaledJacobian on Mutant-7 hex must be strictly negative (kills removing 9th triple in ScaledJacobian).
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            Assert.True(HexMeshQuality.ScaledJacobian(w7[0], w7[1], w7[2], w7[3], w7[4], w7[5], w7[6], w7[7]) < 0.0);

            // M1: All 8 corner tets strictly positive (min det = +2), 9th principal-axes determinant EXACTLY 0
            // (x0=(1,-2,1), x1=(-9,10,7), x2=(-3,2,5), det = 36 - 48 + 12 = 0). Kills IsHexValid <= 0 -> < 0.
            var z9 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };
            for (int c = 0; c < 8; c++) {
                int[] ct = HexMeshQuality.CornerTets[c];
                Assert.True(ExactPredicates.Orient3d(z9[ct[3]], z9[ct[0]], z9[ct[1]], z9[ct[2]]) > 0);
            }
            double sjZ9;
            Assert.False(HexMeshQuality.IsHexValid(z9[0], z9[1], z9[2], z9[3], z9[4], z9[5], z9[6], z9[7], out sjZ9));
            string rZ9 = HexMeshQuality.NotValidReason(z9, singleHex);
            Assert.NotNull(rZ9);
            Assert.Contains("principal-axes", rZ9);

            // Non-equivalent M1 witness: scaling z9's power-of-two y-coordinates {-1,0,1,2,4} by 1.052 preserves
            // exact det([x0,x1,x2]) == 0 and all 8 corners > 0, while HexMeshQuality.ScaledJacobian rounds the 9th
            // triple to +6.94e-18 > 0. Kills PrincipalAxesSign <= 0 -> < 0.
            var z9s = new List<Vector3d>(8);
            foreach (Vector3d v in z9) z9s.Add(new Vector3d(v.x, v.y * 1.052, v.z));
            Assert.True(HexMeshQuality.ScaledJacobian(z9s[0], z9s[1], z9s[2], z9s[3], z9s[4], z9s[5], z9s[6], z9s[7]) > 0.0);
            double sjZ9s;
            Assert.False(HexMeshQuality.IsHexValid(z9s[0], z9s[1], z9s[2], z9s[3], z9s[4], z9s[5], z9s[6], z9s[7], out sjZ9s));
            string rZ9s = HexMeshQuality.NotValidReason(z9s, singleHex);
            Assert.NotNull(rZ9s);
            Assert.Contains("principal-axes", rZ9s);

            // F4 exact fallback: shift the valid unit cube by (2^50, 2^50, 2^50) so double-sum filter is tight; must stay valid.
            double off50 = ExactPoint3.ScaleB(1.0, 50);
            var farVerts = new List<Vector3d> {
                new Vector3d(off50, off50, off50), new Vector3d(off50 + 1, off50, off50),
                new Vector3d(off50 + 1, off50 + 1, off50), new Vector3d(off50, off50 + 1, off50),
                new Vector3d(off50, off50, off50 + 1), new Vector3d(off50 + 1, off50, off50 + 1),
                new Vector3d(off50 + 1, off50 + 1, off50 + 1), new Vector3d(off50, off50 + 1, off50 + 1)
            };
            double farSj;
            Assert.True(HexMeshQuality.IsHexValid(
                farVerts[0], farVerts[1], farVerts[2], farVerts[3],
                farVerts[4], farVerts[5], farVerts[6], farVerts[7], out farSj));
            Assert.True(Math.Abs(farSj - 1.0) < 1e-12);
            Assert.Null(HexMeshQuality.NotValidReason(farVerts, singleHex));

            // M2: Two valid unit cubes sharing a single corner vertex (1,1,1) -> bowtie vertex on boundary.
            var bowtieVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1),
                new Vector3d(2, 1, 1), new Vector3d(2, 2, 1), new Vector3d(1, 2, 1),
                new Vector3d(1, 1, 2), new Vector3d(2, 1, 2), new Vector3d(2, 2, 2), new Vector3d(1, 2, 2)
            };
            var bowtieHexes = new List<int[]> {
                new[] { 0, 1, 2, 3, 4, 5, 6, 7 },
                new[] { 6, 8, 9, 10, 11, 12, 13, 14 }
            };
            string rBowtie = HexMeshQuality.NotValidReason(bowtieVerts, bowtieHexes);
            Assert.NotNull(rBowtie);
            Assert.Contains("not a manifold", rBowtie);
        }
    }
}

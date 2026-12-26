# BulkBufferBenchmark

Interleaved before/after microbenchmark comparing per-element `DMesh3` loops (`AppendVertex`/`AppendTriangle`, `VertexIndices`/`GetVertex`, `TriangleIndices`/`GetTriVertices`) against `DMesh3Buffers` (`FromIndexedTriangles`, `ToCompactBuffersDouble/Float`, `ToTriangleSoupFloat`, and `CopyCompactBuffers`/`CopyTriangleSoup` span paths).

Mesh: procedural `GridBox3Generator` (`EdgeVertices = 92`, `49,688` vertices, `99,372` triangles) with vertex normals, 4 face groups, and UTM translation `(500000, 5600000, 0)`.

Command (Linux x64, `net10.0`, Release, `Intel(R) Xeon(R) Platinum 8581C CPU @ 2.10GHz`, 4 vCPUs, median of 7 interleaved rounds):

```bash
dotnet run --project benchmarks/BulkBufferBenchmark -c Release -m:2 -p:UseSharedCompilation=false
```

| Operation | Variant | Time (ms) | Allocated bytes | Checksum |
|---|---|---:|---:|---:|
| Import | `baseline_append` (`AppendVertex`/`AppendTriangle`) | 19.832 | 9,879,632 | 149060 |
| Import | `DMesh3Buffers_array` (validated + CSR bulk) | 14.747 | 15,127,072 | 149060 |
| Import | `DMesh3Buffers_span` (`ReadOnlySpan<T>`) | 17.613 | 17,512,096 | 149060 |
| Export double | `baseline_loop` | 3.580 | 3,577,824 | 695616 |
| Export double | `DMesh3Buffers_compact` | 2.075 | 3,776,472 | 695616 |
| Export double | `DMesh3Buffers_span_copy` (`CopyCompactBuffers`) | 0.259 | 40 | 447180 |
| Export float (UTM offset) | `baseline_loop` | 3.551 | 2,981,568 | 695616 |
| Export float (UTM offset) | `DMesh3Buffers_compact` | 1.947 | 3,180,216 | 695616 |
| Export float (UTM offset) | `DMesh3Buffers_span_copy` (`CopyCompactBuffers`) | 0.328 | 40 | 447180 |
| Soup float (UTM offset) | `baseline_loop` | 3.012 | 3,577,552 | 894348 |
| Soup float (UTM offset) | `DMesh3Buffers_array` (`ToTriangleSoupFloat`) | 1.881 | 3,577,456 | 894348 |
| Soup float (UTM offset) | `DMesh3Buffers_span_copy` (`CopyTriangleSoup`) | 1.511 | 40 | 894348 |

Notes:
- The 40 bytes on `span_copy` rows are the closure allocation in the benchmark harness `MeasureInterleaved` delegate, not `DMesh3Buffers`.
- Both `baseline_loop` and `DMesh3Buffers_compact` export identical components (`Positions`, `Indices`, `Normals`, and `FaceGroups`); `DMesh3Buffers_span_copy` copies `Positions` and `Indices` directly into caller-provided `Span<T>` buffers with zero buffer allocations (10.8x–13.8x faster than `baseline_loop`).
- `DMesh3Buffers_span` copies `Normals` and `FaceGroups` directly from `ReadOnlySpan<T>` into `DVector` blocks without `.ToArray()` heap copies; the 2.38 MB difference vs `DMesh3Buffers_array` is the single `double[]` + `int[]` copy required by `DMesh3.FromEdgeStructure` when positions/indices start as spans without an offset/flip.
- `DMesh3Buffers` import performs full finiteness, index bounds, degenerate-triangle, deterministic first-corner edge-ID ordering, and non-manifold orientation checks in addition to building `DMesh3`.

# BulkBufferBenchmark

Interleaved before/after microbenchmark comparing per-element `DMesh3` loops (`AppendVertex`/`AppendTriangle`, `VertexIndices`/`GetVertex`, `TriangleIndices`/`GetTriVertices`) against `DMesh3Buffers` (`FromIndexedTriangles`, `ToCompactBuffersDouble/Float`, `ToTriangleSoupFloat`, and `CopyCompactBuffers`/`CopyTriangleSoup` span paths).

Mesh: procedural `GridBox3Generator` (`EdgeVertices = 92`, `49,688` vertices, `99,372` triangles) with vertex normals, 4 face groups, and UTM translation `(500000, 5600000, 0)`.

Command (Linux x64, `net10.0`, Release, median of 7 interleaved rounds):

```bash
dotnet run --project benchmarks/BulkBufferBenchmark -c Release
```

| Operation | Variant | Time (ms) | Allocated bytes | Checksum |
|---|---|---:|---:|---:|
| Import | `baseline_append` (`AppendVertex`/`AppendTriangle`) | 59.193 | 9,879,632 | 149060 |
| Import | `DMesh3Buffers_array` (validated + CSR bulk) | 53.660 | 15,127,072 | 149060 |
| Import | `DMesh3Buffers_span` (`ReadOnlySpan<T>`) | 71.524 | 18,505,888 | 149060 |
| Export double | `baseline_loop` | 6.944 | 2,584,032 | 447180 |
| Export double | `DMesh3Buffers_compact` | 0.816 | 3,776,472 | 447180 |
| Export double | `DMesh3Buffers_span_copy` (`CopyCompactBuffers`) | 0.304 | 40 | 447180 |
| Export float (UTM offset) | `baseline_loop` | 2.243 | 1,987,776 | 447180 |
| Export float (UTM offset) | `DMesh3Buffers_compact` | 0.846 | 3,180,216 | 447180 |
| Export float (UTM offset) | `DMesh3Buffers_span_copy` (`CopyCompactBuffers`) | 0.291 | 40 | 447180 |
| Soup float (UTM offset) | `baseline_loop` | 14.870 | 3,577,552 | 894348 |
| Soup float (UTM offset) | `DMesh3Buffers_array` (`ToTriangleSoupFloat`) | 1.735 | 3,577,456 | 894348 |
| Soup float (UTM offset) | `DMesh3Buffers_span_copy` (`CopyTriangleSoup`) | 1.446 | 40 | 894348 |

Notes:
- The 40 bytes on `span_copy` rows are the closure allocation in the benchmark harness `MeasureInterleaved` delegate, not `DMesh3Buffers`.
- `DMesh3Buffers_compact` exports normals and face groups as well as positions and indices (hence slightly higher allocation than the baseline loop that omitted normals/groups), while still running 2.7x–8.5x faster.
- `DMesh3Buffers` import performs full finiteness, index bounds, degenerate-triangle, and non-manifold orientation checks in addition to building `DMesh3`.

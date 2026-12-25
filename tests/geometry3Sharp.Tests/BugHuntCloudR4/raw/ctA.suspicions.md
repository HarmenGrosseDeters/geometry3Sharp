# Suspicions (written while reading, before any test)

S1. mesh_ops/ContouringSmoothCertificate.cs:253, AdmittedConfiguration. The comment says "a body diagonal: corners c and 7 - c".
  The four masks must be {0,7} = 0x81, {1,6} = 0x42, {2,5} = 4 + 32 = 0x24, {3,4} = 0x18. The code has 0x28 = {3,5} in place of 0x24.
  Input: AdmittedConfiguration(0x24) (and its complement 0xDB). Expected false (definition; design note 7.13: "the minority sign is not a
  body diagonal"). Trace: no alternating face, minority = 0x24, not in the list, returns true.
  Caller: cell() line 414, so Compute() does not refuse such a cell. The worst direction (yes where the guard must say no).

S2. The same line, other side: 0x28 = corners 3 (1,1,0) and 5 (1,0,1) is a FACE diagonal (face x = 1), one of the nine admitted.
  Input: f = 6 - x + (y - 5.5)(z - 5.5) on the unit grid 0..12, cell (5,5,5). Expected: not refused (gradient test 1 - 0.25 - 0.25 > 0).
  Trace: mask 0x28, returns false, reason Configuration. The mirror image in y is admitted.

S3. mesh_ops/WindingContouring.cs:78 / 460 (status documented in ContouringTopologyCertificate.cs:32). CertificateStatus and
  UncertifiedCells are written by certify() only. A second contour on the same object with ComputeTopologyCertificate off, or one that is
  cancelled, keeps the first contour's "Certified". Expected NotComputed ("not asked for ..., or the contouring failed").
  Internal class; MeshWindingNumberSolidify makes a new object each time, so the public API is not hit.

S4. mesh_ops/MeshWindingNumberSolidify.cs:387 against ContouringTopologyCertificate.cs:32/40. On an early "return false" (empty mesh, cell
  too small) the status is NotSupported; the enum documents NotComputed for "the contouring failed". Public, a wrong reason, not a wrong yes.

S5. mesh_ops/ContouringTopologyCertificate.cs:691, Cell(..., out meets): "set to true if the level set L meets the closed cell". A face
  that fails with GeneralPosition or Edge returns TCount = 0, so meets stays false although L passes through the cell (no vertex inside).
  Input: a wall 0.2 thick through a unit cell. Expected true, code false. Read by the benchmark only, which patches it (Program.cs:299).

S6. ContouringSmoothCertificate.cs:104/415, PassedAtTightening: "those of them that passed the gradient test". Cells that pass it and are
  refused for another reason (outer layer, node sign, configuration) are not counted.

S7. ContouringTopologyCertificate.cs:584, pairing tested only for exactly 4 crossings: a coarse face with subdivided sides could have more.

S8. ContouringTopologyCertificate.cs:1194, CleanCopy: Dictionary keyed by Vector3d, -0.0 and 0.0 equal but with different hashes?

S9. WindingContouring.ContourRefined: is the returned mesh always the one certified last?

S10. ContouringSmoothCertificate.cs:264, RecordedRunIsCurrent does not see a changed Bounds.Max, though the enum text says "Bounds".

# After the second trace
S1 to S5 hold and have tests. S6 and S10 are wording only (report, "Contract unclear"). S7, S8 and S9 are dropped (report, "Dropped").

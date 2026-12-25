# Suspicions (written while reading, before any test)
A. ContouringSmoothCertificate.cs AdmittedConfiguration: body diagonals are c and 7-c: 0x81 (0,7), 0x42 (1,6), 0x24 (2,5), 0x18 (3,4). The code lists 0x28 (3,5: a face diagonal of x=1) instead of 0x24.
   Input 0x24: expected false (doc comment "minority is not exactly a body diagonal"), code true. Input 0x28: expected true (one alternating face), code false; same for 0xDB, 0xD7. Caller: cell(). Effect: right contour refused (0x28); guard has a hole (0x24).
B. ContouringLevelSet.FrontWinding: 64 random lines through the lexicographically largest vertex; for a sharp tip pointing to +x hardly any line pierces: LevelSetUndecided ("not expected"), whole certificate refused on an everyday cone.
C. ContouringTopologyCertificate.Cell, out meets: "set to true if L meets the closed cell"; a face that fails with GeneralPosition or Edge has TCount 0, so meets stays false although L meets the cell.

# Second pass (hand trace / model)
A holds: ell.py enumerates the 256 masks (code differs at 0x24, 0x28, 0xD7, 0xDB) and finds a real ellipsoid with one cell 0x28 that passes everything else.
B holds: front.py models the seeded Random (checked against the known .NET sequence for seed 42) and the direction rule: half angle 5 deg: attempt 31; 4 deg and below: none in 64.
C holds: traced on a plate through a cell (face_test returns before tCount is set).

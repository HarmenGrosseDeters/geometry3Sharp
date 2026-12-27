// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Clean-room IFC2x3 / IFC4 polygonal subset reader built on ISO 10303-21 (STEP-SPF).
    /// Supports <c>IfcTriangulatedFaceSet</c> (with optional <c>PnIndex</c>), <c>IfcPolygonalFaceSet</c>
    /// (<c>IfcIndexedPolygonalFace</c> and <c>IfcIndexedPolygonalFaceWithVoids</c>), <c>IfcFacetedBrep</c>,
    /// <c>IfcShellBasedSurfaceModel</c> / <c>IfcFaceBasedSurfaceModel</c> (<c>IfcClosedShell</c> / <c>IfcOpenShell</c> / <c>IfcConnectedFaceSet</c>),
    /// <c>IfcMappedItem</c> / <c>IfcRepresentationMap</c>, chained <c>IfcLocalPlacement</c> / <c>IfcAxis2Placement3D</c>, and <c>IfcMapConversion</c>.
    /// Every skipped geometric representation item is counted and named in <see cref="IfcReadResult.Warnings"/>.
    /// </summary>
    public static class IfcPolygonalReader
    {
        /// <summary>Reads an IFC file from <paramref name="path"/>.</summary>
        public static IfcReadResult ReadFile(string path, IfcReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (path == null)
                return IfcReadResult.Fail(IfcStatus.IoError, "Path is null.");
            try {
                using (var fs = File.OpenRead(path))
                    return Read(fs, options, cancellationToken);
            } catch (OperationCanceledException) {
                return IfcReadResult.Fail(IfcStatus.Cancelled, "IFC reading was cancelled.");
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return IfcReadResult.Fail(IfcStatus.IoError, e.Message);
            }
        }

        /// <summary>Reads an IFC document from an in-memory STEP-SPF string.</summary>
        public static IfcReadResult ReadString(string stepText, IfcReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (stepText == null)
                return IfcReadResult.Fail(IfcStatus.InvalidFormat, "IFC input string is null.");
            IfcReadOptions opts = options ?? new IfcReadOptions();
            if (!ValidateOptions(opts, out string? optError))
                return IfcReadResult.Fail(IfcStatus.InvalidFormat, optError!);

            if (stepText.Length > opts.MaxFileBytes)
                return IfcReadResult.Fail(IfcStatus.LimitExceeded, "IFC input exceeds MaxFileBytes (" + opts.MaxFileBytes + ").");
            long utf8Bytes = Encoding.UTF8.GetByteCount(stepText);
            if (utf8Bytes > opts.MaxFileBytes)
                return IfcReadResult.Fail(IfcStatus.LimitExceeded, "IFC input exceeds MaxFileBytes (" + opts.MaxFileBytes + ").");

            try {
                using (var reader = new StringReader(stepText))
                    return ReadFromTextReader(reader, opts, cancellationToken);
            } catch (OperationCanceledException) {
                return IfcReadResult.Fail(IfcStatus.Cancelled, "IFC reading was cancelled.");
            } catch (CadLimitExceededException ex) {
                return IfcReadResult.Fail(IfcStatus.LimitExceeded, ex.Message);
            }
        }

        /// <summary>Reads an IFC document from <paramref name="stream"/> without closing or disposing it.</summary>
        public static IfcReadResult Read(Stream stream, IfcReadOptions? options = null, CancellationToken cancellationToken = default)
        {
            if (stream == null)
                return IfcReadResult.Fail(IfcStatus.IoError, "Stream is null.");
            if (!stream.CanRead)
                return IfcReadResult.Fail(IfcStatus.IoError, "Stream is not readable.");

            IfcReadOptions opts = options ?? new IfcReadOptions();
            if (!ValidateOptions(opts, out string? optError))
                return IfcReadResult.Fail(IfcStatus.InvalidFormat, optError!);

            try {
                var limited = new ByteLimitedStream(stream, opts.MaxFileBytes, cancellationToken);
                using (var reader = new StreamReader(limited, Encoding.UTF8, true, 4096, leaveOpen: true))
                    return ReadFromTextReader(reader, opts, cancellationToken);
            } catch (OperationCanceledException) {
                return IfcReadResult.Fail(IfcStatus.Cancelled, "IFC reading was cancelled.");
            } catch (CadLimitExceededException ex) {
                return IfcReadResult.Fail(IfcStatus.LimitExceeded, ex.Message);
            } catch (IOException ex) {
                return IfcReadResult.Fail(IfcStatus.IoError, ex.Message);
            }
        }

        private static bool ValidateOptions(IfcReadOptions opts, out string? error)
        {
            if (opts.MaxEntities < 0) { error = "MaxEntities must be non-negative."; return false; }
            if (opts.MaxFileBytes < 0) { error = "MaxFileBytes must be non-negative."; return false; }
            if (opts.MaxNestingDepth < 0) { error = "MaxNestingDepth must be non-negative."; return false; }
            if (opts.MaxVerticesPerMesh < 0) { error = "MaxVerticesPerMesh must be non-negative."; return false; }
            if (opts.MaxIndicesPerFaceSet < 0) { error = "MaxIndicesPerFaceSet must be non-negative."; return false; }
            if (opts.MaxWarnings < 0) { error = "MaxWarnings must be non-negative."; return false; }
            if (!CadInternalMath.IsFinite(opts.OriginOffset)) { error = "OriginOffset must be finite."; return false; }
            error = null;
            return true;
        }

        private static IfcReadResult ReadFromTextReader(TextReader reader, IfcReadOptions options, CancellationToken cancellationToken)
        {
            var warnings = new List<string>();
            try {
                var spf = new StepSpfParser(reader, options, warnings, cancellationToken);
                spf.Parse();

                var builder = new Builder(spf.Entities, spf.EntityTypeNames, spf.Schemas, options, warnings, cancellationToken);
                IfcModel model = builder.Build();
                return new IfcReadResult(IfcStatus.Ok, model, warnings, null);
            } catch (StepAbortException ex) {
                return IfcReadResult.Fail(ex.Status, ex.Message, warnings);
            }
        }

        private readonly struct Affine3d
        {
            public readonly Matrix3d Linear;
            public readonly Vector3d Translation;
            public readonly bool FlipsOrientation;

            public Affine3d(Matrix3d linear, Vector3d translation)
                : this(linear, translation, ComputeFlipsOrientation(linear))
            {
            }

            public Affine3d(Matrix3d linear, Vector3d translation, bool flipsOrientation)
            {
                Linear = linear;
                Translation = translation;
                FlipsOrientation = flipsOrientation;
            }

            private static bool ComputeFlipsOrientation(Matrix3d linear)
            {
                // Normalize each row independently so mixed extreme scales (e.g. -1e100, 1e-100, 1e-100) do not underflow.
                Vector3d r0 = CadInternalMath.ScaleAndNormalize(linear.Row0, out double l0);
                Vector3d r1 = CadInternalMath.ScaleAndNormalize(linear.Row1, out double l1);
                Vector3d r2 = CadInternalMath.ScaleAndNormalize(linear.Row2, out double l2);
                if (!(l0 > 0.0) || !(l1 > 0.0) || !(l2 > 0.0))
                    return false;
                return r0.Dot(r1.Cross(r2)) < 0.0;
            }

            public static readonly Affine3d Identity = new Affine3d(Matrix3d.Identity, Vector3d.Zero, false);

            public Vector3d Apply(Vector3d p) => Linear * p + Translation;

            public Affine3d InvertRigid()
            {
                Matrix3d rt = Linear.Transpose();
                return new Affine3d(rt, -(rt * Translation), FlipsOrientation);
            }

            public static Affine3d Compose(Affine3d parent, Affine3d local)
            {
                return new Affine3d(
                    parent.Linear * local.Linear,
                    parent.Linear * local.Translation + parent.Translation,
                    parent.FlipsOrientation ^ local.FlipsOrientation);
            }
        }

        private sealed class Builder
        {
            private const int MaxDistinctSkippedTypes = 256;

            private readonly Dictionary<int, StepEntity> entities;
            private readonly Dictionary<int, string> entityTypeNames;
            private readonly List<string> schemas;
            private readonly IfcReadOptions options;
            private readonly List<string> warnings;
            private readonly CancellationToken cancellationToken;
            private readonly Dictionary<int, (Affine3d xform, int depth)> placementCache = new Dictionary<int, (Affine3d, int)>();
            private readonly Dictionary<int, Vector3d[]> pointListCache = new Dictionary<int, Vector3d[]>();
            private readonly HashSet<int> visitedGeomIds = new HashSet<int>();
            private readonly HashSet<int> visitedSkippedIds = new HashSet<int>();
            private readonly HashSet<int> activeRepMaps = new HashSet<int>();
            private readonly Dictionary<string, int> skippedRepItemCounts = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            private readonly List<IfcMeshElement> elements = new List<IfcMeshElement>();
            private IfcMapConversion? mapConversion;
            private int visitedItemCount;

            public Builder(
                Dictionary<int, StepEntity> entities,
                Dictionary<int, string> entityTypeNames,
                List<string> schemas,
                IfcReadOptions options,
                List<string> warnings,
                CancellationToken cancellationToken)
            {
                this.entities = entities;
                this.entityTypeNames = entityTypeNames;
                this.schemas = schemas;
                this.options = options;
                this.warnings = warnings;
                this.cancellationToken = cancellationToken;
            }

            public IfcModel Build()
            {
                // Deterministic entity traversal ordered by ascending STEP #id.
                var orderedIds = new List<int>(entities.Keys);
                orderedIds.Sort();

                mapConversion = ParseMapConversion(orderedIds);

                // Pass 1: Extract geometry referenced by IfcProduct -> IfcProductDefinitionShape -> IfcShapeRepresentation.
                for (int i = 0; i < orderedIds.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    StepEntity ent = entities[orderedIds[i]];
                    if (IsDirectGeometryType(ent.TypeName) || IsHelperType(ent.TypeName))
                        continue;

                    if (ent.Args.Count < 7 || ent.Args[6].Kind != StepValueKind.EntityRef)
                        continue;
                    if (!entities.TryGetValue(ent.Args[6].RefId, out StepEntity? pds) ||
                        !string.Equals(pds.TypeName, "IFCPRODUCTDEFINITIONSHAPE", StringComparison.Ordinal)) {
                        continue;
                    }

                    string name = ent.Args[2].TryGetString(out string s) ? s : string.Empty;
                    Affine3d placement = Affine3d.Identity;
                    if (ent.Args[5].Kind == StepValueKind.EntityRef)
                        placement = ResolveLocalPlacement(ent.Args[5].RefId);

                    if (pds.Args.Count < 3 || pds.Args[2].Kind != StepValueKind.List || pds.Args[2].ListValue == null)
                        continue;

                    var reps = pds.Args[2].ListValue!;
                    for (int r = 0; r < reps.Count; ++r) {
                        if (reps[r].Kind != StepValueKind.EntityRef) continue;
                        if (!entities.TryGetValue(reps[r].RefId, out StepEntity? rep) ||
                            !string.Equals(rep.TypeName, "IFCSHAPEREPRESENTATION", StringComparison.Ordinal)) {
                            continue;
                        }
                        ProcessShapeRepresentation(ent, name, rep, placement, mapDepth: 0);
                    }
                }

                // Pass 2: Validate every IfcLocalPlacement even if unreferenced by a product so cycles cannot hide.
                for (int i = 0; i < orderedIds.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    StepEntity ent = entities[orderedIds[i]];
                    if (string.Equals(ent.TypeName, "IFCLOCALPLACEMENT", StringComparison.Ordinal))
                        ResolveLocalPlacement(ent.Id);
                }

                // Pass 3: Emit standalone geometry items not already claimed by an IfcProduct (or mapped item).
                for (int i = 0; i < orderedIds.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    StepEntity ent = entities[orderedIds[i]];
                    if (!IsDirectGeometryType(ent.TypeName) || visitedGeomIds.Contains(ent.Id))
                        continue;
                    visitedGeomIds.Add(ent.Id);
                    DMesh3? mesh = BuildGeometryItem(ent, Affine3d.Identity);
                    if (mesh != null)
                        elements.Add(new IfcMeshElement(ent.Id, ent.Id, ent.TypeName, string.Empty, mesh));
                }

                // Pass 4: Account for standalone unsupported geometry entities not referenced by any representation.
                if (entityTypeNames.Count > 0) {
                    var skippedIds = new List<int>(entityTypeNames.Keys);
                    skippedIds.Sort();
                    for (int i = 0; i < skippedIds.Count; ++i) {
                        int id = skippedIds[i];
                        if (visitedSkippedIds.Contains(id))
                            continue;
                        string typeName = entityTypeNames[id];
                        if (IsKnownUnsupportedGeometryType(typeName))
                            IncrementSkipped(id, typeName);
                    }
                }

                if (skippedRepItemCounts.Count > 0) {
                    var skippedKeys = new List<string>(skippedRepItemCounts.Keys);
                    skippedKeys.Sort(StringComparer.OrdinalIgnoreCase);
                    for (int i = 0; i < skippedKeys.Count; ++i) {
                        string k = skippedKeys[i];
                        AddWarning("Skipped " + skippedRepItemCounts[k] + " unsupported IFC representation item(s) of type '" + k + "'.");
                    }
                }

                return new IfcModel(schemas, elements, mapConversion);
            }

            private void ProcessShapeRepresentation(StepEntity ownerEnt, string ownerName, StepEntity rep, Affine3d placement, int mapDepth)
            {
                if (rep.Args.Count < 4 || rep.Args[3].Kind != StepValueKind.List || rep.Args[3].ListValue == null)
                    return;

                var items = rep.Args[3].ListValue!;
                for (int k = 0; k < items.Count; ++k) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (items[k].Kind != StepValueKind.EntityRef) continue;
                    if (++visitedItemCount > Math.Max(1, options.MaxEntities))
                        throw Abort(IfcStatus.LimitExceeded, "Expanded IFC representation item count exceeds MaxEntities (" + options.MaxEntities + ").");

                    int itemId = items[k].RefId;
                    if (!entities.TryGetValue(itemId, out StepEntity? item)) {
                        string skippedType = entityTypeNames.TryGetValue(itemId, out string? tn) ? tn : "UNKNOWN";
                        IncrementSkipped(itemId, skippedType);
                        continue;
                    }

                    if (string.Equals(item.TypeName, "IFCMAPPEDITEM", StringComparison.Ordinal)) {
                        ExpandMappedItem(ownerEnt, ownerName, item, placement, mapDepth);
                        continue;
                    }

                    if (!IsDirectGeometryType(item.TypeName)) {
                        IncrementSkipped(itemId, item.TypeName);
                        continue;
                    }

                    visitedGeomIds.Add(itemId);
                    DMesh3? mesh = BuildGeometryItem(item, placement);
                    if (mesh != null)
                        elements.Add(new IfcMeshElement(ownerEnt.Id, item.Id, ownerEnt.TypeName, ownerName, mesh));
                }
            }

            private void ExpandMappedItem(StepEntity ownerEnt, string ownerName, StepEntity mappedItem, Affine3d placement, int mapDepth)
            {
                if (mappedItem.Args.Count < 2 || mappedItem.Args[0].Kind != StepValueKind.EntityRef)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid IFCMAPPEDITEM #" + mappedItem.Id + ".");

                int mapId = mappedItem.Args[0].RefId;
                if (!entities.TryGetValue(mapId, out StepEntity? repMap) ||
                    !string.Equals(repMap.TypeName, "IFCREPRESENTATIONMAP", StringComparison.Ordinal) ||
                    repMap.Args.Count < 2 ||
                    repMap.Args[1].Kind != StepValueKind.EntityRef) {
                    throw Abort(IfcStatus.InvalidFormat, "IFCMAPPEDITEM #" + mappedItem.Id + " references invalid IFCREPRESENTATIONMAP #" + mapId + ".");
                }

                if (!activeRepMaps.Add(mapId))
                    throw Abort(IfcStatus.CyclicPlacement, "Cyclic IFCREPRESENTATIONMAP detected involving #" + mapId + ".");
                if (mapDepth >= options.MaxNestingDepth) {
                    activeRepMaps.Remove(mapId);
                    throw Abort(IfcStatus.NestingDepthExceeded, "IFCMAPPEDITEM nesting depth exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");
                }

                try {
                    if (!entities.TryGetValue(repMap.Args[1].RefId, out StepEntity? mappedRep) ||
                        !string.Equals(mappedRep.TypeName, "IFCSHAPEREPRESENTATION", StringComparison.Ordinal)) {
                        string skippedType = entityTypeNames.TryGetValue(repMap.Args[1].RefId, out string? tn) ? tn : "UNKNOWN";
                        IncrementSkipped(repMap.Args[1].RefId, skippedType);
                        return;
                    }

                    Affine3d invOrigin = Affine3d.Identity;
                    if (repMap.Args[0].Kind == StepValueKind.EntityRef)
                        invOrigin = ResolveAxis2Placement(repMap.Args[0].RefId).InvertRigid();

                    Affine3d mappingTarget = Affine3d.Identity;
                    if (mappedItem.Args[1].Kind == StepValueKind.EntityRef)
                        mappingTarget = ResolveCartesianTransform3D(mappedItem.Args[1].RefId);

                    Affine3d childPlacement = Affine3d.Compose(Affine3d.Compose(placement, mappingTarget), invOrigin);
                    ProcessShapeRepresentation(ownerEnt, ownerName, mappedRep, childPlacement, mapDepth + 1);
                } finally {
                    activeRepMaps.Remove(mapId);
                }
            }

            private Affine3d ResolveCartesianTransform3D(int id)
            {
                if (!entities.TryGetValue(id, out StepEntity? ent))
                    throw Abort(IfcStatus.InvalidFormat, "Missing transformation operator #" + id + ".");

                bool isUniform = string.Equals(ent.TypeName, "IFCCARTESIANTRANSFORMATIONOPERATOR3D", StringComparison.Ordinal);
                bool isNonUniform = string.Equals(ent.TypeName, "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM", StringComparison.Ordinal);
                if (!isUniform && !isNonUniform)
                    throw Abort(IfcStatus.InvalidFormat, "Unsupported mapping target #" + id + " (" + ent.TypeName + ").");

                Vector3d loc = (ent.Args.Count >= 3 && ent.Args[2].Kind == StepValueKind.EntityRef)
                    ? ResolveCartesianPoint(ent.Args[2].RefId)
                    : Vector3d.Zero;
                double s1 = (ent.Args.Count >= 4 && ent.Args[3].Kind != StepValueKind.Null && ent.Args[3].Kind != StepValueKind.Derived)
                    ? RequireDouble(ent.Args[3], ent.TypeName + ".Scale", id)
                    : 1.0;
                double s2 = s1;
                double s3 = s1;
                if (isNonUniform) {
                    if (ent.Args.Count >= 6 && ent.Args[5].Kind != StepValueKind.Null && ent.Args[5].Kind != StepValueKind.Derived)
                        s2 = RequireDouble(ent.Args[5], ent.TypeName + ".Scale2", id);
                    if (ent.Args.Count >= 7 && ent.Args[6].Kind != StepValueKind.Null && ent.Args[6].Kind != StepValueKind.Derived)
                        s3 = RequireDouble(ent.Args[6], ent.TypeName + ".Scale3", id);
                }
                if (s1 == 0.0 || s2 == 0.0 || s3 == 0.0)
                    throw Abort(IfcStatus.InvalidFormat, ent.TypeName + " #" + id + " has zero scale factor.");

                Vector3d axis3 = (ent.Args.Count >= 5 && ent.Args[4].Kind == StepValueKind.EntityRef)
                    ? ResolveDirection(ent.Args[4].RefId)
                    : Vector3d.AxisZ;
                Vector3d u3 = CadInternalMath.ScaleAndNormalize(axis3);
                if (u3.x == 0.0 && u3.y == 0.0 && u3.z == 0.0)
                    u3 = Vector3d.AxisZ;

                Vector3d axis1 = (ent.Args.Count >= 1 && ent.Args[0].Kind == StepValueKind.EntityRef)
                    ? ResolveDirection(ent.Args[0].RefId)
                    : Vector3d.AxisX;
                Vector3d r1 = CadInternalMath.ScaleAndNormalize(axis1);
                if (r1.x == 0.0 && r1.y == 0.0 && r1.z == 0.0)
                    r1 = (Math.Abs(u3.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY;
                Vector3d p1 = r1 - r1.Dot(u3) * u3;
                Vector3d u1 = p1.Length >= 1e-12
                    ? CadInternalMath.ScaleAndNormalize(p1)
                    : CadInternalMath.ScaleAndNormalize(((Math.Abs(u3.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY) - (((Math.Abs(u3.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY).Dot(u3)) * u3);

                Vector3d u2;
                if (ent.Args.Count >= 2 && ent.Args[1].Kind == StepValueKind.EntityRef) {
                    Vector3d r2 = CadInternalMath.ScaleAndNormalize(ResolveDirection(ent.Args[1].RefId));
                    Vector3d p2 = r2 - r2.Dot(u3) * u3 - r2.Dot(u1) * u1;
                    u2 = p2.Length >= 1e-12 ? CadInternalMath.ScaleAndNormalize(p2) : CadInternalMath.ScaleAndNormalize(u3.Cross(u1));
                } else {
                    u2 = CadInternalMath.ScaleAndNormalize(u3.Cross(u1));
                }

                var linear = new Matrix3d(u1 * s1, u2 * s2, u3 * s3, false);
                bool flips = (s1 < 0.0) ^ (s2 < 0.0) ^ (s3 < 0.0) ^ (u1.Dot(u2.Cross(u3)) < 0.0);
                return new Affine3d(linear, loc, flips);
            }

            private void IncrementSkipped(int itemId, string typeName)
            {
                visitedSkippedIds.Add(itemId);
                if (skippedRepItemCounts.TryGetValue(typeName, out int c)) {
                    skippedRepItemCounts[typeName] = c + 1;
                    return;
                }
                string key = skippedRepItemCounts.Count >= MaxDistinctSkippedTypes - 1 ? "<other>" : typeName;
                if (skippedRepItemCounts.TryGetValue(key, out int kc))
                    skippedRepItemCounts[key] = kc + 1;
                else
                    skippedRepItemCounts[key] = 1;
            }

            private static bool IsKnownUnsupportedGeometryType(string typeName)
            {
                return string.Equals(typeName, "IFCEXTRUDEDAREASOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCEXTRUDEDAREASOLIDTAPERED", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCREVOLVEDAREASOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCREVOLVEDAREASOLIDTAPERED", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSWEPTDISKSOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSWEPTDISKSOLIDPOLYGONAL", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSWEPTAREASOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSURFACECURVESWEPTAREASOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFIXEDREFERENCESWEPTAREASOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCBOOLEANCLIPPINGRESULT", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCBOOLEANRESULT", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCSGSOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCHALFSPACESOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCPOLYGONALBOUNDEDHALFSPACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACETEDBREPWITHVOIDS", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCADVANCEDBREP", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCADVANCEDBREPWITHVOIDS", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCTRIANGULATEDIRREGULARNETWORK", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSECTIONEDSOLID", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSECTIONEDSOLIDHORIZONTAL", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSECTIONEDSURFACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCBLOCK", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCRIGHTCIRCULARCYLINDER", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCRIGHTCIRCULARCONE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSPHERE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCRECTANGULARPYRAMID", StringComparison.Ordinal) ||
                       typeName.StartsWith("IFCBSPLINESURFACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCBOUNDEDSURFACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCURVEBOUNDEDPLANE", StringComparison.Ordinal);
            }

            private static bool IsDirectGeometryType(string typeName)
            {
                return string.Equals(typeName, "IFCTRIANGULATEDFACESET", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCPOLYGONALFACESET", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACETEDBREP", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSHELLBASEDSURFACEMODEL", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACEBASEDSURFACEMODEL", StringComparison.Ordinal);
            }

            private static bool IsHelperType(string typeName)
            {
                return string.Equals(typeName, "IFCCARTESIANPOINTLIST3D", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCARTESIANPOINT", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCDIRECTION", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCAXIS2PLACEMENT3D", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCAXIS2PLACEMENT2D", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCARTESIANTRANSFORMATIONOPERATOR3D", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCLOCALPLACEMENT", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCINDEXEDPOLYGONALFACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCINDEXEDPOLYGONALFACEWITHVOIDS", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCLOSEDSHELL", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCOPENSHELL", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCCONNECTEDFACESET", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACEOUTERBOUND", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCFACEBOUND", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCPOLYLOOP", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCMAPPEDITEM", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCREPRESENTATIONMAP", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCMAPCONVERSION", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCPROJECTEDCRS", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCPRODUCTDEFINITIONSHAPE", StringComparison.Ordinal) ||
                       string.Equals(typeName, "IFCSHAPEREPRESENTATION", StringComparison.Ordinal);
            }

            private IfcMapConversion? ParseMapConversion(List<int> orderedIds)
            {
                IfcMapConversion? first = null;
                int firstId = 0;
                for (int i = 0; i < orderedIds.Count; ++i) {
                    StepEntity ent = entities[orderedIds[i]];
                    if (!string.Equals(ent.TypeName, "IFCMAPCONVERSION", StringComparison.Ordinal))
                        continue;
                    if (first != null) {
                        AddWarning("Multiple IFCMAPCONVERSION entities found; keeping #" + firstId + " and ignoring #" + ent.Id + ".");
                        continue;
                    }
                    if (ent.Args.Count < 5)
                        throw Abort(IfcStatus.InvalidFormat, "IFCMAPCONVERSION #" + ent.Id + " has fewer than 5 attributes.");

                    string? crsName = null;
                    if (ent.Args[1].Kind == StepValueKind.EntityRef &&
                        entities.TryGetValue(ent.Args[1].RefId, out StepEntity? crs) &&
                        string.Equals(crs.TypeName, "IFCPROJECTEDCRS", StringComparison.Ordinal) &&
                        crs.Args.Count >= 1 &&
                        crs.Args[0].TryGetString(out string rawName)) {
                        crsName = rawName;
                    }

                    double eastings = RequireDouble(ent.Args[2], "IFCMAPCONVERSION.Eastings", ent.Id);
                    double northings = RequireDouble(ent.Args[3], "IFCMAPCONVERSION.Northings", ent.Id);
                    double height = RequireDouble(ent.Args[4], "IFCMAPCONVERSION.OrthogonalHeight", ent.Id);
                    double abscissa = (ent.Args.Count > 5 && ent.Args[5].Kind != StepValueKind.Null)
                        ? RequireDouble(ent.Args[5], "IFCMAPCONVERSION.XAxisAbscissa", ent.Id)
                        : 1.0;
                    double ordinate = (ent.Args.Count > 6 && ent.Args[6].Kind != StepValueKind.Null)
                        ? RequireDouble(ent.Args[6], "IFCMAPCONVERSION.XAxisOrdinate", ent.Id)
                        : 0.0;
                    double scale = (ent.Args.Count > 7 && ent.Args[7].Kind != StepValueKind.Null)
                        ? RequireDouble(ent.Args[7], "IFCMAPCONVERSION.Scale", ent.Id)
                        : 1.0;

                    if (!(scale > 0.0) || !CadInternalMath.IsFinite(scale))
                        throw Abort(IfcStatus.InvalidFormat, "IFCMAPCONVERSION #" + ent.Id + " has non-positive or non-finite Scale.");

                    Vector3d dir = CadInternalMath.ScaleAndNormalize(new Vector3d(abscissa, ordinate, 0.0));
                    if (dir.x == 0.0 && dir.y == 0.0)
                        throw Abort(IfcStatus.InvalidFormat, "IFCMAPCONVERSION #" + ent.Id + " has zero XAxis direction.");

                    first = new IfcMapConversion(crsName, eastings, northings, height, abscissa, ordinate, scale);
                    firstId = ent.Id;
                }
                return first;
            }

            private Affine3d ResolveLocalPlacement(int placementId)
            {
                if (placementCache.TryGetValue(placementId, out var cached))
                    return cached.xform;

                // Walk parent chain iteratively to detect cycles and enforce MaxNestingDepth without stack overflow.
                var chain = new List<int>();
                var active = new HashSet<int>();
                int curId = placementId;
                Affine3d rootParent = Affine3d.Identity;
                int rootDepth = 0;

                while (true) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (placementCache.TryGetValue(curId, out var hit)) {
                        if (chain.Count + hit.depth > options.MaxNestingDepth)
                            throw Abort(IfcStatus.NestingDepthExceeded, "IFCLOCALPLACEMENT chain exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");
                        rootParent = hit.xform;
                        rootDepth = hit.depth;
                        break;
                    }
                    if (!active.Add(curId))
                        throw Abort(IfcStatus.CyclicPlacement, "Cyclic IFCLOCALPLACEMENT detected involving #" + curId + ".");
                    if (chain.Count >= options.MaxNestingDepth)
                        throw Abort(IfcStatus.NestingDepthExceeded, "IFCLOCALPLACEMENT chain exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");

                    if (!entities.TryGetValue(curId, out StepEntity? ent) ||
                        !string.Equals(ent.TypeName, "IFCLOCALPLACEMENT", StringComparison.Ordinal)) {
                        throw Abort(IfcStatus.InvalidFormat, "Missing or invalid IFCLOCALPLACEMENT #" + curId + ".");
                    }
                    chain.Add(curId);
                    if (ent.Args.Count >= 1 && ent.Args[0].Kind == StepValueKind.EntityRef) {
                        curId = ent.Args[0].RefId;
                    } else {
                        break;
                    }
                }

                Affine3d acc = rootParent;
                int accDepth = rootDepth;
                for (int i = chain.Count - 1; i >= 0; --i) {
                    int id = chain[i];
                    StepEntity ent = entities[id];
                    Affine3d rel = Affine3d.Identity;
                    if (ent.Args.Count >= 2 && ent.Args[1].Kind == StepValueKind.EntityRef)
                        rel = ResolveAxis2Placement(ent.Args[1].RefId);
                    acc = Affine3d.Compose(acc, rel);
                    accDepth += 1;
                    placementCache[id] = (acc, accDepth);
                }
                return acc;
            }

            private Affine3d ResolveAxis2Placement(int id)
            {
                if (!entities.TryGetValue(id, out StepEntity? ent))
                    throw Abort(IfcStatus.InvalidFormat, "Missing axis placement entity #" + id + ".");

                if (string.Equals(ent.TypeName, "IFCAXIS2PLACEMENT3D", StringComparison.Ordinal)) {
                    Vector3d loc = (ent.Args.Count >= 1 && ent.Args[0].Kind == StepValueKind.EntityRef)
                        ? ResolveCartesianPoint(ent.Args[0].RefId)
                        : Vector3d.Zero;
                    Vector3d axis = (ent.Args.Count >= 2 && ent.Args[1].Kind == StepValueKind.EntityRef)
                        ? ResolveDirection(ent.Args[1].RefId)
                        : Vector3d.AxisZ;
                    Vector3d refDir = (ent.Args.Count >= 3 && ent.Args[2].Kind == StepValueKind.EntityRef)
                        ? ResolveDirection(ent.Args[2].RefId)
                        : Vector3d.AxisX;
                    Matrix3d rot = CadInternalMath.BuildIfcAxes(axis, refDir);
                    return new Affine3d(rot, loc);
                }

                if (string.Equals(ent.TypeName, "IFCAXIS2PLACEMENT2D", StringComparison.Ordinal)) {
                    Vector3d loc = (ent.Args.Count >= 1 && ent.Args[0].Kind == StepValueKind.EntityRef)
                        ? ResolveCartesianPoint(ent.Args[0].RefId)
                        : Vector3d.Zero;
                    Vector3d refDir = (ent.Args.Count >= 2 && ent.Args[1].Kind == StepValueKind.EntityRef)
                        ? ResolveDirection(ent.Args[1].RefId)
                        : Vector3d.AxisX;
                    Matrix3d rot = CadInternalMath.BuildIfcAxes(Vector3d.AxisZ, new Vector3d(refDir.x, refDir.y, 0.0));
                    return new Affine3d(rot, new Vector3d(loc.x, loc.y, 0.0));
                }

                throw Abort(IfcStatus.InvalidFormat, "Unsupported placement entity #" + id + " (" + ent.TypeName + ").");
            }

            private Vector3d ResolveCartesianPoint(int id)
            {
                if (!entities.TryGetValue(id, out StepEntity? ent) ||
                    !string.Equals(ent.TypeName, "IFCCARTESIANPOINT", StringComparison.Ordinal) ||
                    ent.Args.Count < 1 ||
                    ent.Args[0].Kind != StepValueKind.List ||
                    ent.Args[0].ListValue == null) {
                    throw Abort(IfcStatus.InvalidFormat, "Missing or invalid IFCCARTESIANPOINT #" + id + ".");
                }
                var coords = ent.Args[0].ListValue!;
                if (coords.Count < 2)
                    throw Abort(IfcStatus.InvalidFormat, "IFCCARTESIANPOINT #" + id + " has fewer than 2 coordinates.");
                double x = RequireDouble(coords[0], "IFCCARTESIANPOINT.X", id);
                double y = RequireDouble(coords[1], "IFCCARTESIANPOINT.Y", id);
                double z = coords.Count >= 3 ? RequireDouble(coords[2], "IFCCARTESIANPOINT.Z", id) : 0.0;
                return new Vector3d(x, y, z);
            }

            private Vector3d ResolveDirection(int id)
            {
                if (!entities.TryGetValue(id, out StepEntity? ent) ||
                    !string.Equals(ent.TypeName, "IFCDIRECTION", StringComparison.Ordinal) ||
                    ent.Args.Count < 1 ||
                    ent.Args[0].Kind != StepValueKind.List ||
                    ent.Args[0].ListValue == null) {
                    throw Abort(IfcStatus.InvalidFormat, "Missing or invalid IFCDIRECTION #" + id + ".");
                }
                var ratios = ent.Args[0].ListValue!;
                if (ratios.Count < 2)
                    throw Abort(IfcStatus.InvalidFormat, "IFCDIRECTION #" + id + " has fewer than 2 components.");
                double x = RequireDouble(ratios[0], "IFCDIRECTION.X", id);
                double y = RequireDouble(ratios[1], "IFCDIRECTION.Y", id);
                double z = ratios.Count >= 3 ? RequireDouble(ratios[2], "IFCDIRECTION.Z", id) : 0.0;
                return new Vector3d(x, y, z);
            }

            private Vector3d[] ResolvePointList3D(int id)
            {
                if (pointListCache.TryGetValue(id, out Vector3d[]? cached))
                    return cached;
                if (!entities.TryGetValue(id, out StepEntity? ent) ||
                    !string.Equals(ent.TypeName, "IFCCARTESIANPOINTLIST3D", StringComparison.Ordinal) ||
                    ent.Args.Count < 1 ||
                    ent.Args[0].Kind != StepValueKind.List ||
                    ent.Args[0].ListValue == null) {
                    throw Abort(IfcStatus.InvalidFormat, "Missing or invalid IFCCARTESIANPOINTLIST3D #" + id + ".");
                }
                var rows = ent.Args[0].ListValue!;
                if (rows.Count > options.MaxVerticesPerMesh)
                    throw Abort(IfcStatus.LimitExceeded, "IFCCARTESIANPOINTLIST3D #" + id + " exceeds MaxVerticesPerMesh (" + options.MaxVerticesPerMesh + ").");

                var pts = new Vector3d[rows.Count];
                for (int i = 0; i < rows.Count; ++i) {
                    if (rows[i].Kind != StepValueKind.List || rows[i].ListValue == null || rows[i].ListValue!.Count < 3)
                        throw Abort(IfcStatus.InvalidFormat, "Invalid 3D point entry at index " + (i + 1) + " in IFCCARTESIANPOINTLIST3D #" + id + ".");
                    var tuple = rows[i].ListValue!;
                    double x = RequireDouble(tuple[0], "PointList.X", id);
                    double y = RequireDouble(tuple[1], "PointList.Y", id);
                    double z = RequireDouble(tuple[2], "PointList.Z", id);
                    pts[i] = new Vector3d(x, y, z);
                }
                pointListCache[id] = pts;
                return pts;
            }

            private Vector3d TransformPoint(Vector3d local, Affine3d placement)
            {
                Vector3d placed = placement.Apply(local);
                Vector3d finalPt = (options.ApplyMapConversion && mapConversion != null)
                    ? mapConversion.ToMapRelative(placed, options.OriginOffset)
                    : (placed - options.OriginOffset);
                if (!CadInternalMath.IsFinite(finalPt))
                    throw Abort(IfcStatus.NonFiniteValue, "Transformed IFC vertex coordinate is non-finite.");
                return CadInternalMath.NormalizeZero(finalPt);
            }

            private DMesh3? BuildGeometryItem(StepEntity item, Affine3d placement)
            {
                if (string.Equals(item.TypeName, "IFCTRIANGULATEDFACESET", StringComparison.Ordinal))
                    return BuildTriangulatedFaceSet(item, placement);
                if (string.Equals(item.TypeName, "IFCPOLYGONALFACESET", StringComparison.Ordinal))
                    return BuildPolygonalFaceSet(item, placement);
                if (string.Equals(item.TypeName, "IFCFACETEDBREP", StringComparison.Ordinal))
                    return BuildFacetedBrep(item, placement);
                if (string.Equals(item.TypeName, "IFCSHELLBASEDSURFACEMODEL", StringComparison.Ordinal))
                    return BuildSurfaceModel(item, placement, "IFCSHELLBASEDSURFACEMODEL");
                if (string.Equals(item.TypeName, "IFCFACEBASEDSURFACEMODEL", StringComparison.Ordinal))
                    return BuildSurfaceModel(item, placement, "IFCFACEBASEDSURFACEMODEL");
                return null;
            }

            private DMesh3 BuildTriangulatedFaceSet(StepEntity item, Affine3d placement)
            {
                if (item.Args.Count < 4 || item.Args[0].Kind != StepValueKind.EntityRef)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid IFCTRIANGULATEDFACESET #" + item.Id + ".");

                Vector3d[] pts = ResolvePointList3D(item.Args[0].RefId);
                if (item.Args[3].Kind != StepValueKind.List || item.Args[3].ListValue == null)
                    throw Abort(IfcStatus.InvalidFormat, "IFCTRIANGULATEDFACESET #" + item.Id + " missing CoordIndex list.");

                int[]? pnIndex = null;
                if (item.Args.Count >= 5 && item.Args[4].Kind == StepValueKind.List && item.Args[4].ListValue != null)
                    pnIndex = ParseIndexList(item.Args[4].ListValue!, pts.Length, "PnIndex", item.Id);

                var coordIndex = item.Args[3].ListValue!;
                if ((long)coordIndex.Count * 3 > options.MaxIndicesPerFaceSet)
                    throw Abort(IfcStatus.LimitExceeded, "IFCTRIANGULATEDFACESET #" + item.Id + " exceeds MaxIndicesPerFaceSet.");

                var mesh = new DMesh3(false, false, false, false);
                var weld = new Dictionary<CadVec3Key, int>();

                for (int i = 0; i < coordIndex.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (coordIndex[i].Kind != StepValueKind.List || coordIndex[i].ListValue == null || coordIndex[i].ListValue!.Count < 3)
                        throw Abort(IfcStatus.InvalidFormat, "Invalid triangle tuple at index " + (i + 1) + " in IFCTRIANGULATEDFACESET #" + item.Id + ".");
                    var tri = coordIndex[i].ListValue!;
                    int p0 = ResolveOneBasedIndex(tri[0], pts.Length, pnIndex, item.Id);
                    int p1 = ResolveOneBasedIndex(tri[1], pts.Length, pnIndex, item.Id);
                    int p2 = ResolveOneBasedIndex(tri[2], pts.Length, pnIndex, item.Id);

                    if (p0 == p1 || p1 == p2 || p0 == p2) {
                        AddWarning("Skipped degenerate triangle in IFCTRIANGULATEDFACESET #" + item.Id + ".");
                        continue;
                    }

                    Vector3d v0 = TransformPoint(pts[p0], placement);
                    Vector3d v1 = TransformPoint(pts[p1], placement);
                    Vector3d v2 = TransformPoint(pts[p2], placement);
                    if (placement.FlipsOrientation)
                        AppendWeldedTriangle(mesh, weld, v0, v2, v1, item.Id);
                    else
                        AppendWeldedTriangle(mesh, weld, v0, v1, v2, item.Id);
                }
                return mesh;
            }

            private static int GetOrAddLocalVertex(List<Vector3d> localPts, Dictionary<CadVec3Key, int> localMap, Vector3d wp)
            {
                Vector3d norm = CadInternalMath.NormalizeZero(wp);
                var key = new CadVec3Key(norm);
                if (localMap.TryGetValue(key, out int id))
                    return id;
                id = localPts.Count;
                localPts.Add(norm);
                localMap[key] = id;
                return id;
            }

            private DMesh3 BuildPolygonalFaceSet(StepEntity item, Affine3d placement)
            {
                if (item.Args.Count < 3 || item.Args[0].Kind != StepValueKind.EntityRef)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid IFCPOLYGONALFACESET #" + item.Id + ".");

                Vector3d[] pts = ResolvePointList3D(item.Args[0].RefId);
                if (item.Args[2].Kind != StepValueKind.List || item.Args[2].ListValue == null)
                    throw Abort(IfcStatus.InvalidFormat, "IFCPOLYGONALFACESET #" + item.Id + " missing Faces list.");

                int[]? pnIndex = null;
                if (item.Args.Count >= 4 && item.Args[3].Kind == StepValueKind.List && item.Args[3].ListValue != null)
                    pnIndex = ParseIndexList(item.Args[3].ListValue!, pts.Length, "PnIndex", item.Id);

                var faces = item.Args[2].ListValue!;
                long totalIndices = 0;

                var mesh = new DMesh3(false, false, false, false);
                var weld = new Dictionary<CadVec3Key, int>();

                for (int f = 0; f < faces.Count; ++f) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (faces[f].Kind != StepValueKind.EntityRef || !entities.TryGetValue(faces[f].RefId, out StepEntity? faceEnt))
                        throw Abort(IfcStatus.InvalidFormat, "Invalid face reference in IFCPOLYGONALFACESET #" + item.Id + ".");

                    bool isWithVoids = string.Equals(faceEnt.TypeName, "IFCINDEXEDPOLYGONALFACEWITHVOIDS", StringComparison.Ordinal);
                    bool isPlain = string.Equals(faceEnt.TypeName, "IFCINDEXEDPOLYGONALFACE", StringComparison.Ordinal);
                    if (!isPlain && !isWithVoids)
                        throw Abort(IfcStatus.InvalidFormat, "Unsupported face entity #" + faceEnt.Id + " (" + faceEnt.TypeName + ").");

                    if (faceEnt.Args.Count < 1 || faceEnt.Args[0].Kind != StepValueKind.List || faceEnt.Args[0].ListValue == null)
                        throw Abort(IfcStatus.InvalidFormat, "Face #" + faceEnt.Id + " missing CoordIndex list.");

                    var outerRaw = faceEnt.Args[0].ListValue!;
                    totalIndices += outerRaw.Count;
                    if (totalIndices > options.MaxIndicesPerFaceSet)
                        throw Abort(IfcStatus.LimitExceeded, "IFCPOLYGONALFACESET #" + item.Id + " exceeds MaxIndicesPerFaceSet.");

                    var localPts = new List<Vector3d>(outerRaw.Count);
                    var localMap = new Dictionary<CadVec3Key, int>(outerRaw.Count);

                    var outerPts = new List<Vector3d>(outerRaw.Count);
                    var outerLocalIds = new List<int>(outerRaw.Count);
                    for (int k = 0; k < outerRaw.Count; ++k) {
                        int pIdx = ResolveOneBasedIndex(outerRaw[k], pts.Length, pnIndex, faceEnt.Id);
                        Vector3d wp = TransformPoint(pts[pIdx], placement);
                        int lid = GetOrAddLocalVertex(localPts, localMap, wp);
                        if (outerLocalIds.Count == 0 || lid != outerLocalIds[outerLocalIds.Count - 1]) {
                            outerPts.Add(wp);
                            outerLocalIds.Add(lid);
                        }
                    }
                    if (outerLocalIds.Count > 1 && outerLocalIds[outerLocalIds.Count - 1] == outerLocalIds[0]) {
                        outerLocalIds.RemoveAt(outerLocalIds.Count - 1);
                        outerPts.RemoveAt(outerPts.Count - 1);
                    }

                    List<IReadOnlyList<Vector3d>>? holes3d = null;
                    List<IReadOnlyList<int>>? holeLocalIds = null;
                    if (isWithVoids && faceEnt.Args.Count >= 2 && faceEnt.Args[1].Kind == StepValueKind.List && faceEnt.Args[1].ListValue != null) {
                        var innerLists = faceEnt.Args[1].ListValue!;
                        holes3d = new List<IReadOnlyList<Vector3d>>(innerLists.Count);
                        holeLocalIds = new List<IReadOnlyList<int>>(innerLists.Count);
                        for (int h = 0; h < innerLists.Count; ++h) {
                            if (innerLists[h].Kind != StepValueKind.List || innerLists[h].ListValue == null)
                                throw Abort(IfcStatus.InvalidFormat, "Invalid void loop in IFCINDEXEDPOLYGONALFACEWITHVOIDS #" + faceEnt.Id + ".");
                            var innerRaw = innerLists[h].ListValue!;
                            totalIndices += innerRaw.Count;
                            if (totalIndices > options.MaxIndicesPerFaceSet)
                                throw Abort(IfcStatus.LimitExceeded, "IFCPOLYGONALFACESET #" + item.Id + " exceeds MaxIndicesPerFaceSet.");

                            var hPts = new List<Vector3d>(innerRaw.Count);
                            var hIds = new List<int>(innerRaw.Count);
                            for (int k = 0; k < innerRaw.Count; ++k) {
                                int pIdx = ResolveOneBasedIndex(innerRaw[k], pts.Length, pnIndex, faceEnt.Id);
                                Vector3d wp = TransformPoint(pts[pIdx], placement);
                                int lid = GetOrAddLocalVertex(localPts, localMap, wp);
                                if (hIds.Count == 0 || lid != hIds[hIds.Count - 1]) {
                                    hPts.Add(wp);
                                    hIds.Add(lid);
                                }
                            }
                            if (hIds.Count > 1 && hIds[hIds.Count - 1] == hIds[0]) {
                                hIds.RemoveAt(hIds.Count - 1);
                                hPts.RemoveAt(hPts.Count - 1);
                            }
                            if (hIds.Count >= 3) {
                                holes3d.Add(hPts);
                                holeLocalIds.Add(hIds);
                            }
                        }
                    }

                    if (!CadInternalMath.TryTriangulatePlanarFace(outerPts, outerLocalIds, holes3d, holeLocalIds, out List<Index3i> tris, out string? triErr, cancellationToken)) {
                        AddWarning("Skipped face #" + faceEnt.Id + " in IFCPOLYGONALFACESET #" + item.Id + ": " + triErr);
                        continue;
                    }
                    // Commit vertices only after face triangulation succeeds (prevents orphan vertices).
                    for (int t = 0; t < tris.Count; ++t) {
                        Index3i tri = tris[t];
                        if (placement.FlipsOrientation)
                            AppendWeldedTriangle(mesh, weld, localPts[tri.a], localPts[tri.c], localPts[tri.b], item.Id);
                        else
                            AppendWeldedTriangle(mesh, weld, localPts[tri.a], localPts[tri.b], localPts[tri.c], item.Id);
                    }
                }
                return mesh;
            }

            private DMesh3 BuildFacetedBrep(StepEntity item, Affine3d placement)
            {
                if (item.Args.Count < 1 || item.Args[0].Kind != StepValueKind.EntityRef)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid IFCFACETEDBREP #" + item.Id + ".");
                if (!entities.TryGetValue(item.Args[0].RefId, out StepEntity? shell) ||
                    !string.Equals(shell.TypeName, "IFCCLOSEDSHELL", StringComparison.Ordinal) ||
                    shell.Args.Count < 1 ||
                    shell.Args[0].Kind != StepValueKind.List ||
                    shell.Args[0].ListValue == null) {
                    throw Abort(IfcStatus.InvalidFormat, "IFCFACETEDBREP #" + item.Id + " missing valid IFCCLOSEDSHELL.");
                }

                var mesh = new DMesh3(false, false, false, false);
                var weld = new Dictionary<CadVec3Key, int>();
                long totalVertices = 0;
                BuildShellInto(shell, item.Id, "IFCFACETEDBREP", placement, mesh, weld, ref totalVertices);
                return mesh;
            }

            private DMesh3 BuildSurfaceModel(StepEntity item, Affine3d placement, string ownerType)
            {
                if (item.Args.Count < 1 || item.Args[0].Kind != StepValueKind.List || item.Args[0].ListValue == null)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid " + ownerType + " #" + item.Id + ".");

                var mesh = new DMesh3(false, false, false, false);
                var weld = new Dictionary<CadVec3Key, int>();
                long totalVertices = 0;
                var shells = item.Args[0].ListValue!;
                bool isFaceBased = string.Equals(ownerType, "IFCFACEBASEDSURFACEMODEL", StringComparison.Ordinal);

                for (int s = 0; s < shells.Count; ++s) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (shells[s].Kind != StepValueKind.EntityRef ||
                        !entities.TryGetValue(shells[s].RefId, out StepEntity? shell)) {
                        throw Abort(IfcStatus.InvalidFormat, ownerType + " #" + item.Id + " references invalid shell/face set.");
                    }
                    bool isClosed = string.Equals(shell.TypeName, "IFCCLOSEDSHELL", StringComparison.Ordinal);
                    bool isOpen = string.Equals(shell.TypeName, "IFCOPENSHELL", StringComparison.Ordinal);
                    bool isConnected = string.Equals(shell.TypeName, "IFCCONNECTEDFACESET", StringComparison.Ordinal);
                    if (isConnected && !isFaceBased) {
                        AddWarning("Skipped IFCCONNECTEDFACESET #" + shell.Id + " inside " + ownerType + " #" + item.Id + " (expected IFCCLOSEDSHELL or IFCOPENSHELL).");
                        continue;
                    }
                    if ((!isClosed && !isOpen && !isConnected) ||
                        shell.Args.Count < 1 ||
                        shell.Args[0].Kind != StepValueKind.List ||
                        shell.Args[0].ListValue == null) {
                        throw Abort(IfcStatus.InvalidFormat, ownerType + " #" + item.Id + " references invalid shell/face set.");
                    }
                    BuildShellInto(shell, item.Id, ownerType, placement, mesh, weld, ref totalVertices);
                }
                return mesh;
            }

            private void BuildShellInto(
                StepEntity shell,
                int ownerItemId,
                string ownerType,
                Affine3d placement,
                DMesh3 mesh,
                Dictionary<CadVec3Key, int> weld,
                ref long totalVertices)
            {
                var faces = shell.Args[0].ListValue!;
                for (int f = 0; f < faces.Count; ++f) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (faces[f].Kind != StepValueKind.EntityRef ||
                        !entities.TryGetValue(faces[f].RefId, out StepEntity? faceEnt) ||
                        !string.Equals(faceEnt.TypeName, "IFCFACE", StringComparison.Ordinal) ||
                        faceEnt.Args.Count < 1 ||
                        faceEnt.Args[0].Kind != StepValueKind.List ||
                        faceEnt.Args[0].ListValue == null) {
                        throw Abort(IfcStatus.InvalidFormat, "Invalid IFCFACE entry in " + shell.TypeName + " #" + shell.Id + ".");
                    }

                    var bounds = faceEnt.Args[0].ListValue!;
                    var localPts = new List<Vector3d>();
                    var localMap = new Dictionary<CadVec3Key, int>();
                    var candidateLoops = new List<(List<Vector3d> pts, List<int> vids, bool isOuter)>(bounds.Count);

                    for (int b = 0; b < bounds.Count; ++b) {
                        if (bounds[b].Kind != StepValueKind.EntityRef || !entities.TryGetValue(bounds[b].RefId, out StepEntity? boundEnt))
                            throw Abort(IfcStatus.InvalidFormat, "Invalid face bound reference in IFCFACE #" + faceEnt.Id + ".");

                        bool isOuter = string.Equals(boundEnt.TypeName, "IFCFACEOUTERBOUND", StringComparison.Ordinal);
                        bool isInner = string.Equals(boundEnt.TypeName, "IFCFACEBOUND", StringComparison.Ordinal);
                        if (!isOuter && !isInner)
                            throw Abort(IfcStatus.InvalidFormat, "Unsupported face bound #" + boundEnt.Id + " (" + boundEnt.TypeName + ").");
                        if (boundEnt.Args.Count < 2 || boundEnt.Args[0].Kind != StepValueKind.EntityRef)
                            throw Abort(IfcStatus.InvalidFormat, "Invalid face bound #" + boundEnt.Id + ".");

                        bool orientation = true;
                        if (boundEnt.Args[1].TryGetBool(out bool bOri))
                            orientation = bOri;

                        if (!entities.TryGetValue(boundEnt.Args[0].RefId, out StepEntity? loopEnt) ||
                            !string.Equals(loopEnt.TypeName, "IFCPOLYLOOP", StringComparison.Ordinal) ||
                            loopEnt.Args.Count < 1 ||
                            loopEnt.Args[0].Kind != StepValueKind.List ||
                            loopEnt.Args[0].ListValue == null) {
                            throw Abort(IfcStatus.InvalidFormat, "Invalid IFCPOLYLOOP referenced by face bound #" + boundEnt.Id + ".");
                        }

                        var rawPts = loopEnt.Args[0].ListValue!;
                        totalVertices += rawPts.Count;
                        if (totalVertices > options.MaxIndicesPerFaceSet)
                            throw Abort(IfcStatus.LimitExceeded, ownerType + " #" + ownerItemId + " exceeds MaxIndicesPerFaceSet.");

                        var lPts = new List<Vector3d>(rawPts.Count);
                        var lIds = new List<int>(rawPts.Count);
                        for (int k = 0; k < rawPts.Count; ++k) {
                            int idx = orientation ? k : (rawPts.Count - 1 - k);
                            if (rawPts[idx].Kind != StepValueKind.EntityRef)
                                throw Abort(IfcStatus.InvalidFormat, "Invalid point reference in IFCPOLYLOOP #" + loopEnt.Id + ".");
                            Vector3d wp = TransformPoint(ResolveCartesianPoint(rawPts[idx].RefId), placement);
                            int lid = GetOrAddLocalVertex(localPts, localMap, wp);
                            if (lIds.Count == 0 || lid != lIds[lIds.Count - 1]) {
                                lPts.Add(wp);
                                lIds.Add(lid);
                            }
                        }
                        if (lIds.Count > 1 && lIds[lIds.Count - 1] == lIds[0]) {
                            lIds.RemoveAt(lIds.Count - 1);
                            lPts.RemoveAt(lPts.Count - 1);
                        }
                        if (lIds.Count >= 3)
                            candidateLoops.Add((lPts, lIds, isOuter));
                    }

                    if (candidateLoops.Count == 0)
                        continue;

                    int outerIdx = -1;
                    for (int c = 0; c < candidateLoops.Count; ++c) {
                        if (candidateLoops[c].isOuter) { outerIdx = c; break; }
                    }
                    if (outerIdx < 0)
                        outerIdx = PickLargestAreaLoop(candidateLoops);

                    List<Vector3d> outerPts = candidateLoops[outerIdx].pts;
                    List<int> outerLocalIds = candidateLoops[outerIdx].vids;
                    List<IReadOnlyList<Vector3d>>? holes3d = null;
                    List<IReadOnlyList<int>>? holeLocalIds = null;
                    if (candidateLoops.Count > 1) {
                        holes3d = new List<IReadOnlyList<Vector3d>>(candidateLoops.Count - 1);
                        holeLocalIds = new List<IReadOnlyList<int>>(candidateLoops.Count - 1);
                        for (int c = 0; c < candidateLoops.Count; ++c) {
                            if (c == outerIdx) continue;
                            holes3d.Add(candidateLoops[c].pts);
                            holeLocalIds.Add(candidateLoops[c].vids);
                        }
                    }

                    if (!CadInternalMath.TryTriangulatePlanarFace(outerPts, outerLocalIds, holes3d, holeLocalIds, out List<Index3i> tris, out string? triErr, cancellationToken)) {
                        AddWarning("Skipped face #" + faceEnt.Id + " in " + ownerType + " #" + ownerItemId + ": " + triErr);
                        continue;
                    }
                    // Commit vertices only after face triangulation succeeds (prevents orphan vertices).
                    for (int t = 0; t < tris.Count; ++t) {
                        Index3i tri = tris[t];
                        if (placement.FlipsOrientation)
                            AppendWeldedTriangle(mesh, weld, localPts[tri.a], localPts[tri.c], localPts[tri.b], ownerItemId);
                        else
                            AppendWeldedTriangle(mesh, weld, localPts[tri.a], localPts[tri.b], localPts[tri.c], ownerItemId);
                    }
                }
            }

            private static int PickLargestAreaLoop(List<(List<Vector3d> pts, List<int> vids, bool isOuter)> loops)
            {
                // Shared power-of-two scale across all loops prevents overflow/underflow at 2^+-540.
                // If any relative difference overflows, pre-scale vertices by maxCoord before subtracting.
                double maxAbs = 0.0;
                double maxCoord = 0.0;
                bool anyDiffOverflow = false;
                for (int i = 0; i < loops.Count; ++i) {
                    var pts = loops[i].pts;
                    if (pts.Count == 0) continue;
                    Vector3d o = pts[0];
                    double om = Math.Max(Math.Abs(o.x), Math.Max(Math.Abs(o.y), Math.Abs(o.z)));
                    if (om > maxCoord) maxCoord = om;
                    for (int k = 1; k < pts.Count; ++k) {
                        Vector3d p = pts[k];
                        double pm = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                        if (pm > maxCoord) maxCoord = pm;
                        Vector3d d = p - o;
                        if (!CadInternalMath.IsFinite(d)) {
                            anyDiffOverflow = true;
                            continue;
                        }
                        double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                        if (m > maxAbs) maxAbs = m;
                    }
                }

                if (anyDiffOverflow) {
                    if (!(maxCoord > 0.0) || !CadInternalMath.IsFinite(maxCoord))
                        return 0;
                    double sc = CadInternalMath.Pow2Inv(maxCoord);
                    int bestScaledIdx = 0;
                    double bestScaledLen = -1.0;
                    for (int i = 0; i < loops.Count; ++i) {
                        var pts = loops[i].pts;
                        if (pts.Count < 3) continue;
                        Vector3d oS = pts[0] * sc;
                        Vector3d n = Vector3d.Zero;
                        for (int k = 1; k + 1 < pts.Count; ++k) {
                            Vector3d a = pts[k] * sc - oS;
                            Vector3d b = pts[k + 1] * sc - oS;
                            n += a.Cross(b);
                        }
                        double len = n.LengthSquared;
                        if (len > bestScaledLen) {
                            bestScaledLen = len;
                            bestScaledIdx = i;
                        }
                    }
                    return bestScaledIdx;
                }

                if (!(maxAbs > 0.0))
                    return 0;

                int exp = CadInternalMath.ExtractExp2(maxAbs);
                bool twoStep = exp < -1022 || exp > 1022;
                int sExp1 = exp > 0 ? -512 : 512;
                double s1 = twoStep ? CadInternalMath.Pow2(sExp1) : CadInternalMath.Pow2(-exp);
                double s2 = twoStep ? CadInternalMath.Pow2(-exp - sExp1) : 1.0;

                int bestIdx = 0;
                double bestLen = -1.0;
                for (int i = 0; i < loops.Count; ++i) {
                    var pts = loops[i].pts;
                    if (pts.Count < 3) continue;
                    Vector3d o = pts[0];
                    Vector3d n = Vector3d.Zero;
                    for (int k = 1; k + 1 < pts.Count; ++k) {
                        Vector3d a = pts[k] - o;
                        Vector3d b = pts[k + 1] - o;
                        if (twoStep) {
                            a = new Vector3d((a.x * s1) * s2, (a.y * s1) * s2, (a.z * s1) * s2);
                            b = new Vector3d((b.x * s1) * s2, (b.y * s1) * s2, (b.z * s1) * s2);
                        } else {
                            a *= s1;
                            b *= s1;
                        }
                        n += a.Cross(b);
                    }
                    double len = n.LengthSquared;
                    if (len > bestLen) {
                        bestLen = len;
                        bestIdx = i;
                    }
                }
                return bestIdx;
            }

            private static int[] ParseIndexList(List<StepValue> raw, int maxTargetCount, string label, int entityId)
            {
                var result = new int[raw.Count];
                for (int i = 0; i < raw.Count; ++i) {
                    if (!raw[i].TryGetInt(out int idx))
                        throw Abort(IfcStatus.InvalidFormat, "Non-integer entry in " + label + " on #" + entityId + ".");
                    if (idx < 1 || idx > maxTargetCount)
                        throw Abort(IfcStatus.InvalidIndex, label + " value " + idx + " out of range [1.." + maxTargetCount + "] on #" + entityId + ".");
                    result[i] = idx;
                }
                return result;
            }

            private static int ResolveOneBasedIndex(StepValue val, int pointCount, int[]? pnIndex, int entityId)
            {
                if (!val.TryGetInt(out int idx))
                    throw Abort(IfcStatus.InvalidFormat, "Non-integer face index on #" + entityId + ".");
                if (pnIndex != null) {
                    if (idx < 1 || idx > pnIndex.Length)
                        throw Abort(IfcStatus.InvalidIndex, "CoordIndex " + idx + " out of PnIndex range [1.." + pnIndex.Length + "] on #" + entityId + ".");
                    idx = pnIndex[idx - 1];
                }
                if (idx < 1 || idx > pointCount)
                    throw Abort(IfcStatus.InvalidIndex, "Point index " + idx + " out of coordinate range [1.." + pointCount + "] on #" + entityId + ".");
                return idx - 1;
            }

            private int GetOrAddWeldedVertex(DMesh3 mesh, Dictionary<CadVec3Key, int> weld, Vector3d p)
            {
                Vector3d norm = CadInternalMath.NormalizeZero(p);
                var key = new CadVec3Key(norm);
                if (weld.TryGetValue(key, out int vid))
                    return vid;
                if (mesh.VertexCount >= options.MaxVerticesPerMesh)
                    throw Abort(IfcStatus.LimitExceeded, "Mesh vertex count exceeds MaxVerticesPerMesh (" + options.MaxVerticesPerMesh + ").");
                vid = mesh.AppendVertex(norm);
                weld[key] = vid;
                return vid;
            }

            private void AppendWeldedTriangle(DMesh3 mesh, Dictionary<CadVec3Key, int> weld, Vector3d p0, Vector3d p1, Vector3d p2, int entityId)
            {
                int v0 = GetOrAddWeldedVertex(mesh, weld, p0);
                int v1 = GetOrAddWeldedVertex(mesh, weld, p1);
                int v2 = GetOrAddWeldedVertex(mesh, weld, p2);
                if (v0 == v1 || v1 == v2 || v0 == v2) {
                    AddWarning("Skipped degenerate triangle after coordinate welding in IFC entity #" + entityId + ".");
                    return;
                }
                AppendTriangleWithFallback(mesh, v0, v1, v2, entityId);
            }

            private void AppendTriangleWithFallback(DMesh3 mesh, int v0, int v1, int v2, int entityId)
            {
                if (v0 == v1 || v1 == v2 || v0 == v2)
                    return;
                if (mesh.AppendTriangle(v0, v1, v2) >= 0)
                    return;

                // Enforce MaxVerticesPerMesh before detaching non-manifold or duplicate-edge triangles.
                if ((long)mesh.VertexCount + 3 > options.MaxVerticesPerMesh)
                    throw Abort(IfcStatus.LimitExceeded, "Mesh vertex count exceeds MaxVerticesPerMesh (" + options.MaxVerticesPerMesh + ").");

                // Keep geometry visible with a warning rather than silently dropping non-manifold triangles.
                Vector3d p0 = mesh.GetVertex(v0);
                Vector3d p1 = mesh.GetVertex(v1);
                Vector3d p2 = mesh.GetVertex(v2);
                int u0 = mesh.AppendVertex(p0);
                int u1 = mesh.AppendVertex(p1);
                int u2 = mesh.AppendVertex(p2);
                mesh.AppendTriangle(u0, u1, u2);
                AddWarning("Detached triangle vertices due to non-manifold or duplicate edge in IFC entity #" + entityId + ".");
            }

            private static double RequireDouble(StepValue v, string label, int entityId)
            {
                if (!v.TryGetDouble(out double d))
                    throw Abort(IfcStatus.InvalidFormat, "Expected numeric value for " + label + " on #" + entityId + ".");
                if (!CadInternalMath.IsFinite(d))
                    throw Abort(IfcStatus.NonFiniteValue, "Non-finite value for " + label + " on #" + entityId + ".");
                return d;
            }

            private void AddWarning(string message)
            {
                if (warnings.Count < options.MaxWarnings)
                    warnings.Add(message);
            }

            private static StepAbortException Abort(IfcStatus status, string message) => new StepAbortException(status, message);
        }
    }
}

// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    internal enum StepValueKind
    {
        Null = 0,
        Derived,
        EntityRef,
        Integer,
        Real,
        String,
        Enum,
        List,
        TypedValue
    }

    internal sealed class StepValue
    {
        public readonly StepValueKind Kind;
        public readonly int RefId;
        public readonly long IntValue;
        public readonly double RealValue;
        public readonly string? StringValue;
        public readonly List<StepValue>? ListValue;
        public readonly StepValue? InnerValue;

        private StepValue(
            StepValueKind kind,
            int refId = 0,
            long intValue = 0,
            double realValue = 0.0,
            string? stringValue = null,
            List<StepValue>? listValue = null,
            StepValue? innerValue = null)
        {
            Kind = kind;
            RefId = refId;
            IntValue = intValue;
            RealValue = realValue;
            StringValue = stringValue;
            ListValue = listValue;
            InnerValue = innerValue;
        }

        public static readonly StepValue Null = new StepValue(StepValueKind.Null);
        public static readonly StepValue Derived = new StepValue(StepValueKind.Derived);
        public static StepValue EntityRef(int id) => new StepValue(StepValueKind.EntityRef, refId: id);
        public static StepValue Integer(long v) => new StepValue(StepValueKind.Integer, intValue: v);
        public static StepValue Real(double v) => new StepValue(StepValueKind.Real, realValue: v);
        public static StepValue String(string s) => new StepValue(StepValueKind.String, stringValue: s);
        public static StepValue Enum(string e) => new StepValue(StepValueKind.Enum, stringValue: e);
        public static StepValue List(List<StepValue> items) => new StepValue(StepValueKind.List, listValue: items);
        public static StepValue Typed(string typeName, StepValue inner) => new StepValue(StepValueKind.TypedValue, stringValue: typeName, innerValue: inner);

        public bool TryGetDouble(out double value)
        {
            if (Kind == StepValueKind.Real) { value = RealValue; return true; }
            if (Kind == StepValueKind.Integer) { value = IntValue; return true; }
            if (Kind == StepValueKind.TypedValue && InnerValue != null) return InnerValue.TryGetDouble(out value);
            value = 0.0;
            return false;
        }

        public bool TryGetInt(out int value)
        {
            if (Kind == StepValueKind.Integer && IntValue >= int.MinValue && IntValue <= int.MaxValue) {
                value = (int)IntValue;
                return true;
            }
            if (Kind == StepValueKind.TypedValue && InnerValue != null) return InnerValue.TryGetInt(out value);
            value = 0;
            return false;
        }

        public bool TryGetBool(out bool value)
        {
            if (Kind == StepValueKind.Enum && StringValue != null) {
                if (string.Equals(StringValue, "T", StringComparison.OrdinalIgnoreCase)) { value = true; return true; }
                if (string.Equals(StringValue, "F", StringComparison.OrdinalIgnoreCase)) { value = false; return true; }
            }
            if (Kind == StepValueKind.TypedValue && InnerValue != null) return InnerValue.TryGetBool(out value);
            value = false;
            return false;
        }

        public bool TryGetString(out string value)
        {
            if (Kind == StepValueKind.String && StringValue != null) { value = StringValue; return true; }
            if (Kind == StepValueKind.TypedValue && InnerValue != null) return InnerValue.TryGetString(out value);
            value = string.Empty;
            return false;
        }
    }

    internal sealed class StepEntity
    {
        public readonly int Id;
        public readonly string TypeName;
        public readonly List<StepValue> Args;

        public StepEntity(int id, string typeName, List<StepValue> args)
        {
            Id = id;
            TypeName = typeName;
            Args = args;
        }
    }

    internal sealed class StepAbortException : Exception
    {
        public readonly IfcStatus Status;
        public StepAbortException(IfcStatus status, string message) : base(message)
        {
            Status = status;
        }
    }

    /// <summary>
    /// Clean-room ISO 10303-21 (STEP-SPF) streaming lexer and entity table parser.
    /// Enforces byte, entity, nesting-depth, and list-size caps plus cooperative cancellation.
    /// </summary>
    internal sealed class StepSpfParser
    {
        private enum TokenKind
        {
            Eof = 0,
            LParen,
            RParen,
            Comma,
            Semicolon,
            Equals,
            Dollar,
            Asterisk,
            EntityRef,
            Keyword,
            String,
            Enum,
            Number
        }

        private readonly struct Token
        {
            public readonly TokenKind Kind;
            public readonly string Text;
            public Token(TokenKind kind, string text)
            {
                Kind = kind;
                Text = text;
            }
        }

        private readonly TextReader reader;
        private readonly IfcReadOptions options;
        private readonly CancellationToken cancellationToken;
        private readonly List<string> warnings;
        private readonly HashSet<int> seenIds = new HashSet<int>();
        private readonly long maxListItems;

        private bool hasPeekChar;
        private int peekChar;
        private bool hasPeekToken;
        private Token peekToken;
        private int line = 1;
        private int tokenCounter;

        public readonly List<string> Schemas = new List<string>();
        public readonly Dictionary<int, StepEntity> Entities = new Dictionary<int, StepEntity>();
        public readonly Dictionary<int, string> EntityTypeNames = new Dictionary<int, string>();
        private readonly Dictionary<string, string> typeNamePool = new Dictionary<string, string>(StringComparer.Ordinal);

        private static readonly HashSet<string> RetainedTypes = new HashSet<string>(StringComparer.OrdinalIgnoreCase) {
            "IFCCARTESIANPOINTLIST3D",
            "IFCCARTESIANPOINT",
            "IFCDIRECTION",
            "IFCAXIS2PLACEMENT3D",
            "IFCAXIS2PLACEMENT2D",
            "IFCCARTESIANTRANSFORMATIONOPERATOR3D",
            "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM",
            "IFCLOCALPLACEMENT",
            "IFCTRIANGULATEDFACESET",
            "IFCPOLYGONALFACESET",
            "IFCINDEXEDPOLYGONALFACE",
            "IFCINDEXEDPOLYGONALFACEWITHVOIDS",
            "IFCFACETEDBREP",
            "IFCSHELLBASEDSURFACEMODEL",
            "IFCFACEBASEDSURFACEMODEL",
            "IFCCLOSEDSHELL",
            "IFCOPENSHELL",
            "IFCCONNECTEDFACESET",
            "IFCFACE",
            "IFCFACEOUTERBOUND",
            "IFCFACEBOUND",
            "IFCPOLYLOOP",
            "IFCMAPPEDITEM",
            "IFCREPRESENTATIONMAP",
            "IFCMAPCONVERSION",
            "IFCPROJECTEDCRS",
            "IFCPRODUCTDEFINITIONSHAPE",
            "IFCSHAPEREPRESENTATION"
        };

        public StepSpfParser(TextReader reader, IfcReadOptions options, List<string> warnings, CancellationToken cancellationToken)
        {
            this.reader = reader;
            this.options = options;
            this.warnings = warnings;
            this.cancellationToken = cancellationToken;
            long vCap = Math.Max(1L, options.MaxVerticesPerMesh);
            long iCap = Math.Max(1L, options.MaxIndicesPerFaceSet);
            maxListItems = Math.Max(vCap, iCap);
        }

        public void Parse()
        {
            Token first = NextToken();
            if (first.Kind != TokenKind.Keyword || !string.Equals(first.Text, "ISO-10303-21", StringComparison.OrdinalIgnoreCase))
                throw Abort(IfcStatus.InvalidFormat, "Missing ISO-10303-21; header at line " + line + ".");
            Expect(TokenKind.Semicolon, ";");

            bool sawData = false;
            bool sawEnd = false;

            while (true) {
                Token tok = NextToken();
                if (tok.Kind == TokenKind.Eof)
                    break;
                if (tok.Kind != TokenKind.Keyword)
                    throw Abort(IfcStatus.InvalidFormat, "Expected section keyword (HEADER, DATA, END-ISO-10303-21) at line " + line + ".");

                if (string.Equals(tok.Text, "HEADER", StringComparison.OrdinalIgnoreCase)) {
                    Expect(TokenKind.Semicolon, ";");
                    ParseHeaderSection();
                } else if (string.Equals(tok.Text, "DATA", StringComparison.OrdinalIgnoreCase)) {
                    // ISO 10303-21 Edition 3 allows optional DATA('name', ('schema')); parameters.
                    Token next = PeekToken();
                    if (next.Kind == TokenKind.LParen)
                        ParseArgList(depth: 0, keepValues: false);
                    Expect(TokenKind.Semicolon, ";");
                    ParseDataSection();
                    sawData = true;
                } else if (string.Equals(tok.Text, "END-ISO-10303-21", StringComparison.OrdinalIgnoreCase)) {
                    Expect(TokenKind.Semicolon, ";");
                    sawEnd = true;
                    break;
                } else {
                    throw Abort(IfcStatus.InvalidFormat, "Unexpected STEP section keyword '" + tok.Text + "' at line " + line + ".");
                }
            }

            if (!sawEnd)
                throw Abort(IfcStatus.InvalidFormat, "Unexpected end of IFC stream before END-ISO-10303-21;.");
            if (!sawData)
                AddWarning("IFC file contains no DATA section.");
        }

        private void ParseHeaderSection()
        {
            while (true) {
                Token tok = NextToken();
                if (tok.Kind == TokenKind.Eof)
                    throw Abort(IfcStatus.InvalidFormat, "Unclosed HEADER section before end of stream.");
                if (tok.Kind != TokenKind.Keyword)
                    throw Abort(IfcStatus.InvalidFormat, "Expected HEADER keyword or ENDSEC at line " + line + ".");
                if (string.Equals(tok.Text, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                    Expect(TokenKind.Semicolon, ";");
                    return;
                }

                bool isSchema = string.Equals(tok.Text, "FILE_SCHEMA", StringComparison.OrdinalIgnoreCase);
                List<StepValue>? args = ParseArgList(depth: 0, keepValues: isSchema);
                Expect(TokenKind.Semicolon, ";");

                if (isSchema && args != null && args.Count >= 1 && args[0].Kind == StepValueKind.List && args[0].ListValue != null) {
                    var list = args[0].ListValue!;
                    for (int i = 0; i < list.Count; ++i) {
                        if (list[i].TryGetString(out string s))
                            Schemas.Add(s);
                    }
                }
            }
        }

        private void ParseDataSection()
        {
            int entityCount = 0;
            while (true) {
                Token tok = NextToken();
                if (tok.Kind == TokenKind.Eof)
                    throw Abort(IfcStatus.InvalidFormat, "Unclosed DATA section before end of stream.");
                if (tok.Kind == TokenKind.Keyword && string.Equals(tok.Text, "ENDSEC", StringComparison.OrdinalIgnoreCase)) {
                    Expect(TokenKind.Semicolon, ";");
                    return;
                }
                if (tok.Kind != TokenKind.EntityRef)
                    throw Abort(IfcStatus.InvalidFormat, "Expected entity reference (#id) or ENDSEC at line " + line + ".");

                if (++entityCount > options.MaxEntities)
                    throw Abort(IfcStatus.LimitExceeded, "IFC entity count exceeds MaxEntities (" + options.MaxEntities + ").");

                if (!CadInternalMath.TryParseStrictInt(tok.Text, out int id) || id <= 0)
                    throw Abort(IfcStatus.InvalidFormat, "Invalid STEP entity id '#" + tok.Text + "' at line " + line + ".");
                if (!seenIds.Add(id))
                    throw Abort(IfcStatus.InvalidFormat, "Duplicate STEP entity id '#" + id + "' at line " + line + ".");

                Expect(TokenKind.Equals, "=");
                Token rhs = NextToken();
                if (rhs.Kind == TokenKind.LParen) {
                    // Complex entity instance: (TYPE1(...) TYPE2(...));
                    SkipComplexEntity();
                    Expect(TokenKind.Semicolon, ";");
                    AddWarning("Skipped complex STEP entity #" + id + ".");
                    continue;
                }
                if (rhs.Kind != TokenKind.Keyword)
                    throw Abort(IfcStatus.InvalidFormat, "Expected entity type name for #" + id + " at line " + line + ".");

                string typeName = PoolTypeName(rhs.Text.ToUpperInvariant());
                bool keepAlways = RetainedTypes.Contains(typeName);
                bool keepValues = keepAlways || IsLikelyProductType(typeName);
                List<StepValue>? args = ParseArgList(depth: 0, keepValues: keepValues);
                Expect(TokenKind.Semicolon, ";");

                if (args != null && (keepAlways || LooksLikeIfcProduct(args))) {
                    Entities[id] = new StepEntity(id, typeName, args);
                } else if (!IsIgnoredMetadataType(typeName)) {
                    EntityTypeNames[id] = typeName;
                }
            }
        }

        private string PoolTypeName(string upper)
        {
            if (typeNamePool.TryGetValue(upper, out string? pooled))
                return pooled;
            typeNamePool[upper] = upper;
            return upper;
        }

        private static bool IsIgnoredMetadataType(string typeName)
        {
            return typeName.StartsWith("IFCREL", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCPROPERTY", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCQUANTITY", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCSTYLED", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCCOLOUR", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCMATERIAL", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCPRESENTATION", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCSURFACESTYLE", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCCURVESTYLE", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCFILLAREASTYLE", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCPERSON", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCDERIVEDUNIT", StringComparison.Ordinal) ||
                   typeName.StartsWith("IFCMEASURE", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCOWNERHISTORY", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCAPPLICATION", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCORGANIZATION", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCPOSTALADDRESS", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCTELECOMADDRESS", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCSIUNIT", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCCONVERSIONBASEDUNIT", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCDIMENSIONALEXPONENTS", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCUNITASSIGNMENT", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCGEOMETRICREPRESENTATIONCONTEXT", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCGEOMETRICREPRESENTATIONSUBCONTEXT", StringComparison.Ordinal) ||
                   string.Equals(typeName, "IFCNORMALISEDRATIOMEASURE", StringComparison.Ordinal);
        }

        private static bool IsLikelyProductType(string typeName)
        {
            if (typeName.Length < 4 || !typeName.StartsWith("IFC", StringComparison.Ordinal))
                return false;
            return ProductTypes.Contains(typeName);
        }

        private static readonly HashSet<string> ProductTypes = new HashSet<string>(StringComparer.Ordinal) {
            "IFCWALL", "IFCWALLSTANDARDCASE", "IFCSLAB", "IFCSLABSTANDARDCASE", "IFCSLABELEMENTEDCASE",
            "IFCBEAM", "IFCBEAMSTANDARDCASE", "IFCCOLUMN", "IFCCOLUMNSTANDARDCASE",
            "IFCDOOR", "IFCDOORSTANDARDCASE", "IFCWINDOW", "IFCWINDOWSTANDARDCASE",
            "IFCROOF", "IFCSTAIR", "IFCSTAIRFLIGHT", "IFCFOOTING", "IFCPILE",
            "IFCPLATE", "IFCPLATESTANDARDCASE", "IFCMEMBER", "IFCMEMBERSTANDARDCASE",
            "IFCRAILING", "IFCRAMP", "IFCRAMPFLIGHT", "IFCCURTAINWALL", "IFCCOVERING",
            "IFCBUILDINGELEMENTPROXY", "IFCELEMENTASSEMBLY", "IFCFURNISHINGELEMENT", "IFCFURNITURE",
            "IFCFLOWSEGMENT", "IFCFLOWTERMINAL", "IFCFLOWFITTING", "IFCFLOWCONTROLLER",
            "IFCFLOWSTORAGEDEVICE", "IFCFLOWMOVINGDEVICE", "IFCFLOWTREATMENTDEVICE",
            "IFCAIRTERMINAL", "IFCSANITARYTERMINAL", "IFCWASTETERMINAL", "IFCFIRESUPPRESSIONTERMINAL",
            "IFCDISTRIBUTIONCHAMBERELEMENT", "IFCSWITCHINGDEVICE", "IFCLAMP", "IFCOUTLET",
            "IFCPIPEFITTING", "IFCPIPESEGMENT", "IFCDUCTFITTING", "IFCDUCTSEGMENT",
            "IFCCABLECARRIERFITTING", "IFCCABLECARRIERSEGMENT", "IFCCABLEFITTING", "IFCCABLESEGMENT",
            "IFCVALVE", "IFCPUMP", "IFCFAN", "IFCTANK", "IFCDAMPER", "IFCFILTER", "IFCJUNCTIONBOX",
            "IFCELECTRICAPPLIANCE", "IFCELECTRICDISTRIBUTIONBOARD", "IFCELECTRICMOTOR",
            "IFCCOMMUNICATIONSAPPLIANCE", "IFCAUDIOVISUALAPPLIANCE", "IFCMEDICALDEVICE",
            "IFCPROTECTIVEDEVICE", "IFCTRANSFORMER", "IFCHEATEXCHANGER", "IFCBOILER",
            "IFCCHILLER", "IFCCOIL", "IFCCOMPRESSOR", "IFCCONDENSER", "IFCEVAPORATOR",
            "IFCUNITARYEQUIPMENT", "IFCVIBRATIONISOLATOR", "IFCSIGN",
            "IFCSPACE", "IFCSPATIALZONE", "IFCSITE", "IFCBUILDING", "IFCBUILDINGSTOREY", "IFCCIVILELEMENT",
            "IFCPROXY", "IFCGEOGRAPHICELEMENT", "IFCSHADINGDEVICE", "IFCTRANSPORTELEMENT",
            "IFCDISCRETEACCESSORY", "IFCMECHANICALFASTENER", "IFCOPENINGELEMENT", "IFCOPENINGSTANDARDCASE", "IFCFASTENER",
            "IFCCHIMNEY", "IFCREINFORCINGBAR", "IFCREINFORCINGMESH", "IFCREINFORCINGELEMENT", "IFCTENDON", "IFCTENDONANCHOR",
            "IFCPROJECTIONELEMENT", "IFCVIRTUALELEMENT", "IFCANNOTATION", "IFCSURFACEFEATURE",
            "IFCBRIDGE", "IFCBRIDGEPART", "IFCROAD", "IFCROADPART", "IFCRAILWAY",
            "IFCALIGNMENT", "IFCPAVEMENT", "IFCKERB", "IFCCOURSE", "IFCRAIL", "IFCTIE", "IFCSIGNAL",
            "IFCDEEPFOUNDATION", "IFCCAISSONFOUNDATION", "IFCEARTHWORKSCUT", "IFCEARTHWORKSFILL",
            "IFCFACILITY", "IFCFACILITYPART", "IFCSTRUCTURALCURVEMEMBER", "IFCSTRUCTURALSURFACEMEMBER",
            "IFCEQUIPMENTELEMENT", "IFCDISTRIBUTIONELEMENT", "IFCDISTRIBUTIONCONTROLELEMENT",
            "IFCSENSOR", "IFCACTUATOR", "IFCALARM", "IFCSOLARDEVICE", "IFCLIGHTFIXTURE"
        };

        private static bool LooksLikeIfcProduct(List<StepValue> args)
        {
            // IFC4 IfcProduct layout: (GlobalId, OwnerHistory, Name, Description, ObjectType, ObjectPlacement, Representation, ...)
            return args.Count >= 7 &&
                   args[0].Kind == StepValueKind.String &&
                   (args[2].Kind == StepValueKind.String || args[2].Kind == StepValueKind.Null) &&
                   (args[5].Kind == StepValueKind.EntityRef || args[5].Kind == StepValueKind.Null) &&
                   args[6].Kind == StepValueKind.EntityRef;
        }

        private void SkipComplexEntity()
        {
            int depth = 1;
            while (depth > 0) {
                Token t = NextToken();
                if (t.Kind == TokenKind.Eof)
                    throw Abort(IfcStatus.InvalidFormat, "Unclosed complex entity instance before end of stream.");
                if (t.Kind == TokenKind.LParen) {
                    if (++depth > options.MaxNestingDepth)
                        throw Abort(IfcStatus.NestingDepthExceeded, "STEP nesting depth exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");
                } else if (t.Kind == TokenKind.RParen) {
                    --depth;
                }
            }
        }

        private List<StepValue>? ParseArgList(int depth, bool keepValues)
        {
            if (depth > options.MaxNestingDepth)
                throw Abort(IfcStatus.NestingDepthExceeded, "STEP nesting depth exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");

            Expect(TokenKind.LParen, "(");
            List<StepValue>? items = keepValues ? new List<StepValue>() : null;

            Token first = PeekToken();
            if (first.Kind == TokenKind.RParen) {
                NextToken();
                return items;
            }

            long count = 0;
            while (true) {
                cancellationToken.ThrowIfCancellationRequested();
                if (++count > maxListItems)
                    throw Abort(IfcStatus.LimitExceeded, "STEP list element count exceeds configured limit (" + maxListItems + ").");

                StepValue val = ParseValue(depth + 1, keepValues);
                if (items != null) items.Add(val);

                Token sep = NextToken();
                if (sep.Kind == TokenKind.RParen)
                    return items;
                if (sep.Kind != TokenKind.Comma)
                    throw Abort(IfcStatus.InvalidFormat, "Expected ',' or ')' in STEP parameter list at line " + line + ".");
            }
        }

        private StepValue ParseValue(int depth, bool keepValues)
        {
            if (depth > options.MaxNestingDepth)
                throw Abort(IfcStatus.NestingDepthExceeded, "STEP nesting depth exceeds MaxNestingDepth (" + options.MaxNestingDepth + ").");

            Token t = NextToken();
            switch (t.Kind) {
                case TokenKind.Dollar:
                    return StepValue.Null;
                case TokenKind.Asterisk:
                    return StepValue.Derived;
                case TokenKind.EntityRef: {
                    if (!CadInternalMath.TryParseStrictInt(t.Text, out int refId) || refId <= 0)
                        throw Abort(IfcStatus.InvalidFormat, "Invalid STEP entity reference '#" + t.Text + "' at line " + line + ".");
                    return StepValue.EntityRef(refId);
                }
                case TokenKind.String:
                    return keepValues ? StepValue.String(t.Text) : StepValue.Null;
                case TokenKind.Enum:
                    return keepValues ? StepValue.Enum(t.Text) : StepValue.Null;
                case TokenKind.Number:
                    return ParseNumber(t.Text, keepValues);
                case TokenKind.LParen: {
                    PushToken(t);
                    List<StepValue>? list = ParseArgList(depth, keepValues);
                    return keepValues && list != null ? StepValue.List(list) : StepValue.Null;
                }
                case TokenKind.Keyword: {
                    if (IsNonFiniteWord(t.Text, out double special)) {
                        if (options.RejectNonFinite)
                            throw Abort(IfcStatus.NonFiniteValue, "Non-finite STEP value '" + t.Text + "' at line " + line + ".");
                        return keepValues ? StepValue.Real(special) : StepValue.Null;
                    }
                    // Typed parameter value, e.g. IFCLENGTHMEASURE(1.5).
                    List<StepValue>? inner = ParseArgList(depth + 1, keepValues);
                    if (!keepValues || inner == null || inner.Count != 1)
                        return StepValue.Null;
                    return StepValue.Typed(t.Text.ToUpperInvariant(), inner[0]);
                }
                default:
                    throw Abort(IfcStatus.InvalidFormat, "Unexpected STEP token '" + t.Text + "' at line " + line + ".");
            }
        }

        private StepValue ParseNumber(string raw, bool keepValues)
        {
            if (raw.IndexOf('.') < 0 && raw.IndexOf('e') < 0 && raw.IndexOf('E') < 0) {
                if (CadInternalMath.TryParseStrictLong(raw, out long iv))
                    return keepValues ? StepValue.Integer(iv) : StepValue.Null;
            }

            CadNumberParseResult status = CadInternalMath.TryParseStrictDouble(raw, out double dv);
            if (status == CadNumberParseResult.Ok)
                return keepValues ? StepValue.Real(dv) : StepValue.Null;
            if (status == CadNumberParseResult.NonFinite) {
                if (options.RejectNonFinite)
                    throw Abort(IfcStatus.NonFiniteValue, "Non-finite STEP numeric value '" + raw + "' at line " + line + ".");
                AddWarning("Accepted non-finite STEP numeric value '" + raw + "' at line " + line + ".");
                return keepValues ? StepValue.Real(dv) : StepValue.Null;
            }
            throw Abort(IfcStatus.InvalidFormat, "Invalid STEP numeric value '" + raw + "' at line " + line + ".");
        }

        private static bool IsNonFiniteWord(string word, out double value)
        {
            bool neg = false;
            string body = word;
            if (word.Length > 0 && (word[0] == '+' || word[0] == '-')) {
                neg = word[0] == '-';
                body = word.Substring(1);
            }
            if (string.Equals(body, "NAN", StringComparison.OrdinalIgnoreCase)) { value = double.NaN; return true; }
            if (string.Equals(body, "INF", StringComparison.OrdinalIgnoreCase) ||
                string.Equals(body, "INFINITY", StringComparison.OrdinalIgnoreCase)) {
                value = neg ? double.NegativeInfinity : double.PositiveInfinity;
                return true;
            }
            value = 0.0;
            return false;
        }

        private void Expect(TokenKind kind, string description)
        {
            Token t = NextToken();
            if (t.Kind != kind)
                throw Abort(IfcStatus.InvalidFormat, "Expected '" + description + "' at line " + line + " (got '" + t.Text + "').");
        }

        private Token PeekToken()
        {
            if (!hasPeekToken) {
                peekToken = NextToken();
                hasPeekToken = true;
            }
            return peekToken;
        }

        private void PushToken(Token t)
        {
            peekToken = t;
            hasPeekToken = true;
        }

        private Token NextToken()
        {
            if (hasPeekToken) {
                hasPeekToken = false;
                return peekToken;
            }

            if ((++tokenCounter & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();

            while (true) {
                int ch = ReadChar();
                if (ch < 0)
                    return new Token(TokenKind.Eof, string.Empty);

                if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n')
                    continue;

                if (ch == '/') {
                    int next = PeekChar();
                    if (next == '*') {
                        ReadChar();
                        SkipBlockComment();
                        continue;
                    }
                    throw Abort(IfcStatus.InvalidFormat, "Unexpected character '/' at line " + line + ".");
                }

                switch (ch) {
                    case '(': return new Token(TokenKind.LParen, "(");
                    case ')': return new Token(TokenKind.RParen, ")");
                    case ',': return new Token(TokenKind.Comma, ",");
                    case ';': return new Token(TokenKind.Semicolon, ";");
                    case '=': return new Token(TokenKind.Equals, "=");
                    case '$': return new Token(TokenKind.Dollar, "$");
                    case '*': return new Token(TokenKind.Asterisk, "*");
                    case '#': return ReadEntityRef();
                    case '\'': return ReadString();
                    case '.': return ReadDotEnumOrNumber();
                }

                if (ch == '+' || ch == '-') {
                    int next = PeekChar();
                    if ((next >= 'A' && next <= 'Z') || (next >= 'a' && next <= 'z') || next == '_')
                        return ReadKeyword((char)ch);
                    return ReadNumber((char)ch);
                }

                if (ch >= '0' && ch <= '9')
                    return ReadNumber((char)ch);

                if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || ch == '_')
                    return ReadKeyword((char)ch);

                throw Abort(IfcStatus.InvalidFormat, "Unexpected character '" + (char)ch + "' in STEP input at line " + line + ".");
            }
        }

        private void SkipBlockComment()
        {
            int startLine = line;
            while (true) {
                if ((++tokenCounter & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                int ch = ReadChar();
                if (ch < 0)
                    throw Abort(IfcStatus.InvalidFormat, "Unterminated /* comment starting at line " + startLine + ".");
                if (ch == '*') {
                    int next = PeekChar();
                    if (next == '/') {
                        ReadChar();
                        return;
                    }
                }
            }
        }

        private Token ReadEntityRef()
        {
            var sb = new StringBuilder();
            while (true) {
                int next = PeekChar();
                if (next >= '0' && next <= '9') {
                    sb.Append((char)ReadChar());
                    if (sb.Length > 18)
                        throw Abort(IfcStatus.InvalidFormat, "STEP entity reference id too long at line " + line + ".");
                } else {
                    break;
                }
            }
            if (sb.Length == 0)
                throw Abort(IfcStatus.InvalidFormat, "Empty entity reference '#' at line " + line + ".");
            return new Token(TokenKind.EntityRef, sb.ToString());
        }

        private Token ReadString()
        {
            int startLine = line;
            var sb = new StringBuilder();
            long maxLen = Math.Max(1024L, options.MaxFileBytes);
            while (true) {
                if ((++tokenCounter & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                int ch = ReadChar();
                if (ch < 0)
                    throw Abort(IfcStatus.InvalidFormat, "Unterminated string literal starting at line " + startLine + ".");
                if (ch == '\'') {
                    if (PeekChar() == '\'') {
                        ReadChar();
                        sb.Append('\'');
                    } else {
                        return new Token(TokenKind.String, sb.ToString());
                    }
                } else {
                    sb.Append((char)ch);
                }
                if (sb.Length > maxLen)
                    throw Abort(IfcStatus.LimitExceeded, "STEP string literal exceeds MaxFileBytes.");
            }
        }

        private Token ReadDotEnumOrNumber()
        {
            int next = PeekChar();
            if (next >= '0' && next <= '9')
                return ReadNumber('.');

            var sb = new StringBuilder();
            int startLine = line;
            while (true) {
                int ch = ReadChar();
                if (ch < 0)
                    throw Abort(IfcStatus.InvalidFormat, "Unterminated STEP enumeration token starting at line " + startLine + ".");
                if (ch == '.')
                    break;
                if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_') {
                    sb.Append((char)ch);
                    if (sb.Length > 256)
                        throw Abort(IfcStatus.InvalidFormat, "STEP enumeration token too long at line " + startLine + ".");
                } else {
                    throw Abort(IfcStatus.InvalidFormat, "Invalid character in STEP enumeration token at line " + line + ".");
                }
            }
            if (sb.Length == 0)
                throw Abort(IfcStatus.InvalidFormat, "Empty STEP enumeration token '..' at line " + startLine + ".");
            return new Token(TokenKind.Enum, sb.ToString());
        }

        private Token ReadNumber(char first)
        {
            var sb = new StringBuilder();
            sb.Append(first);
            while (true) {
                int next = PeekChar();
                if ((next >= '0' && next <= '9') || next == '.' || next == 'e' || next == 'E' ||
                    ((next == '+' || next == '-') && (sb[sb.Length - 1] == 'e' || sb[sb.Length - 1] == 'E'))) {
                    sb.Append((char)ReadChar());
                    if (sb.Length > 1024)
                        throw Abort(IfcStatus.InvalidFormat, "STEP numeric literal too long at line " + line + ".");
                } else {
                    break;
                }
            }
            return new Token(TokenKind.Number, sb.ToString());
        }

        private Token ReadKeyword(char first)
        {
            var sb = new StringBuilder();
            sb.Append(first);
            while (true) {
                int next = PeekChar();
                if ((next >= 'A' && next <= 'Z') || (next >= 'a' && next <= 'z') || (next >= '0' && next <= '9') || next == '_' || next == '-') {
                    sb.Append((char)ReadChar());
                    if (sb.Length > 256)
                        throw Abort(IfcStatus.InvalidFormat, "STEP keyword too long at line " + line + ".");
                } else {
                    break;
                }
            }
            return new Token(TokenKind.Keyword, sb.ToString());
        }

        private int PeekChar()
        {
            if (!hasPeekChar) {
                peekChar = reader.Read();
                hasPeekChar = true;
            }
            return peekChar;
        }

        private int ReadChar()
        {
            int ch;
            if (hasPeekChar) {
                hasPeekChar = false;
                ch = peekChar;
            } else {
                ch = reader.Read();
            }
            if (ch == '\n') ++line;
            return ch;
        }

        private void AddWarning(string message)
        {
            if (warnings.Count < options.MaxWarnings)
                warnings.Add(message);
        }

        private static StepAbortException Abort(IfcStatus status, string message) => new StepAbortException(status, message);
    }
}

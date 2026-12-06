using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.Diagnostics;
using Microsoft.CodeAnalysis.Operations;

namespace G3ExactCodeAnalyzers
{
    /// <summary>
    /// G3E0005: a hashed collection with a 64-bit integer key needs a comparer. The default hash of a long is lo ^ hi, so a pair
    /// key (u &lt;&lt; 32) | v hashes to u ^ v: ids that lie close to each other, as neighbours in a mesh do, fall into a few buckets and
    /// every lookup walks one long chain (the 2D mesher spent 20 of 22 s there; the audit #431 fixed the known cases, and new code
    /// kept reintroducing them, #2178). Reports every creation of a Dictionary, HashSet or ConcurrentDictionary whose key type is
    /// long or ulong and that is given no IEqualityComparer (also the constructors with a capacity or a source collection only,
    /// and collection initializers, and a comparer that is the null literal). The fix is the shared comparer
    /// (g3.EdgeKeyComparer.Instance, or g3.PairKeys.Comparer for the 2D mesher). Where the keys are not pair keys (a counter, a
    /// value that is hashed already, a handful of entries), the member or type is marked [LongKeyDefaultHash("reason")] (core/
    /// LongKeyDefaultHashAttribute.cs); the reason is required. LINQ's ToHashSet and ToDictionary, GroupBy and Distinct on long keys
    /// are not covered.
    /// </summary>
    [DiagnosticAnalyzer(LanguageNames.CSharp)]
    public sealed class LongKeyHashAnalyzer : DiagnosticAnalyzer
    {
        public const string DiagnosticId = "G3E0005";
        public const string AttributeName = "g3.LongKeyDefaultHashAttribute";

        static readonly DiagnosticDescriptor Rule = new DiagnosticDescriptor(
            DiagnosticId,
            "A hashed collection of long keys needs a comparer",
            "'{0}' hashes its 64-bit keys by the default hash (lo ^ hi): pair keys (u << 32 | v) of close ids fall into a few buckets. Pass g3.EdgeKeyComparer.Instance (or g3.PairKeys.Comparer), or mark the member [LongKeyDefaultHash(\"reason\")] where the keys are not pair keys",
            "Performance",
            DiagnosticSeverity.Warning,
            isEnabledByDefault: true);

        static readonly DiagnosticDescriptor ReasonRule = new DiagnosticDescriptor(
            DiagnosticId,
            "[LongKeyDefaultHash] needs a reason",
            "[LongKeyDefaultHash] on '{0}' needs a reason (a non-empty string): why the default hash of its long keys is fine",
            "Performance",
            DiagnosticSeverity.Warning,
            isEnabledByDefault: true);

        public override ImmutableArray<DiagnosticDescriptor> SupportedDiagnostics => ImmutableArray.Create(Rule, ReasonRule);

        /// <summary> the hashed collections (namespace and name, with the position of the key type argument: always the first) </summary>
        public static readonly ImmutableHashSet<string> Collections = ImmutableHashSet.Create(
            "System.Collections.Generic.Dictionary", "System.Collections.Generic.HashSet", "System.Collections.Concurrent.ConcurrentDictionary");

        public override void Initialize(AnalysisContext context)
        {
            context.ConfigureGeneratedCodeAnalysis(GeneratedCodeAnalysisFlags.None);
            context.EnableConcurrentExecution();
            context.RegisterOperationAction(AnalyzeCreation, OperationKind.ObjectCreation);
            context.RegisterSymbolAction(AnalyzeAttributes, SymbolKind.Method, SymbolKind.Property, SymbolKind.Field, SymbolKind.NamedType);
        }

        /// <summary> the key type of a hashed collection type (Dictionary, HashSet, ConcurrentDictionary), or null </summary>
        public static ITypeSymbol KeyTypeOf(ITypeSymbol t)
        {
            if (!(t is INamedTypeSymbol n) || n.TypeArguments.Length == 0 || n.ContainingNamespace == null)
                return null;
            INamedTypeSymbol def = n.OriginalDefinition;
            string name = def.ContainingNamespace.ToDisplayString() + "." + def.Name;
            return Collections.Contains(name) ? n.TypeArguments[0] : null;
        }

        public static bool IsLongKey(ITypeSymbol key)
        {
            return key != null && (key.SpecialType == SpecialType.System_Int64 || key.SpecialType == SpecialType.System_UInt64);
        }

        static bool IsComparer(ITypeSymbol t)
        {
            return t is INamedTypeSymbol n && n.OriginalDefinition.ToDisplayString() == "System.Collections.Generic.IEqualityComparer<T>";
        }

        static void AnalyzeCreation(OperationAnalysisContext ctx)
        {
            var op = (IObjectCreationOperation)ctx.Operation;
            ITypeSymbol key = KeyTypeOf(op.Type);
            if (!IsLongKey(key))
                return;
            foreach (IArgumentOperation a in op.Arguments) {
                if (a.Parameter == null || !IsComparer(a.Parameter.Type))
                    continue;
                // (a comparer that is the null literal is the default comparer)
                IOperation v = a.Value;
                while (v is IConversionOperation c)
                    v = c.Operand;
                if (v.ConstantValue.HasValue && v.ConstantValue.Value == null)
                    continue;
                if (v is IDefaultValueOperation)
                    continue;
                return;     // a comparer is given
            }
            for (ISymbol s = ctx.ContainingSymbol; s != null; s = s.ContainingSymbol)
                if (HasAttribute(s))
                    return;
            ctx.ReportDiagnostic(Diagnostic.Create(Rule, op.Syntax.GetLocation(), op.Type.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat)));
        }

        static bool HasAttribute(ISymbol s)
        {
            return s.GetAttributes().Any(a => a.AttributeClass?.ToDisplayString() == AttributeName);
        }

        static void AnalyzeAttributes(SymbolAnalysisContext ctx)
        {
            foreach (AttributeData a in ctx.Symbol.GetAttributes()) {
                if (a.AttributeClass?.ToDisplayString() != AttributeName)
                    continue;
                bool ok = a.ConstructorArguments.Length == 1 && a.ConstructorArguments[0].Value is string r && !string.IsNullOrWhiteSpace(r);
                if (!ok && a.ApplicationSyntaxReference != null)
                    ctx.ReportDiagnostic(Diagnostic.Create(ReasonRule, a.ApplicationSyntaxReference.GetSyntax().GetLocation(), ctx.Symbol.Name));
            }
        }
    }
}

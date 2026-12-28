using System;

namespace g3
{
    /// <summary>
    /// Marks a member or type whose Dictionary / HashSet / ConcurrentDictionary of long (or ulong) keys uses the default hash on purpose
    /// (analyzer G3E0005, tools/analyzers/G3ExactCodeAnalyzers/LongKeyHashAnalyzer.cs): the default hash of a long is lo ^ hi, which puts
    /// pair keys (u &lt;&lt; 32 | v) of close ids into a few buckets. The reason says why that is fine here: the keys are not pair keys (a
    /// counter, a hash that is already mixed, an id that is a single value), or the collection stays small. Where the keys are pair keys,
    /// pass g3.EdgeKeyComparer.Instance or g3.PairKeys.Comparer instead. The attribute covers every creation in the member or type.
    /// </summary>
    [AttributeUsage(AttributeTargets.Method | AttributeTargets.Constructor | AttributeTargets.Property | AttributeTargets.Field | AttributeTargets.Class | AttributeTargets.Struct, AllowMultiple = false, Inherited = false)]
    internal sealed class LongKeyDefaultHashAttribute : Attribute
    {
        public string Reason { get; }
        public LongKeyDefaultHashAttribute(string reason) { Reason = reason; }
    }
}

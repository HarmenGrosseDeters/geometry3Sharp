// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Globalization;

namespace g3
{
    /// <summary>
    /// Immutable progress snapshot reported by long-running geometry operations.
    /// </summary>
    public readonly struct OperationProgress : IEquatable<OperationProgress>
    {
        /// <summary>
        /// Normalized completion fraction in <c>[0, 1]</c>, or <see cref="double.NaN"/> when indeterminate.
        /// </summary>
        public double Fraction { get; }

        /// <summary>
        /// Optional human-readable description of the current stage.
        /// </summary>
        public string? Stage { get; }

        /// <summary>
        /// Non-negative number of work units completed so far (negative inputs are clamped to <c>0</c>).
        /// </summary>
        public int CompletedUnits { get; }

        /// <summary>
        /// Non-negative total number of work units expected, or <c>0</c> when unit counts are not tracked,
        /// indeterminate, or a negative value was supplied.
        /// </summary>
        public int TotalUnits { get; }

        /// <summary>
        /// True when <see cref="Fraction"/> is <see cref="double.NaN"/> (completion fraction is unknown).
        /// </summary>
        public bool IsIndeterminate => double.IsNaN(Fraction);

        /// <summary>
        /// Initializes a new <see cref="OperationProgress"/> snapshot.
        /// Finite <paramref name="fraction"/> values are clamped to <c>[0, 1]</c>; non-finite values become <see cref="double.NaN"/>.
        /// Negative <paramref name="completedUnits"/> or <paramref name="totalUnits"/> values are clamped to <c>0</c>.
        /// </summary>
        /// <param name="fraction">Completion fraction in <c>[0, 1]</c>, or non-finite for indeterminate progress.</param>
        /// <param name="stage">Optional stage label.</param>
        /// <param name="completedUnits">Optional completed unit count (clamped to <c>&gt;= 0</c>).</param>
        /// <param name="totalUnits">Optional total unit count (clamped to <c>&gt;= 0</c>).</param>
        public OperationProgress(double fraction, string? stage = null, int completedUnits = 0, int totalUnits = 0)
        {
            Fraction = NormalizeFraction(fraction);
            Stage = stage;
            CompletedUnits = Math.Max(0, completedUnits);
            TotalUnits = Math.Max(0, totalUnits);
        }

        /// <summary>
        /// Creates an indeterminate <see cref="OperationProgress"/> snapshot with <see cref="Fraction"/> set to <see cref="double.NaN"/>.
        /// </summary>
        /// <param name="stage">Optional stage label.</param>
        public static OperationProgress Indeterminate(string? stage = null)
        {
            return new OperationProgress(double.NaN, stage);
        }

        /// <summary>
        /// Creates an <see cref="OperationProgress"/> snapshot from completed and total unit counts.
        /// When <paramref name="total"/> is less than or equal to zero, returns an indeterminate snapshot with
        /// <see cref="TotalUnits"/> normalized to <c>0</c> (and negative <paramref name="completed"/> clamped to <c>0</c>).
        /// Otherwise clamps the resulting fraction to <c>[0, 1]</c> and clamps negative <paramref name="completed"/> to <c>0</c>.
        /// </summary>
        /// <param name="completed">Completed unit count (clamped to <c>&gt;= 0</c>).</param>
        /// <param name="total">Total unit count (values <c>&lt;= 0</c> yield indeterminate progress with <see cref="TotalUnits"/> = <c>0</c>).</param>
        /// <param name="stage">Optional stage label.</param>
        public static OperationProgress FromUnits(int completed, int total, string? stage = null)
        {
            int clampedCompleted = Math.Max(0, completed);
            if (total <= 0)
                return new OperationProgress(double.NaN, stage, clampedCompleted, 0);
            return new OperationProgress((double)completed / total, stage, clampedCompleted, total);
        }

        private static double NormalizeFraction(double fraction)
        {
            if (double.IsNaN(fraction) || double.IsInfinity(fraction))
                return double.NaN;
            if (fraction <= 0.0)
                return 0.0;
            if (fraction >= 1.0)
                return 1.0;
            return fraction;
        }

        /// <summary>
        /// Returns true when <paramref name="other"/> has the same <see cref="Fraction"/> (treating NaN as equal to NaN),
        /// ordinal <see cref="Stage"/>, <see cref="CompletedUnits"/>, and <see cref="TotalUnits"/>.
        /// </summary>
        public bool Equals(OperationProgress other)
        {
            return Fraction.Equals(other.Fraction)
                && string.Equals(Stage, other.Stage, StringComparison.Ordinal)
                && CompletedUnits == other.CompletedUnits
                && TotalUnits == other.TotalUnits;
        }

        /// <inheritdoc/>
        public override bool Equals(object? obj)
        {
            return obj is OperationProgress other && Equals(other);
        }

        /// <inheritdoc/>
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = 17;
                hash = (hash * 31) + Fraction.GetHashCode();
                hash = (hash * 31) + (Stage != null ? StringComparer.Ordinal.GetHashCode(Stage) : 0);
                hash = (hash * 31) + CompletedUnits;
                hash = (hash * 31) + TotalUnits;
                return hash;
            }
        }

        /// <summary>
        /// Compares two <see cref="OperationProgress"/> values for equality.
        /// </summary>
        public static bool operator ==(OperationProgress left, OperationProgress right) => left.Equals(right);

        /// <summary>
        /// Compares two <see cref="OperationProgress"/> values for inequality.
        /// </summary>
        public static bool operator !=(OperationProgress left, OperationProgress right) => !left.Equals(right);

        /// <summary>
        /// Formats the progress snapshot using <see cref="CultureInfo.InvariantCulture"/>.
        /// </summary>
        public override string ToString()
        {
            if (IsIndeterminate)
            {
                return string.IsNullOrEmpty(Stage)
                    ? "indeterminate"
                    : string.Format(CultureInfo.InvariantCulture, "{0}: indeterminate", Stage);
            }

            string pct = string.Format(CultureInfo.InvariantCulture, "{0:0.0}%", Fraction * 100.0);
            if (TotalUnits > 0)
            {
                string units = string.Format(CultureInfo.InvariantCulture, "{0} ({1}/{2})", pct, CompletedUnits, TotalUnits);
                return string.IsNullOrEmpty(Stage)
                    ? units
                    : string.Format(CultureInfo.InvariantCulture, "{0}: {1}", Stage, units);
            }

            return string.IsNullOrEmpty(Stage)
                ? pct
                : string.Format(CultureInfo.InvariantCulture, "{0}: {1}", Stage, pct);
        }
    }
}

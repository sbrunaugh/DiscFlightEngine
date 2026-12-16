using System;
using System.Numerics;

namespace DiscFlightEngine.Internal
{
    internal static class Validation
    {
        public static void RequireFinite(float value, string paramName)
        {
            if (float.IsNaN(value) || float.IsInfinity(value))
            {
                throw new ArgumentOutOfRangeException(paramName, value, "Value must be finite.");
            }
        }

        public static void RequireFinite(Vector3 value, string paramName)
        {
            if (float.IsNaN(value.X) || float.IsInfinity(value.X) ||
                float.IsNaN(value.Y) || float.IsInfinity(value.Y) ||
                float.IsNaN(value.Z) || float.IsInfinity(value.Z))
            {
                throw new ArgumentOutOfRangeException(paramName, value, "Vector components must be finite.");
            }
        }

        public static void RequireRange(float value, float minInclusive, float maxInclusive, string paramName)
        {
            RequireFinite(value, paramName);
            if (value < minInclusive || value > maxInclusive)
            {
                throw new ArgumentOutOfRangeException(
                    paramName,
                    value,
                    $"Value must be between {minInclusive} and {maxInclusive}.");
            }
        }

        public static void RequirePositiveUpTo(float value, float maxInclusive, string paramName)
        {
            RequireFinite(value, paramName);
            if (value <= 0f || value > maxInclusive)
            {
                throw new ArgumentOutOfRangeException(
                    paramName,
                    value,
                    $"Value must be greater than 0 and at most {maxInclusive}.");
            }
        }
    }
}

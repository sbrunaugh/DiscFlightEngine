using System;
using DiscFlightEngine.Internal;

namespace DiscFlightEngine
{
    /// <summary>
    /// Physical and traditional flight-number properties of a disc.
    /// The engine translates these into internal aerodynamic and inertial parameters.
    /// </summary>
    public readonly struct DiscProperties
    {
        /// <summary>Mass of the disc in kilograms (typical range: 0.150 to 0.180 kg).</summary>
        public float MassKg { get; }

        /// <summary>Outer diameter of the disc in meters (typical range: 0.210 to 0.217 m).</summary>
        public float DiameterM { get; }

        /// <summary>Traditional speed rating (1 to 14).</summary>
        public float Speed { get; }

        /// <summary>Traditional glide rating (1 to 7).</summary>
        public float Glide { get; }

        /// <summary>Traditional high-speed turn rating (-5 to +1).</summary>
        public float Turn { get; }

        /// <summary>Traditional low-speed fade rating (0 to 5).</summary>
        public float Fade { get; }

        public DiscProperties(
            float speed,
            float glide,
            float turn,
            float fade,
            float massKg = 0.175f,
            float diameterM = 0.212f)
        {
            Validation.RequireRange(speed, 1f, 15f, nameof(speed));
            Validation.RequireRange(glide, 1f, 7f, nameof(glide));
            Validation.RequireRange(turn, -5f, 1f, nameof(turn));
            Validation.RequireRange(fade, 0f, 5f, nameof(fade));
            Validation.RequirePositiveUpTo(massKg, 1f, nameof(massKg));
            Validation.RequirePositiveUpTo(diameterM, 1f, nameof(diameterM));

            Speed = speed;
            Glide = glide;
            Turn = turn;
            Fade = fade;
            MassKg = massKg;
            DiameterM = diameterM;
        }
    }
}

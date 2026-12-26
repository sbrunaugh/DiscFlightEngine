using System;

namespace DiscFlightEngine.Internal
{
    /// <summary>
    /// Internal physical and aerodynamic parameters derived from <see cref="DiscProperties"/>.
    /// </summary>
    internal readonly struct AerodynamicProfile
    {
        public float MassKg { get; }
        public float AreaM2 { get; }
        public float DiameterM { get; }
        public float MomentOfInertiaSpin { get; }
        public float MomentOfInertiaTransverse { get; }

        public float LiftCoeffZero { get; }
        public float LiftCoeffAlpha { get; }
        public float DragCoeffZero { get; }
        public float InducedDragFactor { get; }
        public float FormDragCoeff { get; }

        public float TurnStrength { get; }
        public float FadeStrength { get; }
        public float ReferenceSpeedMps { get; }

        public float SpinDecayCoeff { get; }
        public float AngularDampingCoeff { get; }

        private AerodynamicProfile(
            float massKg,
            float diameterM,
            float momentOfInertiaSpin,
            float momentOfInertiaTransverse,
            float liftCoeffZero,
            float liftCoeffAlpha,
            float dragCoeffZero,
            float inducedDragFactor,
            float formDragCoeff,
            float turnStrength,
            float fadeStrength,
            float referenceSpeedMps,
            float spinDecayCoeff,
            float angularDampingCoeff)
        {
            MassKg = massKg;
            DiameterM = diameterM;
            AreaM2 = MathF.PI * (diameterM * 0.5f) * (diameterM * 0.5f);
            MomentOfInertiaSpin = momentOfInertiaSpin;
            MomentOfInertiaTransverse = momentOfInertiaTransverse;
            LiftCoeffZero = liftCoeffZero;
            LiftCoeffAlpha = liftCoeffAlpha;
            DragCoeffZero = dragCoeffZero;
            InducedDragFactor = inducedDragFactor;
            FormDragCoeff = formDragCoeff;
            TurnStrength = turnStrength;
            FadeStrength = fadeStrength;
            ReferenceSpeedMps = referenceSpeedMps;
            SpinDecayCoeff = spinDecayCoeff;
            AngularDampingCoeff = angularDampingCoeff;
        }

        public static AerodynamicProfile FromDiscProperties(DiscProperties disc)
        {
            float speedNorm = Clamp((disc.Speed - 1f) / 13f, 0f, 1.2f);
            float glideNorm = Clamp((disc.Glide - 1f) / 6f, 0f, 1.2f);

            float radius = disc.DiameterM * 0.5f;
            // Higher-speed discs concentrate more mass in the rim, raising spin MoI factor (0.50 -> 0.72).
            float rimFactor = 0.50f + 0.22f * speedNorm;
            float moiSpin = disc.MassKg * radius * radius * rimFactor;
            float moiTransverse = moiSpin * 0.52f;

            // Faster, sharper-rimmed discs have lower zero-alpha profile drag (0.080 putter -> 0.036 14-speed).
            float dragZero = 0.080f - 0.044f * speedNorm;
            // Low-aspect-ratio circular wing induced drag factor k_i = 1 / (pi * e * AR).
            float inducedDragFactor = 0.45f - 0.07f * glideNorm - 0.03f * speedNorm;
            // High-alpha flow-separation / bluff-body form drag.
            float formDragCoeff = 1.45f;

            // Restrained zero-alpha lift and realistic golf-disc lift slope (~1.40..1.95 / rad).
            float liftZero = 0.068f + 0.072f * glideNorm - 0.014f * speedNorm;
            float liftAlpha = 1.40f + 0.55f * glideNorm;

            // Expected cruising speed scales with Speed rating (13 m/s for 1-speed -> 28 m/s for 14-speed).
            float referenceSpeedMps = 13f + 15f * speedNorm;

            // Turn: negative Turn rating (-5..+1) -> positive turn tendency at high speed.
            // Wider-rimmed, higher-speed discs carry a larger aerodynamic moment arm,
            // compensating for their higher spin inertia and making high-speed turn touchier.
            float speedTurnScale = 1.0f + 0.35f * speedNorm;
            float turnStrength = -disc.Turn * 0.0072f * speedTurnScale;

            // Fade: 0..5 -> nose-down / banking moment as speed drops or angle of attack climbs.
            float fadeStrength = MathF.Max(0f, disc.Fade) * 0.018f;

            return new AerodynamicProfile(
                massKg: disc.MassKg,
                diameterM: disc.DiameterM,
                momentOfInertiaSpin: moiSpin,
                momentOfInertiaTransverse: moiTransverse,
                liftCoeffZero: liftZero,
                liftCoeffAlpha: liftAlpha,
                dragCoeffZero: dragZero,
                inducedDragFactor: inducedDragFactor,
                formDragCoeff: formDragCoeff,
                turnStrength: turnStrength,
                fadeStrength: fadeStrength,
                referenceSpeedMps: referenceSpeedMps,
                spinDecayCoeff: 0.0030f,
                angularDampingCoeff: 0.0035f);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }
    }
}

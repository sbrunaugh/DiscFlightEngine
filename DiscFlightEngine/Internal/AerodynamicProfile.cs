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
        public float DragCoeffInduced { get; }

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
            float dragCoeffInduced,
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
            DragCoeffInduced = dragCoeffInduced;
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

            // Faster discs have lower profile drag and slightly flatter lift offset.
            float dragZero = 0.058f - 0.022f * speedNorm;
            float dragInduced = 0.55f - 0.15f * speedNorm;
            float liftZero = 0.13f + 0.10f * glideNorm;
            float liftAlpha = 2.2f + 1.0f * glideNorm;

            // Expected cruising speed scales with Speed rating (~13 m/s for putter, ~28 m/s for 14-speed).
            float referenceSpeedMps = 12f + 16f * speedNorm;

            // Turn: negative Turn rating (-5..+1) -> positive turn tendency when negative.
            // Positive Turn (+1) resists turning over.
            float turnStrength = -disc.Turn * 0.014f;

            // Fade: 0..5 -> stronger nose-down / left-banking moment at low speed.
            float fadeStrength = MathF.Max(0f, disc.Fade) * 0.018f;

            return new AerodynamicProfile(
                massKg: disc.MassKg,
                diameterM: disc.DiameterM,
                momentOfInertiaSpin: moiSpin,
                momentOfInertiaTransverse: moiTransverse,
                liftCoeffZero: liftZero,
                liftCoeffAlpha: liftAlpha,
                dragCoeffZero: dragZero,
                dragCoeffInduced: dragInduced,
                turnStrength: turnStrength,
                fadeStrength: fadeStrength,
                referenceSpeedMps: referenceSpeedMps,
                spinDecayCoeff: 0.0020f,
                angularDampingCoeff: 0.003f);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }
    }
}

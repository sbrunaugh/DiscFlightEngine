using System;
using System.Collections.Generic;
using System.Numerics;
using DiscFlightEngine.Internal;

namespace DiscFlightEngine
{
    /// <summary>
    /// Deterministic, stateless ODE flight simulator for a flying disc.
    /// Coordinate convention: Y-up, +Z forward, +X right.
    /// </summary>
    public static class FlightSimulator
    {
        private const float GravityMps2 = 9.81f;
        private const float AirDensityKgPerM3 = 1.225f;

        private readonly struct StateDerivative
        {
            public Vector3 PositionDot { get; }
            public Vector3 VelocityDot { get; }
            public Quaternion OrientationDot { get; }
            public Vector3 AngularVelocityDot { get; }
            public float SpinRateDot { get; }

            public StateDerivative(
                Vector3 positionDot,
                Vector3 velocityDot,
                Quaternion orientationDot,
                Vector3 angularVelocityDot,
                float spinRateDot)
            {
                PositionDot = positionDot;
                VelocityDot = velocityDot;
                OrientationDot = orientationDot;
                AngularVelocityDot = angularVelocityDot;
                SpinRateDot = spinRateDot;
            }
        }

        /// <summary>
        /// Simulates a full flight line from <see cref="ThrowParameters"/> until
        /// <see cref="DiscState.Position"/>.Y drops to or below <paramref name="minHeightY"/>,
        /// or <paramref name="maxDurationSec"/> is reached.
        /// </summary>
        public static IReadOnlyList<FlightPoint> CalculateLaunch(
            ThrowParameters throwParams,
            DiscProperties disc,
            float stepIntervalSec = 1f / 120f,
            float maxDurationSec = 15f,
            float minHeightY = 0f,
            Vector3 windVelocity = default)
        {
            DiscState initialState = DiscState.FromThrow(throwParams);
            return SimulateFrom(initialState, disc, stepIntervalSec, maxDurationSec, minHeightY, windVelocity);
        }

        /// <summary>
        /// Simulates a deterministic flight line against a terrain <paramref name="groundSurface"/>,
        /// optionally continuing through ground skips/bounces, rolling, and sliding until settled.
        /// </summary>
        public static IReadOnlyList<FlightPoint> CalculateLaunch(
            ThrowParameters throwParams,
            DiscProperties disc,
            IGroundSurface groundSurface,
            bool includeGroundPlay = true,
            float stepIntervalSec = 1f / 120f,
            float maxDurationSec = 25f,
            Vector3 windVelocity = default)
        {
            if (groundSurface is null)
            {
                throw new ArgumentNullException(nameof(groundSurface));
            }

            Validation.RequirePositiveUpTo(stepIntervalSec, 0.1f, nameof(stepIntervalSec));
            Validation.RequirePositiveUpTo(maxDurationSec, 120f, nameof(maxDurationSec));
            Validation.RequireFinite(windVelocity, nameof(windVelocity));

            var profile = AerodynamicProfile.FromDiscProperties(disc);
            var groundProfile = new GroundPlaySimulator.GroundProfile(disc);

            int maxSteps = (int)MathF.Ceiling(maxDurationSec / stepIntervalSec);
            var points = new List<FlightPoint>(Math.Min(maxSteps + 1, 2048));

            DiscState current = DiscState.FromThrow(throwParams);
            float elapsed = 0f;
            points.Add(new FlightPoint(elapsed, current, FlightPhase.Airborne));

            int bounceCount = 0;

            for (int i = 0; i < maxSteps; i++)
            {
                DiscState prev = current;
                float prevElapsed = elapsed;
                GroundSample prevGround = groundSurface.Sample(prev.Position.X, prev.Position.Z);
                Vector3 prevUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, prev.Orientation));
                float prevFloorY = prevGround.HeightY + GroundPlaySimulator.ComputeGroundClearance(
                    prevUp,
                    prevGround.Normal,
                    groundProfile.RadiusM);

                current = StepInternal(prev, profile, stepIntervalSec, windVelocity);
                elapsed += stepIntervalSec;

                GroundSample curGround = groundSurface.Sample(current.Position.X, current.Position.Z);
                Vector3 curUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, current.Orientation));
                float curFloorY = curGround.HeightY + GroundPlaySimulator.ComputeGroundClearance(
                    curUp,
                    curGround.Normal,
                    groundProfile.RadiusM);

                if (current.Position.Y <= curFloorY && elapsed > 0f)
                {
                    float abovePrev = prev.Position.Y - prevFloorY;
                    float belowCurr = curFloorY - current.Position.Y;
                    float crossT = Clamp(abovePrev / MathF.Max(1e-5f, abovePrev + belowCurr), 0f, 1f);

                    Vector3 hitPos = Vector3.Lerp(prev.Position, current.Position, crossT);
                    GroundSample hitGround = groundSurface.Sample(hitPos.X, hitPos.Z);
                    Quaternion hitOri = Quaternion.Normalize(Quaternion.Slerp(prev.Orientation, current.Orientation, crossT));
                    Vector3 hitUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, hitOri));
                    hitPos.Y = hitGround.HeightY + GroundPlaySimulator.ComputeGroundClearance(
                        hitUp,
                        hitGround.Normal,
                        groundProfile.RadiusM);

                    Vector3 hitVel = Vector3.Lerp(prev.Velocity, current.Velocity, crossT);
                    Vector3 hitAngVel = Vector3.Lerp(prev.AngularVelocity, current.AngularVelocity, crossT);
                    float hitSpin = prev.SpinRateRadPerSec + (current.SpinRateRadPerSec - prev.SpinRateRadPerSec) * crossT;
                    float hitTime = prevElapsed + stepIntervalSec * crossT;

                    var hitState = new DiscState(hitPos, hitVel, hitOri, hitAngVel, hitSpin);

                    if (!includeGroundPlay)
                    {
                        points.Add(new FlightPoint(hitTime, hitState, FlightPhase.Airborne));
                        return points;
                    }

                    GroundPlaySimulator.TouchdownResult touchdown = GroundPlaySimulator.ResolveTouchdown(
                        hitState,
                        hitGround,
                        groundProfile,
                        ref bounceCount);

                    if (touchdown.Action == GroundPlaySimulator.TouchdownAction.AirborneSkip)
                    {
                        current = touchdown.NextState;
                        elapsed = hitTime;
                        points.Add(new FlightPoint(elapsed, current, FlightPhase.Airborne));
                        continue;
                    }

                    points.Add(new FlightPoint(
                        hitTime,
                        hitState,
                        touchdown.Action == GroundPlaySimulator.TouchdownAction.Roll
                            ? FlightPhase.Rolling
                            : FlightPhase.Sliding));

                    if (touchdown.Action == GroundPlaySimulator.TouchdownAction.Roll)
                    {
                        GroundPlaySimulator.SimulateRolling(
                            points,
                            hitState,
                            groundProfile,
                            groundSurface,
                            hitTime,
                            stepIntervalSec,
                            maxDurationSec);
                    }
                    else
                    {
                        GroundPlaySimulator.SimulateSliding(
                            points,
                            hitState,
                            groundProfile,
                            groundSurface,
                            hitTime,
                            stepIntervalSec,
                            maxDurationSec);
                    }

                    return points;
                }

                points.Add(new FlightPoint(elapsed, current, FlightPhase.Airborne));
            }

            return points;
        }

        private static IReadOnlyList<FlightPoint> SimulateFrom(
            DiscState initialState,
            DiscProperties disc,
            float stepIntervalSec,
            float maxDurationSec,
            float minHeightY,
            Vector3 windVelocity)
        {
            Validation.RequirePositiveUpTo(stepIntervalSec, 0.1f, nameof(stepIntervalSec));
            Validation.RequirePositiveUpTo(maxDurationSec, 120f, nameof(maxDurationSec));
            Validation.RequireFinite(minHeightY, nameof(minHeightY));
            Validation.RequireFinite(windVelocity, nameof(windVelocity));

            var profile = AerodynamicProfile.FromDiscProperties(disc);
            int maxSteps = (int)MathF.Ceiling(maxDurationSec / stepIntervalSec);
            var points = new List<FlightPoint>(Math.Min(maxSteps + 1, 2048));

            DiscState current = initialState;
            float elapsed = 0f;
            points.Add(new FlightPoint(elapsed, current));

            for (int i = 0; i < maxSteps; i++)
            {
                current = StepInternal(current, profile, stepIntervalSec, windVelocity);
                elapsed += stepIntervalSec;
                points.Add(new FlightPoint(elapsed, current));

                if (current.Position.Y <= minHeightY && elapsed > 0f)
                {
                    break;
                }
            }

            return points;
        }

        private static DiscState StepInternal(
            DiscState state,
            in AerodynamicProfile profile,
            float dt,
            Vector3 windVelocity)
        {
            StateDerivative k1 = EvaluateDerivative(state, profile, windVelocity);
            StateDerivative k2 = EvaluateDerivative(AddScaled(state, k1, dt * 0.5f), profile, windVelocity);
            StateDerivative k3 = EvaluateDerivative(AddScaled(state, k2, dt * 0.5f), profile, windVelocity);
            StateDerivative k4 = EvaluateDerivative(AddScaled(state, k3, dt), profile, windVelocity);

            Vector3 nextPos = state.Position + (dt / 6f) * (k1.PositionDot + 2f * k2.PositionDot + 2f * k3.PositionDot + k4.PositionDot);
            Vector3 nextVel = state.Velocity + (dt / 6f) * (k1.VelocityDot + 2f * k2.VelocityDot + 2f * k3.VelocityDot + k4.VelocityDot);
            Vector3 nextAngVel = state.AngularVelocity + (dt / 6f) * (k1.AngularVelocityDot + 2f * k2.AngularVelocityDot + 2f * k3.AngularVelocityDot + k4.AngularVelocityDot);
            float nextSpin = state.SpinRateRadPerSec + (dt / 6f) * (k1.SpinRateDot + 2f * k2.SpinRateDot + 2f * k3.SpinRateDot + k4.SpinRateDot);

            Quaternion qDot = new Quaternion(
                (k1.OrientationDot.X + 2f * k2.OrientationDot.X + 2f * k3.OrientationDot.X + k4.OrientationDot.X) / 6f,
                (k1.OrientationDot.Y + 2f * k2.OrientationDot.Y + 2f * k3.OrientationDot.Y + k4.OrientationDot.Y) / 6f,
                (k1.OrientationDot.Z + 2f * k2.OrientationDot.Z + 2f * k3.OrientationDot.Z + k4.OrientationDot.Z) / 6f,
                (k1.OrientationDot.W + 2f * k2.OrientationDot.W + 2f * k3.OrientationDot.W + k4.OrientationDot.W) / 6f);

            Quaternion nextOrientation = Quaternion.Normalize(new Quaternion(
                state.Orientation.X + dt * qDot.X,
                state.Orientation.Y + dt * qDot.Y,
                state.Orientation.Z + dt * qDot.Z,
                state.Orientation.W + dt * qDot.W));

            return new DiscState(nextPos, nextVel, nextOrientation, nextAngVel, nextSpin);
        }

        private static DiscState AddScaled(DiscState state, in StateDerivative d, float scale)
        {
            Quaternion q = Quaternion.Normalize(new Quaternion(
                state.Orientation.X + scale * d.OrientationDot.X,
                state.Orientation.Y + scale * d.OrientationDot.Y,
                state.Orientation.Z + scale * d.OrientationDot.Z,
                state.Orientation.W + scale * d.OrientationDot.W));

            return new DiscState(
                state.Position + scale * d.PositionDot,
                state.Velocity + scale * d.VelocityDot,
                q,
                state.AngularVelocity + scale * d.AngularVelocityDot,
                state.SpinRateRadPerSec + scale * d.SpinRateDot);
        }

        private static StateDerivative EvaluateDerivative(
            DiscState state,
            in AerodynamicProfile profile,
            Vector3 windVelocity)
        {
            Vector3 gravityForce = new Vector3(0f, -profile.MassKg * GravityMps2, 0f);
            Vector3 relVel = state.Velocity - windVelocity;
            float speedSq = relVel.LengthSquared();

            Vector3 aeroForce = Vector3.Zero;
            Vector3 aeroTorque = Vector3.Zero;
            float spinRateDot = 0f;

            Vector3 discUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, state.Orientation));

            if (speedSq > 1e-6f)
            {
                float speed = MathF.Sqrt(speedSq);
                Vector3 vHat = relVel / speed;
                float qDyn = 0.5f * AirDensityKgPerM3 * speedSq * profile.AreaM2;

                // Angle of attack: positive when disc nose is pitched up relative to airflow.
                float sinAlpha = Clamp(-Vector3.Dot(vHat, discUp), -1f, 1f);
                float alpha = MathF.Asin(sinAlpha);

                // Lift & Drag coefficients: smooth stall roll-off past ~17 deg (~0.30 rad),
                // with circular-planform induced drag (k_i * C_L^2) and high-alpha separation drag.
                const float stallAlphaRad = 0.30f;
                float absAlpha = MathF.Abs(alpha);
                float stallExcess = MathF.Max(0f, absAlpha - stallAlphaRad);
                float stallFactor = MathF.Cos(alpha) * MathF.Exp(-4.5f * stallExcess * stallExcess);

                float cL = (profile.LiftCoeffZero + profile.LiftCoeffAlpha * sinAlpha) * stallFactor;
                float cD = profile.DragCoeffZero
                    + profile.InducedDragFactor * (cL * cL)
                    + profile.FormDragCoeff * (sinAlpha * sinAlpha);

                Vector3 dragForce = -qDyn * cD * vHat;

                Vector3 liftDirRaw = discUp - Vector3.Dot(discUp, vHat) * vHat;
                float liftDirLenSq = liftDirRaw.LengthSquared();
                Vector3 liftForce = liftDirLenSq > 1e-8f
                    ? qDyn * cL * (liftDirRaw / MathF.Sqrt(liftDirLenSq))
                    : Vector3.Zero;

                aeroForce = liftForce + dragForce;

                // Lateral axis perpendicular to airflow and disc normal.
                // For +Z velocity and +Y discUp, Cross(discUp, vHat) = +X (right).
                Vector3 lateralRaw = Vector3.Cross(discUp, vHat);
                float lateralLenSq = lateralRaw.LengthSquared();
                if (lateralLenSq > 1e-8f)
                {
                    Vector3 lateralAxis = lateralRaw / MathF.Sqrt(lateralLenSq);

                    // Speed ratio and angle of attack govern high-speed Turn vs. low-speed / stall Fade.
                    // Allow high-speed turn to scale uncapped with speedRatio^2 (bounded only for extreme safety)
                    // and couple turn to angle of attack: nose-down/low-alpha sharpens turn, nose-up suppresses it.
                    float speedRatio = speed / profile.ReferenceSpeedMps;
                    float alphaTurnFactor = Clamp(1.0f - 2.2f * sinAlpha, 0.25f, 1.45f);
                    float highSpeedWeight = Clamp(speedRatio * speedRatio, 0f, 4.5f) * alphaTurnFactor;

                    float speedDeficit = MathF.Max(0f, 1.05f - speedRatio);
                    float lowSpeedWeight = Clamp(
                        0.05f + 1.55f * speedDeficit * speedDeficit + 1.15f * MathF.Max(0f, sinAlpha),
                        0.05f,
                        2.4f);

                    // Baseline aerodynamic stall fade when angle of attack grows high at low speed.
                    float alphaFade = 0.024f * MathF.Max(0f, sinAlpha - 0.14f);

                    // Positive pitchMoment = nose-down torque (+lateralAxis) -> Fade.
                    // Negative pitchMoment = nose-up torque (-lateralAxis) -> Turn.
                    float cM = (profile.FadeStrength * lowSpeedWeight + alphaFade)
                        - (profile.TurnStrength * highSpeedWeight);
                    float pitchTorqueMag = qDyn * profile.DiameterM * cM;

                    aeroTorque = lateralAxis * pitchTorqueMag;
                }

                // Gentle skin-friction spin decay.
                spinRateDot = -profile.SpinDecayCoeff * speed * state.SpinRateRadPerSec;
            }

            Vector3 totalForce = gravityForce + aeroForce;
            Vector3 accel = totalForce / profile.MassKg;

            // Gyroscopic angular momentum L = I_spin * spinRate * discUp
            Vector3 spinMomentum = discUp * (profile.MomentOfInertiaSpin * state.SpinRateRadPerSec);
            Vector3 dampingTorque = -profile.AngularDampingCoeff * state.AngularVelocity;
            Vector3 gyroCross = Vector3.Cross(state.AngularVelocity, spinMomentum);

            Vector3 angularAccel = (aeroTorque + dampingTorque - gyroCross) / profile.MomentOfInertiaTransverse;

            // Quaternion derivative: qDot = 0.5 * Omega_quat * q
            Quaternion omegaQuat = new Quaternion(state.AngularVelocity.X, state.AngularVelocity.Y, state.AngularVelocity.Z, 0f);
            Quaternion orientationDot = (omegaQuat * state.Orientation) * 0.5f;

            return new StateDerivative(
                positionDot: state.Velocity,
                velocityDot: accel,
                orientationDot: orientationDot,
                angularVelocityDot: angularAccel,
                spinRateDot: spinRateDot);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }
    }
}

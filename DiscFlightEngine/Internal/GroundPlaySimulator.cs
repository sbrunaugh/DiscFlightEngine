using System;
using System.Collections.Generic;
using System.Numerics;

namespace DiscFlightEngine.Internal
{
    internal static class GroundPlaySimulator
    {
        private const float GravityMps2 = 9.81f;
        private const float DegToRad = MathF.PI / 180f;
        private const float RadToDeg = 180f / MathF.PI;
        private const float RestHeightOffsetM = 0.015f;

        internal readonly struct GroundProfile
        {
            public float RadiusM { get; }
            public float SkipRestitution { get; }
            public float SkipTangentialRetention { get; }
            public float SlideFrictionDecel { get; }
            public float RollFrictionDecel { get; }
            public float RollQuadDrag { get; }
            public float StabilityIndex { get; }

            public GroundProfile(DiscProperties disc)
            {
                RadiusM = disc.DiameterM * 0.5f;
                float rimNorm = Clamp((disc.RimThicknessMm - 10.5f) / 14.0f, 0f, 1f);
                SkipRestitution = 0.26f + 0.16f * rimNorm;
                SkipTangentialRetention = 0.62f + 0.16f * rimNorm;
                SlideFrictionDecel = 8.2f - 2.0f * rimNorm;
                RollFrictionDecel = 1.60f - 0.40f * rimNorm;
                RollQuadDrag = 0.0045f;
                StabilityIndex = disc.StabilityIndex;
            }
        }

        internal enum TouchdownAction
        {
            AirborneSkip = 0,
            Slide = 1,
            Roll = 2
        }

        internal readonly struct TouchdownResult
        {
            public TouchdownAction Action { get; }
            public DiscState NextState { get; }

            public TouchdownResult(TouchdownAction action, DiscState nextState)
            {
                Action = action;
                NextState = nextState;
            }
        }

        public static float ComputeGroundClearance(
            Vector3 discUp,
            Vector3 groundNormal,
            float radiusM,
            float restOffsetM = RestHeightOffsetM)
        {
            float cosTilt = Clamp(MathF.Abs(Vector3.Dot(discUp, groundNormal)), 0f, 1f);
            float sinTilt = MathF.Sqrt(MathF.Max(0f, 1f - cosTilt * cosTilt));
            return restOffsetM + radiusM * sinTilt;
        }

        public static TouchdownResult ResolveTouchdown(
            DiscState state,
            in GroundSample ground,
            in GroundProfile profile,
            ref int bounceCount)
        {
            Vector3 n = ground.Normal;
            Vector3 discUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, state.Orientation));

            float vNormal = Vector3.Dot(state.Velocity, n);
            float vDown = MathF.Max(0f, -vNormal);
            Vector3 vTanVec = state.Velocity - vNormal * n;
            float vTan = vTanVec.Length();

            float cosTilt = Clamp(MathF.Abs(Vector3.Dot(discUp, n)), 0f, 1f);
            float tiltDeg = MathF.Acos(cosTilt) * RadToDeg;

            // Steep edge contact at speed -> Roll (or one damped edge-hop if diving very hard)
            if (tiltDeg >= 52f && vTan >= 2.0f)
            {
                if (bounceCount == 0 && vDown > 6.0f && tiltDeg < 68f)
                {
                    bounceCount++;
                    float outNormal = MathF.Max(0.9f, vDown * 0.22f);
                    Vector3 outVel = vTanVec * 0.85f + n * outNormal;
                    float clearance = ComputeGroundClearance(discUp, n, profile.RadiusM);
                    Vector3 liftedPos = new Vector3(
                        state.Position.X,
                        ground.HeightY + clearance + 0.008f,
                        state.Position.Z);

                    return new TouchdownResult(
                        TouchdownAction.AirborneSkip,
                        new DiscState(
                            liftedPos,
                            outVel,
                            state.Orientation,
                            state.AngularVelocity * 0.25f,
                            state.SpinRateRadPerSec * 0.88f));
                }

                return new TouchdownResult(TouchdownAction.Roll, state);
            }

            // Shallow/moderate tilted fast contact -> Skip/Bounce
            if (bounceCount < 2 &&
                vTan >= 5.0f &&
                vDown >= 1.1f &&
                tiltDeg < 52f &&
                (vDown / MathF.Max(vTan, 0.1f)) < 0.95f)
            {
                float flatDamp = tiltDeg < 12f ? 0.65f : 1.0f;
                float sinTilt = MathF.Sin(tiltDeg * DegToRad);
                float skipPopFromForward = vTan * 0.055f * sinTilt * profile.SkipTangentialRetention;
                float outNormalSpeed = vDown * profile.SkipRestitution * flatDamp + skipPopFromForward;
                if (outNormalSpeed >= 0.95f)
                {
                    bounceCount++;
                    Vector3 outTan = vTanVec * profile.SkipTangentialRetention;

                    Vector3 latRaw = discUp - Vector3.Dot(discUp, n) * n;
                    Vector3 flareKick = Vector3.Zero;
                    if (latRaw.LengthSquared() > 1e-6f)
                    {
                        float flareStrength = sinTilt * (0.14f + 0.04f * MathF.Max(0f, profile.StabilityIndex)) * vTan;
                        flareKick = Vector3.Normalize(latRaw) * flareStrength;
                    }

                    Vector3 outVel = outTan + flareKick + n * outNormalSpeed;

                    // Nudge orientation: flatter impacts flatten slightly, steeper impacts tip slightly steeper
                    float faceSign = Vector3.Dot(discUp, n) >= 0f ? 1f : -1f;
                    Vector3 targetUp = tiltDeg > 40f
                        ? Vector3.Normalize(latRaw.LengthSquared() > 1e-6f ? Vector3.Normalize(latRaw) : discUp)
                        : faceSign * n;
                    float nudgeT = tiltDeg > 40f ? 0.15f : 0.22f;
                    Quaternion nudgeRot = FromToRotation(discUp, targetUp);
                    Quaternion nextOri = Quaternion.Normalize(
                        Quaternion.Slerp(state.Orientation, nudgeRot * state.Orientation, nudgeT));

                    Vector3 nextUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, nextOri));
                    float clearance = ComputeGroundClearance(nextUp, n, profile.RadiusM);
                    Vector3 liftedPos = new Vector3(
                        state.Position.X,
                        ground.HeightY + clearance + 0.008f,
                        state.Position.Z);

                    return new TouchdownResult(
                        TouchdownAction.AirborneSkip,
                        new DiscState(
                            liftedPos,
                            outVel,
                            nextOri,
                            state.AngularVelocity * 0.35f,
                            state.SpinRateRadPerSec * 0.80f));
                }
            }

            return new TouchdownResult(TouchdownAction.Slide, state);
        }

        public static void SimulateRolling(
            List<FlightPoint> points,
            DiscState startState,
            in GroundProfile profile,
            IGroundSurface groundSurface,
            float startElapsedSec,
            float stepIntervalSec,
            float maxDurationSec)
        {
            Vector3 pos = startState.Position;
            GroundSample ground = groundSurface.Sample(pos.X, pos.Z);
            Vector3 n = ground.Normal;

            Vector3 vTanVec = startState.Velocity - Vector3.Dot(startState.Velocity, n) * n;
            float vTan = vTanVec.Length();
            Vector3 discForwardWorld = Vector3.Transform(Vector3.UnitZ, startState.Orientation);
            Vector3 fwd = ProjectOntoPlaneNormalized(
                vTan > 0.2f ? vTanVec : discForwardWorld,
                n,
                Vector3.UnitZ);

            Vector3 right = ComputeRight(n, fwd);
            Vector3 discUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, startState.Orientation));
            float topFaceSide = Vector3.Dot(discUp, right) >= 0f ? 1f : -1f;

            Vector3 wheelUpInit = Vector3.Cross(fwd, topFaceSide * discUp);
            if (wheelUpInit.LengthSquared() < 1e-6f)
            {
                wheelUpInit = n;
            }
            else
            {
                wheelUpInit = Vector3.Normalize(wheelUpInit);
                if (Vector3.Dot(wheelUpInit, n) < 0f)
                {
                    wheelUpInit = -wheelUpInit;
                }
            }

            float rollLeanRad = MathF.Atan2(
                Vector3.Dot(wheelUpInit, right),
                MathF.Max(0f, Vector3.Dot(wheelUpInit, n)));

            // Initial rim-spin traction coupling
            float rimSpeed = (-startState.SpinRateRadPerSec) * profile.RadiusM * topFaceSide;
            float speed = rimSpeed > 0f
                ? Clamp(vTan * 0.76f + rimSpeed * 0.24f, 0.5f, vTan * 1.15f)
                : vTan * 0.78f;

            float elapsed = startElapsedSec;
            float visualWheelSpinAngle = 0f;
            float dt = stepIntervalSec;
            int maxSteps = Math.Max(1, (int)MathF.Ceiling((maxDurationSec - elapsed) / dt));

            for (int step = 0; step < maxSteps; step++)
            {
                elapsed += dt;
                ground = groundSurface.Sample(pos.X, pos.Z);
                n = ground.Normal;
                fwd = ProjectOntoPlaneNormalized(fwd, n, Vector3.UnitZ);
                right = ComputeRight(n, fwd);

                Vector3 gravity = new Vector3(0f, -GravityMps2, 0f);
                Vector3 gPlane = gravity - Vector3.Dot(gravity, n) * n;
                float aSlopeFwd = Vector3.Dot(gPlane, fwd);
                float aSlopeRight = Vector3.Dot(gPlane, right);

                float sinLean = MathF.Sin(rollLeanRad);
                float rollDecel = profile.RollFrictionDecel
                    + profile.RollQuadDrag * speed * speed
                    + 2.2f * sinLean * sinLean;

                speed += (aSlopeFwd - rollDecel) * dt;
                if (speed <= 0f)
                {
                    if (aSlopeFwd < -1.6f)
                    {
                        fwd = -fwd;
                        rollLeanRad = -rollLeanRad;
                        topFaceSide = -topFaceSide;
                        speed = -speed;
                        right = ComputeRight(n, fwd);
                        aSlopeFwd = -aSlopeFwd;
                        aSlopeRight = -aSlopeRight;
                    }
                    else
                    {
                        speed = 0f;
                        break;
                    }
                }

                float turnRate = (GravityMps2 * MathF.Tan(Clamp(rollLeanRad, -1.25f, 1.25f))) / MathF.Max(speed, 2.2f) * 0.55f
                    + (aSlopeRight / MathF.Max(speed, 2.5f)) * 0.65f;
                fwd = ProjectOntoPlaneNormalized(
                    Vector3.Transform(fwd, Quaternion.CreateFromAxisAngle(n, turnRate * dt)),
                    n,
                    fwd);
                right = ComputeRight(n, fwd);

                float slowFactor = 1f / (1f + (speed / 5.2f) * (speed / 5.2f));
                float fastFactor = Clamp((speed - 3.5f) / 11f, 0f, 1f);
                float gravityLeanDot = sinLean * (2.3f * slowFactor + 0.14f);
                float slopeLeanDot = aSlopeRight * 0.12f;

                float stabilityLeanDot = profile.StabilityIndex < 0f
                    ? topFaceSide * (-profile.StabilityIndex) * fastFactor * 0.24f
                    : -topFaceSide * profile.StabilityIndex * fastFactor * 0.14f;

                rollLeanRad += (gravityLeanDot + slopeLeanDot + stabilityLeanDot) * dt;

                pos += fwd * (speed * dt);
                ground = groundSurface.Sample(pos.X, pos.Z);
                n = ground.Normal;
                fwd = ProjectOntoPlaneNormalized(fwd, n, fwd);
                right = ComputeRight(n, fwd);

                float cosLean = MathF.Max(0f, MathF.Cos(rollLeanRad));
                pos.Y = ground.HeightY + RestHeightOffsetM + profile.RadiusM * cosLean;

                visualWheelSpinAngle += topFaceSide * (speed / profile.RadiusM) * dt;
                Quaternion ori = BuildRollingOrientation(
                    n,
                    fwd,
                    right,
                    rollLeanRad,
                    topFaceSide,
                    visualWheelSpinAngle,
                    out Vector3 curDiscUp);

                float spinRate = -topFaceSide * (speed / profile.RadiusM);
                var state = new DiscState(pos, fwd * speed, ori, Vector3.Zero, spinRate);
                points.Add(new FlightPoint(elapsed, state, FlightPhase.Rolling));

                if (MathF.Abs(rollLeanRad) >= 82f * DegToRad ||
                    (speed < 0.45f && MathF.Abs(aSlopeFwd) < 1.2f))
                {
                    break;
                }
            }

            AppendSettleFlop(
                points,
                pos,
                fwd,
                rollLeanRad,
                topFaceSide,
                visualWheelSpinAngle,
                speed,
                profile,
                groundSurface,
                elapsed,
                dt,
                maxDurationSec);
        }

        public static void SimulateSliding(
            List<FlightPoint> points,
            DiscState startState,
            in GroundProfile profile,
            IGroundSurface groundSurface,
            float startElapsedSec,
            float stepIntervalSec,
            float maxDurationSec)
        {
            Vector3 pos = startState.Position;
            GroundSample ground = groundSurface.Sample(pos.X, pos.Z);
            Vector3 n = ground.Normal;

            Vector3 vPlane = startState.Velocity - Vector3.Dot(startState.Velocity, n) * n;
            float speed = vPlane.Length();
            Vector3 vDir = speed > 1e-4f
                ? vPlane / speed
                : ProjectOntoPlaneNormalized(Vector3.Transform(Vector3.UnitZ, startState.Orientation), n, Vector3.UnitZ);

            Quaternion ori = startState.Orientation;
            Vector3 discUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, ori));
            float faceUpSign = Vector3.Dot(discUp, n) >= 0f ? 1f : -1f;

            float elapsed = startElapsedSec;
            float dt = stepIntervalSec;
            int maxSteps = Math.Max(1, (int)MathF.Ceiling((maxDurationSec - elapsed) / dt));

            for (int step = 0; step < maxSteps; step++)
            {
                elapsed += dt;
                ground = groundSurface.Sample(pos.X, pos.Z);
                n = ground.Normal;

                Vector3 gravity = new Vector3(0f, -GravityMps2, 0f);
                Vector3 gPlane = gravity - Vector3.Dot(gravity, n) * n;
                float slopeMag = gPlane.Length();

                Vector3 curVel = vDir * speed;
                curVel += gPlane * dt;
                curVel = curVel - Vector3.Dot(curVel, n) * n;
                speed = curVel.Length();

                if (speed > 1e-4f)
                {
                    vDir = curVel / speed;
                }

                float nextSpeed = speed - profile.SlideFrictionDecel * dt;
                if (nextSpeed <= 0.15f && slopeMag <= profile.SlideFrictionDecel)
                {
                    Quaternion flatOri = AlignUp(ori, faceUpSign * n);
                    pos.Y = ground.HeightY + RestHeightOffsetM;
                    var settledState = new DiscState(pos, Vector3.Zero, flatOri, Vector3.Zero, 0f);
                    points.Add(new FlightPoint(elapsed, settledState, FlightPhase.Settled));
                    return;
                }

                speed = MathF.Max(0f, nextSpeed);
                pos += vDir * (speed * dt);
                ground = groundSurface.Sample(pos.X, pos.Z);
                n = ground.Normal;

                Quaternion targetFlat = AlignUp(ori, faceUpSign * n);
                ori = Quaternion.Normalize(Quaternion.Slerp(ori, targetFlat, Clamp(14f * dt, 0f, 1f)));
                discUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, ori));

                float cosTilt = Clamp(MathF.Abs(Vector3.Dot(discUp, n)), 0f, 1f);
                float tiltDeg = MathF.Acos(cosTilt) * RadToDeg;

                // Steep slope kick-over into rolling if still moving fast and tilted
                if (slopeMag > profile.SlideFrictionDecel && tiltDeg > 35f && speed > 2.5f)
                {
                    pos.Y = ground.HeightY + ComputeGroundClearance(discUp, n, profile.RadiusM);
                    var handoff = new DiscState(pos, vDir * speed, ori, Vector3.Zero, startState.SpinRateRadPerSec * 0.5f);
                    SimulateRolling(points, handoff, profile, groundSurface, elapsed, stepIntervalSec, maxDurationSec);
                    return;
                }

                pos.Y = ground.HeightY + RestHeightOffsetM;
                var slideState = new DiscState(pos, vDir * speed, ori, Vector3.Zero, 0f);
                points.Add(new FlightPoint(elapsed, slideState, FlightPhase.Sliding));
            }

            // Ensure settled final point if loop ended at maxDurationSec
            ground = groundSurface.Sample(pos.X, pos.Z);
            pos.Y = ground.HeightY + RestHeightOffsetM;
            Quaternion endOri = AlignUp(ori, faceUpSign * ground.Normal);
            points.Add(new FlightPoint(elapsed, new DiscState(pos, Vector3.Zero, endOri, Vector3.Zero, 0f), FlightPhase.Settled));
        }

        private static void AppendSettleFlop(
            List<FlightPoint> points,
            Vector3 pos,
            Vector3 fwd,
            float startLeanRad,
            float topFaceSide,
            float startSpinAngle,
            float startSpeed,
            in GroundProfile profile,
            IGroundSurface groundSurface,
            float startElapsedSec,
            float dt,
            float maxDurationSec)
        {
            const float settleDurationSec = 0.18f;
            int settleSteps = Math.Max(4, (int)MathF.Round(settleDurationSec / dt));
            float targetLeanSign = startLeanRad >= 0f ? 1f : -1f;
            float targetLeanRad = targetLeanSign * (MathF.PI * 0.5f);

            float elapsed = startElapsedSec;
            float spinAngle = startSpinAngle;

            for (int s = 1; s <= settleSteps; s++)
            {
                if (elapsed >= maxDurationSec && s < settleSteps)
                {
                    break;
                }

                float u = s / (float)settleSteps;
                elapsed += dt;

                float curSpeed = startSpeed * (1f - u);
                pos += fwd * (curSpeed * dt);
                GroundSample ground = groundSurface.Sample(pos.X, pos.Z);
                Vector3 n = ground.Normal;
                fwd = ProjectOntoPlaneNormalized(fwd, n, fwd);
                Vector3 right = ComputeRight(n, fwd);

                float lean = startLeanRad + (targetLeanRad - startLeanRad) * u;
                float cosLean = MathF.Max(0f, MathF.Cos(lean));
                pos.Y = ground.HeightY + RestHeightOffsetM + profile.RadiusM * cosLean;

                spinAngle += topFaceSide * (curSpeed / profile.RadiusM) * dt;
                Quaternion ori = BuildRollingOrientation(
                    n,
                    fwd,
                    right,
                    lean,
                    topFaceSide,
                    spinAngle,
                    out _);

                bool isLast = s == settleSteps;
                var state = new DiscState(
                    pos,
                    isLast ? Vector3.Zero : fwd * curSpeed,
                    ori,
                    Vector3.Zero,
                    0f);
                points.Add(new FlightPoint(elapsed, state, isLast ? FlightPhase.Settled : FlightPhase.Rolling));
            }
        }

        private static Quaternion BuildRollingOrientation(
            Vector3 n,
            Vector3 fwd,
            Vector3 right,
            float rollLeanRad,
            float topFaceSide,
            float visualWheelSpinAngle,
            out Vector3 discUp)
        {
            Vector3 wheelUp = Vector3.Normalize(n * MathF.Cos(rollLeanRad) + right * MathF.Sin(rollLeanRad));
            Vector3 rawDiscUp = topFaceSide * Vector3.Cross(wheelUp, fwd);
            discUp = rawDiscUp.LengthSquared() > 1e-8f ? Vector3.Normalize(rawDiscUp) : n;

            Vector3 colY = discUp;
            Vector3 colZ = ProjectOntoPlaneNormalized(fwd, colY, Vector3.UnitZ);
            Vector3 colX = Vector3.Normalize(Vector3.Cross(colY, colZ));

            var rotMat = new Matrix4x4(
                colX.X, colX.Y, colX.Z, 0f,
                colY.X, colY.Y, colY.Z, 0f,
                colZ.X, colZ.Y, colZ.Z, 0f,
                0f, 0f, 0f, 1f);

            Quaternion baseRot = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(rotMat));
            Quaternion spinRot = Quaternion.CreateFromAxisAngle(discUp, visualWheelSpinAngle);
            return Quaternion.Normalize(spinRot * baseRot);
        }

        private static Vector3 ComputeRight(Vector3 n, Vector3 fwd)
        {
            Vector3 raw = Vector3.Cross(n, fwd);
            if (raw.LengthSquared() <= 1e-8f)
            {
                return Vector3.UnitX;
            }

            return Vector3.Normalize(raw);
        }

        private static Vector3 ProjectOntoPlaneNormalized(Vector3 v, Vector3 normal, Vector3 fallback)
        {
            Vector3 proj = v - Vector3.Dot(v, normal) * normal;
            if (proj.LengthSquared() > 1e-8f)
            {
                return Vector3.Normalize(proj);
            }

            Vector3 fbProj = fallback - Vector3.Dot(fallback, normal) * normal;
            if (fbProj.LengthSquared() > 1e-8f)
            {
                return Vector3.Normalize(fbProj);
            }

            Vector3 alt = MathF.Abs(normal.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            return Vector3.Normalize(alt - Vector3.Dot(alt, normal) * normal);
        }

        private static Quaternion FromToRotation(Vector3 fromDir, Vector3 toDir)
        {
            Vector3 f = Vector3.Normalize(fromDir);
            Vector3 t = Vector3.Normalize(toDir);
            float dot = Clamp(Vector3.Dot(f, t), -1f, 1f);

            if (dot > 0.99999f)
            {
                return Quaternion.Identity;
            }

            if (dot < -0.99999f)
            {
                Vector3 ortho = MathF.Abs(f.X) < 0.9f ? Vector3.UnitX : Vector3.UnitZ;
                Vector3 axis = Vector3.Normalize(Vector3.Cross(f, ortho));
                return Quaternion.CreateFromAxisAngle(axis, MathF.PI);
            }

            Vector3 cross = Vector3.Cross(f, t);
            return Quaternion.Normalize(new Quaternion(cross.X, cross.Y, cross.Z, 1f + dot));
        }

        private static Quaternion AlignUp(Quaternion current, Vector3 targetUp)
        {
            Vector3 curUp = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, current));
            Quaternion align = FromToRotation(curUp, targetUp);
            return Quaternion.Normalize(align * current);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }
    }
}

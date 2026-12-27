using System;
using System.Collections.Generic;

namespace AuraGuide.SpatialAnchoring.Core
{
    /// <summary>
    /// Unprojects normalized 2D bounding boxes (0..1000) into gravity-aligned 3D world-space boxes
    /// using 5-point hardware depth raycasting, foreground-biased depth patches, and CalibrationOffset.
    /// </summary>
    public static class BoxUnprojector
    {
        [ThreadStatic]
        private static List<float> _scratchDepths;

        public static Box2D NormalizeBox(Box2D box)
        {
            float yMin = ClampFloat(box.YMin, 0f, 1000f);
            float xMin = ClampFloat(box.XMin, 0f, 1000f);
            float yMax = ClampFloat(box.YMax, 0f, 1000f);
            float xMax = ClampFloat(box.XMax, 0f, 1000f);
            if (yMin > yMax) { float t = yMin; yMin = yMax; yMax = t; }
            if (xMin > xMax) { float t = xMin; xMin = xMax; xMax = t; }
            return new Box2D(yMin, xMin, yMax, xMax);
        }

        public static float ComputeVerticalFovDeg(float horizontalFovDeg, float frameAspect)
        {
            if (frameAspect <= 0.1f || horizontalFovDeg <= 1f || horizontalFovDeg >= 179f)
                return 37.5f;

            const double degToRad = Math.PI / 180.0;
            double tanHalfH = Math.Tan(horizontalFovDeg * 0.5 * degToRad);
            double tanHalfV = tanHalfH / frameAspect;
            return (float)(2.0 * Math.Atan(tanHalfV) * (180.0 / Math.PI));
        }

        public static bool TryComputeForegroundDepthInRegion(DepthPatch patch, Box2D box, CalibrationOffset calibration, out float depth)
        {
            CalibrationOffset cal = calibration ?? CalibrationOffset.Default;
            depth = cal.DefaultFallbackDepthM;
            if (patch == null || patch.Width <= 0 || patch.Height <= 0 || patch.DepthsMeters.Length == 0)
                return false;

            int x0 = ClampInt((int)(box.XMin / 1000f * patch.Width), 0, patch.Width - 1);
            int x1 = ClampInt((int)(box.XMax / 1000f * patch.Width), x0, patch.Width - 1);
            int y0 = ClampInt((int)(box.YMin / 1000f * patch.Height), 0, patch.Height - 1);
            int y1 = ClampInt((int)(box.YMax / 1000f * patch.Height), y0, patch.Height - 1);

            var valid = _scratchDepths ?? (_scratchDepths = new List<float>(64));
            valid.Clear();
            bool hasConf = patch.Confidences != null && patch.Confidences.Length == patch.DepthsMeters.Length;

            for (int y = y0; y <= y1; y++)
            {
                for (int x = x0; x <= x1; x++)
                {
                    int idx = y * patch.Width + x;
                    if (idx < 0 || idx >= patch.DepthsMeters.Length) continue;
                    if (hasConf && patch.Confidences[idx] < cal.MinDepthConfidence) continue;

                    float d = patch.DepthsMeters[idx];
                    if (float.IsNaN(d) || float.IsInfinity(d) || d <= 0.05f || d > cal.MaxRaycastDistanceMeters) continue;
                    valid.Add(d);
                }
            }

            if (valid.Count == 0) return false;

            valid.Sort();
            if (valid.Count >= 4)
            {
                int pIdx = ClampInt((int)Math.Floor((valid.Count - 1) * 0.30f), 0, valid.Count - 1);
                depth = valid[pIdx];
                return true;
            }

            int mid = valid.Count / 2;
            depth = (valid.Count % 2 == 1) ? valid[mid] : 0.5f * (valid[mid - 1] + valid[mid]);
            return true;
        }

        public static SpatialRay ComputeNormPointRay(
            float normX,
            float normY,
            HeadPose headPose,
            CalibrationOffset calibration,
            float horizontalFovDeg = 60f,
            float verticalFovDeg = 37.5f)
        {
            CalibrationOffset cal = calibration ?? CalibrationOffset.Default;
            float cxNorm = ClampFloat(normX, 0f, 1000f) / 1000f - 0.5f;
            float cyNorm = 0.5f - ClampFloat(normY, 0f, 1000f) / 1000f;

            const float degToRad = (float)(Math.PI / 180.0);
            float tanHalfH = (float)Math.Tan(horizontalFovDeg * 0.5f * degToRad) * cal.FovScaleX;
            float tanHalfV = (float)Math.Tan(verticalFovDeg * 0.5f * degToRad) * cal.FovScaleY;

            Vec3 localDir = new Vec3(cxNorm * 2f * tanHalfH, cyNorm * 2f * tanHalfV, 1f).Normalized();
            Quat offsetRot = Quat.FromEulerDeg(cal.PitchOffsetDeg, cal.YawOffsetDeg);
            Quat worldRot = Quat.Multiply(headPose.Rotation, offsetRot);
            Vec3 worldDir = worldRot.Rotate(localDir).Normalized();
            return new SpatialRay(headPose.Position, worldDir);
        }

        public static SpatialRay[] ComputeBoxSampleRays(
            Box2D box,
            HeadPose headPose,
            CalibrationOffset calibration,
            float horizontalFovDeg = 60f,
            float verticalFovDeg = 37.5f)
        {
            Box2D b = NormalizeBox(box);
            float cx = (b.XMin + b.XMax) * 0.5f;
            float cy = (b.YMin + b.YMax) * 0.5f;
            float dx = (b.XMax - b.XMin) * 0.20f;
            float dy = (b.YMax - b.YMin) * 0.20f;

            return new[]
            {
                ComputeNormPointRay(cx, cy, headPose, calibration, horizontalFovDeg, verticalFovDeg),
                ComputeNormPointRay(cx - dx, cy - dy, headPose, calibration, horizontalFovDeg, verticalFovDeg),
                ComputeNormPointRay(cx + dx, cy - dy, headPose, calibration, horizontalFovDeg, verticalFovDeg),
                ComputeNormPointRay(cx - dx, cy + dy, headPose, calibration, horizontalFovDeg, verticalFovDeg),
                ComputeNormPointRay(cx + dx, cy + dy, headPose, calibration, horizontalFovDeg, verticalFovDeg)
            };
        }

        /// <summary>
        /// Computes a ground-contact fallback ray at the bottom-center of the 2D box.
        /// Useful for large ground-resting objects (vehicles, pallets, machinery) when interior rays
        /// miss reflective/curved surfaces but the ground plane beneath them is tracked.
        /// </summary>
        public static SpatialRay ComputeBottomCenterRay(
            Box2D box,
            HeadPose headPose,
            CalibrationOffset calibration,
            float horizontalFovDeg = 60f,
            float verticalFovDeg = 37.5f)
        {
            Box2D b = NormalizeBox(box);
            float cx = (b.XMin + b.XMax) * 0.5f;
            float bottomY = b.YMax - (b.YMax - b.YMin) * 0.02f;
            return ComputeNormPointRay(cx, bottomY, headPose, calibration, horizontalFovDeg, verticalFovDeg);
        }

        public static SpatialHit? SelectForegroundHit(IList<SpatialHit> hits, float maxDistanceMeters = 25f)
        {
            if (hits == null || hits.Count == 0) return null;

            float maxDist = maxDistanceMeters >= 1f ? maxDistanceMeters : 25f;
            var valid = new List<SpatialHit>(hits.Count);
            for (int i = 0; i < hits.Count; i++)
            {
                if (hits[i].Hit && hits[i].DistanceMeters > 0.05f && hits[i].DistanceMeters <= maxDist)
                    valid.Add(hits[i]);
            }

            if (valid.Count == 0) return null;
            valid.Sort((a, b) => a.DistanceMeters.CompareTo(b.DistanceMeters));
            return valid[valid.Count >= 4 ? 1 : 0];
        }

        public static WorldBox3D Unproject(
            Box2D box,
            HeadPose headPose,
            DepthPatch depthPatch,
            CalibrationOffset calibration,
            SpatialHit? rayHit = null,
            float horizontalFovDeg = 60f,
            float verticalFovDeg = 37.5f)
        {
            CalibrationOffset cal = calibration ?? CalibrationOffset.Default;
            Box2D normBox = NormalizeBox(box);
            bool hasPatchDepth = TryComputeForegroundDepthInRegion(depthPatch, normBox, cal, out float patchDepth);
            bool hasRayHit = rayHit.HasValue && rayHit.Value.Hit && rayHit.Value.DistanceMeters > 0.05f;

            float rawDepth;
            if (hasRayHit && hasPatchDepth)
                rawDepth = Math.Min(rayHit.Value.DistanceMeters, patchDepth);
            else if (hasRayHit)
                rawDepth = rayHit.Value.DistanceMeters;
            else if (hasPatchDepth)
                rawDepth = patchDepth;
            else
                rawDepth = cal.DefaultFallbackDepthM;

            float depth = Math.Max(0.15f, rawDepth + cal.DepthOffsetMeters);

            float cxNorm = ((normBox.XMin + normBox.XMax) * 0.5f / 1000f) - 0.5f;
            float cyNorm = 0.5f - ((normBox.YMin + normBox.YMax) * 0.5f / 1000f);
            float wNorm = Math.Max(0.02f, (normBox.XMax - normBox.XMin) / 1000f);
            float hNorm = Math.Max(0.02f, (normBox.YMax - normBox.YMin) / 1000f);

            const float degToRad = (float)(Math.PI / 180.0);
            float tanHalfH = (float)Math.Tan(horizontalFovDeg * 0.5f * degToRad) * cal.FovScaleX;
            float tanHalfV = (float)Math.Tan(verticalFovDeg * 0.5f * degToRad) * cal.FovScaleY;

            float halfW = wNorm * tanHalfH * depth;
            float halfH = hNorm * tanHalfV * depth;

            Quat offsetRot = Quat.FromEulerDeg(cal.PitchOffsetDeg, cal.YawOffsetDeg);
            Quat worldRot = Quat.Multiply(headPose.Rotation, offsetRot);
            Vec3 fwd = worldRot.Rotate(new Vec3(0f, 0f, 1f));
            bool rayMatchesObjectDepth = hasRayHit && (!hasPatchDepth || Math.Abs(rayHit.Value.DistanceMeters - patchDepth) <= 0.20f);

            if (cal.SurfaceAlignment == SurfaceAlignmentMode.SurfaceFlush && rayMatchesObjectDepth)
            {
                Vec3 n = rayHit.Value.Normal.Normalized();
                float halfDFlush = 0.02f;

                // Compensate for oblique viewing angles against a flat surface
                Vec3 rayDir = worldRot.Rotate(new Vec3(cxNorm * 2f * tanHalfH, cyNorm * 2f * tanHalfV, 1f)).Normalized();
                float cosAngle = Math.Abs(rayDir.X * n.X + rayDir.Y * n.Y + rayDir.Z * n.Z);
                float obliqueScale = 1f / ClampFloat(cosAngle, 0.35f, 1f);
                bool isHorizontalSurface = Math.Abs(n.Y) > 0.70f;
                if (isHorizontalSurface)
                    halfH *= obliqueScale;
                else
                    halfW *= obliqueScale;

                Vec3 localFlush = new Vec3(cxNorm * 2f * tanHalfH * depth, cyNorm * 2f * tanHalfV * depth, depth);
                Vec3 rotatedFlush = worldRot.Rotate(localFlush);
                Vec3 flushCenter = new Vec3(
                    headPose.Position.X + rotatedFlush.X + n.X * halfDFlush,
                    headPose.Position.Y + rotatedFlush.Y + n.Y * halfDFlush,
                    headPose.Position.Z + rotatedFlush.Z + n.Z * halfDFlush);

                Vec3 upHint = isHorizontalSurface
                    ? new Vec3(fwd.X, 0f, fwd.Z).Normalized()
                    : new Vec3(0f, 1f, 0f);
                if (upHint.X == 0f && upHint.Y == 0f && upHint.Z == 0f)
                    upHint = new Vec3(0f, 0f, 1f);

                Quat flushRot = Quat.LookRotation(new Vec3(-n.X, -n.Y, -n.Z), upHint);
                return new WorldBox3D(flushCenter, new Vec3(halfW, halfH, halfDFlush), flushRot);
            }

            float halfD = ClampFloat(Math.Min(halfW, halfH), 0.03f, cal.MaxBoxHalfDepthMeters);

            Vec3 localCenter = new Vec3(cxNorm * 2f * tanHalfH * depth, cyNorm * 2f * tanHalfV * depth, depth + halfD);
            Vec3 rotated = worldRot.Rotate(localCenter);

            Vec3 worldCenter = new Vec3(
                headPose.Position.X + rotated.X,
                headPose.Position.Y + rotated.Y,
                headPose.Position.Z + rotated.Z);

            if (rayMatchesObjectDepth)
            {
                Vec3 n = rayHit.Value.Normal;
                if ((float)Math.Sqrt(n.X * n.X + n.Z * n.Z) > 0.25f)
                    fwd = new Vec3(-n.X, 0f, -n.Z);
            }

            float horizLen = (float)Math.Sqrt(fwd.X * fwd.X + fwd.Z * fwd.Z);
            float yawDeg = horizLen > 1e-4f ? (float)(Math.Atan2(fwd.X, fwd.Z) * (180.0 / Math.PI)) : 0f;
            return new WorldBox3D(worldCenter, new Vec3(halfW, halfH, halfD), Quat.FromEulerDeg(0f, yawDeg, 0f));
        }

        private static int ClampInt(int v, int min, int max) => v < min ? min : (v > max ? max : v);
        private static float ClampFloat(float v, float min, float max) => v < min ? min : (v > max ? max : v);
    }
}

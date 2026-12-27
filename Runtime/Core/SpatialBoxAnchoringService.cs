using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace AuraGuide.SpatialAnchoring.Core
{
    /// <summary>
    /// Formats compact metric spatial telemetry (3x3 depth grid, camera pitch, and active anchor pose)
    /// as a lightweight text note suitable for OpenAI, Gemini, or any multimodal LLM prompt.
    /// </summary>
    public static class SpatialContextFormatter
    {
        public static string FormatFrameContext(
            string frameId,
            HeadPose headPose,
            DepthPatch depthPatch,
            CalibrationOffset calibration,
            string activeAnchorLabel = null,
            WorldBox3D? activeAnchorBox = null)
        {
            CalibrationOffset cal = calibration ?? CalibrationOffset.Default;
            var sb = new StringBuilder(192);
            sb.Append("[spatial");

            if (!string.IsNullOrWhiteSpace(frameId))
                sb.Append(" frame_id=").Append(frameId);

            Vec3 fwd = headPose.Rotation.Rotate(new Vec3(0f, 0f, 1f));
            float horiz = (float)Math.Sqrt(fwd.X * fwd.X + fwd.Z * fwd.Z);
            float pitchDeg = (float)(Math.Atan2(fwd.Y, horiz) * (180.0 / Math.PI));
            sb.Append(" cam_pitch_deg=").Append(pitchDeg.ToString("F1", CultureInfo.InvariantCulture));

            if (depthPatch != null && depthPatch.Width > 0 && depthPatch.Height > 0)
            {
                if (BoxUnprojector.TryComputeForegroundDepthInRegion(depthPatch, new Box2D(333f, 333f, 667f, 667f), cal, out float centerM))
                    sb.Append(" center_m=").Append(centerM.ToString("F2", CultureInfo.InvariantCulture));

                sb.Append(" depth_3x3_m=[");
                for (int r = 0; r < 3; r++)
                {
                    if (r > 0) sb.Append(';');
                    float y0 = r * 333.33f;
                    float y1 = (r + 1) * 333.33f;
                    for (int c = 0; c < 3; c++)
                    {
                        if (c > 0) sb.Append(',');
                        float x0 = c * 333.33f;
                        float x1 = (c + 1) * 333.33f;
                        float d = BoxUnprojector.TryComputeForegroundDepthInRegion(depthPatch, new Box2D(y0, x0, y1, x1), cal, out float sectorD)
                            ? sectorD
                            : cal.DefaultFallbackDepthM;
                        sb.Append(d.ToString("F2", CultureInfo.InvariantCulture));
                    }
                }
                sb.Append(']');
            }

            if (!string.IsNullOrWhiteSpace(activeAnchorLabel) && activeAnchorBox.HasValue)
            {
                Quat invHead = new Quat(-headPose.Rotation.X, -headPose.Rotation.Y, -headPose.Rotation.Z, headPose.Rotation.W).Normalized();
                Vec3 delta = new Vec3(
                    activeAnchorBox.Value.Center.X - headPose.Position.X,
                    activeAnchorBox.Value.Center.Y - headPose.Position.Y,
                    activeAnchorBox.Value.Center.Z - headPose.Position.Z);
                Vec3 rel = invHead.Rotate(delta);
                sb.Append(" anchored={label:\"")
                  .Append(activeAnchorLabel.Replace("\"", "'"))
                  .Append("\",rel_m:[")
                  .Append(rel.X.ToString("F2", CultureInfo.InvariantCulture)).Append(',')
                  .Append(rel.Y.ToString("F2", CultureInfo.InvariantCulture)).Append(',')
                  .Append(rel.Z.ToString("F2", CultureInfo.InvariantCulture))
                  .Append("]}");
            }

            sb.Append(']');
            return sb.ToString();
        }
    }

    /// <summary>
    /// LLM-agnostic coordinator for 2D-to-3D bounding box anchoring:
    /// records frame poses, unprojects 2D boxes with 5-point hardware depth raycasting,
    /// manages multi-box prompt turns, and applies per-label smoothing.
    /// </summary>
    public sealed class SpatialBoxAnchoringService
    {
        private const double MaxPoseAgeSec = 15.0;
        private const double EstimatedModelLagSec = 0.85;
        private const double MultiBoxBatchWindowSec = 1.5;

        private readonly PoseRingBuffer _poseBuffer;
        private readonly ICalibrationPort _calibrationPort;
        private readonly IAnchorPort _anchorPort;
        private readonly ISpatialRaycastPort _raycastPort;
        private readonly Dictionary<string, SmoothingFilter> _smoothers = new(StringComparer.OrdinalIgnoreCase);
        private double _lastBoxTimeSec = double.NegativeInfinity;

        public SpatialBoxAnchoringService(
            PoseRingBuffer poseBuffer,
            ICalibrationPort calibrationPort,
            IAnchorPort anchorPort,
            ISpatialRaycastPort raycastPort = null)
        {
            _poseBuffer = poseBuffer ?? throw new ArgumentNullException(nameof(poseBuffer));
            _calibrationPort = calibrationPort ?? throw new ArgumentNullException(nameof(calibrationPort));
            _anchorPort = anchorPort ?? throw new ArgumentNullException(nameof(anchorPort));
            _raycastPort = raycastPort;
        }

        public void RecordFrame(
            string frameId,
            double nowSec,
            HeadPose pose,
            float frameAspect,
            DepthPatch depth = null,
            float horizontalFovDeg = 0f)
        {
            _poseBuffer.Push(new PoseFrameEntry(frameId, nowSec, pose, depth, frameAspect, horizontalFovDeg));
        }

        public WorldBox3D PlaceBox2D(string label, Box2D box2D, string frameId, HeadPose fallbackPose, double nowSec)
        {
            if (_smoothers.Count > 0 && nowSec - _lastBoxTimeSec > MultiBoxBatchWindowSec)
            {
                _smoothers.Clear();
                _anchorPort.ClearBoxes();
            }
            _lastBoxTimeSec = nowSec;

            ResolvePose(frameId, fallbackPose, nowSec, out HeadPose pose, out DepthPatch depth, out float frameAspect, out float frameHorizontalFovDeg);
            CalibrationOffset cal = _calibrationPort.Load() ?? CalibrationOffset.Default;
            float hFov = (frameHorizontalFovDeg > 10f && frameHorizontalFovDeg < 160f)
                ? frameHorizontalFovDeg
                : cal.HorizontalFovDeg;
            float vFov = BoxUnprojector.ComputeVerticalFovDeg(hFov, frameAspect);

            SpatialHit? hit = TryRaycast5Point(box2D, pose, cal, hFov, vFov);
            WorldBox3D raw = BoxUnprojector.Unproject(box2D, pose, depth, cal, hit, hFov, vFov);

            string key = string.IsNullOrWhiteSpace(label) ? "__default__" : label.Trim();
            if (!_smoothers.TryGetValue(key, out SmoothingFilter smoother))
            {
                smoother = new SmoothingFilter();
                _smoothers[key] = smoother;
            }

            WorldBox3D smoothed = smoother.Update(raw, out bool snapped);
            _anchorPort.PlaceOrUpdateBox(smoothed, key, recreateAnchor: snapped);
            return smoothed;
        }

        public void ClearAll()
        {
            _smoothers.Clear();
            _lastBoxTimeSec = double.NegativeInfinity;
            _anchorPort.ClearBoxes();
        }

        private SpatialHit? TryRaycast5Point(Box2D box, HeadPose pose, CalibrationOffset cal, float hFov, float vFov)
        {
            if (_raycastPort == null) return null;
            float maxDist = cal.MaxRaycastDistanceMeters;
            SpatialRay[] rays = BoxUnprojector.ComputeBoxSampleRays(box, pose, cal, hFov, vFov);
            var hits = new List<SpatialHit>(rays.Length);
            for (int i = 0; i < rays.Length; i++)
            {
                if (_raycastPort.TryRaycast(rays[i], maxDist, out SpatialHit h))
                    hits.Add(h);
            }
            SpatialHit? best = BoxUnprojector.SelectForegroundHit(hits, maxDist);
            if (best.HasValue)
                return best;

            // Ground-contact fallback for large/reflective objects (e.g. vehicles) whose interior rays miss
            SpatialRay bottomRay = BoxUnprojector.ComputeBottomCenterRay(box, pose, cal, hFov, vFov);
            if (_raycastPort.TryRaycast(bottomRay, maxDist, out SpatialHit groundHit) &&
                groundHit.Hit && groundHit.DistanceMeters > 0.05f && groundHit.DistanceMeters <= maxDist)
            {
                return groundHit;
            }

            return null;
        }

        private void ResolvePose(
            string frameId,
            HeadPose fallbackPose,
            double nowSec,
            out HeadPose pose,
            out DepthPatch depth,
            out float frameAspect,
            out float horizontalFovDeg)
        {
            if (_poseBuffer.TryLookup(frameId, nowSec, MaxPoseAgeSec, out PoseFrameEntry exact))
            {
                pose = exact.Pose;
                depth = exact.Depth;
                frameAspect = exact.FrameAspect;
                horizontalFovDeg = exact.HorizontalFovDeg;
                return;
            }

            if (_poseBuffer.TryFindNearestByTimestamp(nowSec - EstimatedModelLagSec, MaxPoseAgeSec, out PoseFrameEntry nearest))
            {
                pose = nearest.Pose;
                depth = nearest.Depth;
                frameAspect = nearest.FrameAspect;
                horizontalFovDeg = nearest.HorizontalFovDeg;
                return;
            }

            pose = fallbackPose;
            depth = null;
            frameAspect = 0f;
            horizontalFovDeg = 0f;
        }
    }
}

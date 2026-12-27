using System;
using System.Collections.Generic;
using System.IO;
using AuraGuide.SpatialAnchoring.Core;
using UnityEngine;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;

namespace AuraGuide.SpatialAnchoring.ARFoundation
{
    /// <summary>
    /// Hardware-accelerated spatial raycaster using ARRaycastManager
    /// (TrackableType.Depth | TrackableType.PlaneWithinPolygon) with optional
    /// TrackableType.FeaturePoint and ARMeshManager fallbacks.
    /// </summary>
    public sealed class ARFoundationRaycastAdapter : ISpatialRaycastPort, IDisposable
    {
        private const int IgnoreRaycastLayer = 2;
        private const TrackableType PrimaryTrackables = TrackableType.Depth | TrackableType.PlaneWithinPolygon;

        private readonly List<ARRaycastHit> _hits = new(8);
        private readonly bool _enableFeaturePointFallback;
        private ARRaycastManager _raycastManager;
        private ARMeshManager _meshManager;

        public ARFoundationRaycastAdapter(
            ARRaycastManager raycastManager = null,
            ARMeshManager meshManager = null,
            bool enableFeaturePointFallback = true)
        {
            _raycastManager = raycastManager;
            _meshManager = meshManager;
            _enableFeaturePointFallback = enableFeaturePointFallback;
            if (_meshManager != null)
            {
                _meshManager.meshesChanged += OnMeshesChanged;
                IsolateMeshes(_meshManager.meshes);
            }
        }

        public void Dispose()
        {
            if (_meshManager != null)
            {
                _meshManager.meshesChanged -= OnMeshesChanged;
                _meshManager = null;
            }
        }

        private void OnMeshesChanged(ARMeshesChangedEventArgs args)
        {
            IsolateMeshes(args.added);
            IsolateMeshes(args.updated);
        }

        private static void IsolateMeshes(IList<MeshFilter> meshes)
        {
            if (meshes == null) return;
            for (int i = 0; i < meshes.Count; i++)
            {
                MeshFilter mf = meshes[i];
                if (mf == null) continue;
                if (mf.gameObject.layer != IgnoreRaycastLayer)
                    mf.gameObject.layer = IgnoreRaycastLayer;
                MeshRenderer mr = mf.GetComponent<MeshRenderer>();
                if (mr != null && mr.enabled)
                    mr.enabled = false;
            }
        }

        public bool TryRaycast(SpatialRay ray, float maxDistanceMeters, out SpatialHit hit)
        {
            hit = SpatialHit.None;
            if (maxDistanceMeters <= 0.05f) return false;

            if (_raycastManager == null)
                _raycastManager = UnityEngine.Object.FindAnyObjectByType<ARRaycastManager>(FindObjectsInactive.Include);

            var unityRay = new Ray(
                new Vector3(ray.Origin.X, ray.Origin.Y, ray.Origin.Z),
                new Vector3(ray.Direction.X, ray.Direction.Y, ray.Direction.Z).normalized);

            if (_raycastManager != null && _raycastManager.enabled)
            {
                if (TryARRaycast(unityRay, maxDistanceMeters, PrimaryTrackables, out hit))
                    return true;

                if (_enableFeaturePointFallback &&
                    TryARRaycast(unityRay, maxDistanceMeters, TrackableType.FeaturePoint, out hit))
                    return true;
            }

            if (_meshManager == null)
                _meshManager = UnityEngine.Object.FindAnyObjectByType<ARMeshManager>(FindObjectsInactive.Include);

            if (_meshManager != null && _meshManager.enabled && _meshManager.meshes != null)
            {
                float closest = maxDistanceMeters;
                bool found = false;
                RaycastHit closestHit = default;
                IList<MeshFilter> meshes = _meshManager.meshes;
                for (int i = 0; i < meshes.Count; i++)
                {
                    MeshFilter mf = meshes[i];
                    if (mf == null || mf.sharedMesh == null || !mf.gameObject.activeInHierarchy) continue;
                    if (mf.gameObject.layer != IgnoreRaycastLayer) mf.gameObject.layer = IgnoreRaycastLayer;
                    MeshCollider mc = mf.GetComponent<MeshCollider>() ?? mf.gameObject.AddComponent<MeshCollider>();
                    if (mc.sharedMesh == null) mc.sharedMesh = mf.sharedMesh;
                    if (!mc.bounds.IntersectRay(unityRay, out float bd) || bd > closest) continue;
                    if (mc.Raycast(unityRay, out RaycastHit rh, closest))
                    {
                        closest = rh.distance;
                        closestHit = rh;
                        found = true;
                    }
                }
                if (found)
                {
                    hit = new SpatialHit(
                        true,
                        new Vec3(closestHit.point.x, closestHit.point.y, closestHit.point.z),
                        new Vec3(closestHit.normal.x, closestHit.normal.y, closestHit.normal.z),
                        closestHit.distance);
                    return true;
                }
            }

            return false;
        }

        private bool TryARRaycast(Ray unityRay, float maxDistanceMeters, TrackableType trackables, out SpatialHit hit)
        {
            hit = SpatialHit.None;
            _hits.Clear();
            if (!_raycastManager.Raycast(unityRay, _hits, trackables))
                return false;

            float bestDist = maxDistanceMeters;
            bool found = false;
            ARRaycastHit best = default;
            for (int i = 0; i < _hits.Count; i++)
            {
                float d = _hits[i].distance;
                if (d <= 0.05f || d > bestDist) continue;
                bestDist = d;
                best = _hits[i];
                found = true;
            }

            if (!found)
                return false;

            Vector3 pos = best.pose.position;
            Vector3 normal = best.pose.up;
            hit = new SpatialHit(true, new Vec3(pos.x, pos.y, pos.z), new Vec3(normal.x, normal.y, normal.z), bestDist);
            return true;
        }
    }

    /// <summary>
    /// Samples a compact 3x3 hardware depth grid via ISpatialRaycastPort.
    /// </summary>
    public sealed class SpatialDepthGridSampler
    {
        private readonly ISpatialRaycastPort _raycaster;

        public SpatialDepthGridSampler(ISpatialRaycastPort raycaster) => _raycaster = raycaster;

        public DepthPatch Sample3x3(
            HeadPose headPose,
            CalibrationOffset calibration,
            float frameAspect,
            float horizontalFovDegOverride = 0f)
        {
            if (_raycaster == null) return null;
            CalibrationOffset cal = calibration ?? CalibrationOffset.Default;
            float hFov = (horizontalFovDegOverride > 10f && horizontalFovDegOverride < 160f)
                ? horizontalFovDegOverride
                : cal.HorizontalFovDeg;
            float vFov = BoxUnprojector.ComputeVerticalFovDeg(hFov, frameAspect);

            var depths = new float[9];
            var confs = new byte[9];
            bool anyHit = false;
            for (int r = 0; r < 3; r++)
            {
                float ny = (r + 0.5f) * (1000f / 3f);
                for (int c = 0; c < 3; c++)
                {
                    float nx = (c + 0.5f) * (1000f / 3f);
                    SpatialRay ray = BoxUnprojector.ComputeNormPointRay(nx, ny, headPose, cal, hFov, vFov);
                    if (_raycaster.TryRaycast(ray, cal.MaxRaycastDistanceMeters, out SpatialHit hit))
                    {
                        depths[r * 3 + c] = hit.DistanceMeters;
                        confs[r * 3 + c] = 255;
                        anyHit = true;
                    }
                }
            }
            return anyHit ? new DepthPatch(3, 3, depths, confs) : null;
        }
    }

    /// <summary>
    /// Loads and saves calibration_offset.json under Application.persistentDataPath.
    /// </summary>
    public sealed class CalibrationOffsetLoader : ICalibrationPort
    {
        private const string FileName = "xr_box_anchoring_calibration.json";

        [Serializable]
        private sealed class CalibrationDto
        {
            public float fov_scale_x = 1.0f;
            public float fov_scale_y = 1.0f;
            public float yaw_offset_deg = 0.0f;
            public float pitch_offset_deg = 0.0f;
            public float default_fallback_depth_m = 0.75f;
            public int min_depth_confidence = 120;
            public float depth_offset_m = 0.0f;
            public float horizontal_fov_deg = 60.0f;
            public float max_raycast_distance_m = 25.0f;
            public float max_box_half_depth_m = 1.5f;
            public int surface_alignment_mode = 0;
        }

        private readonly string _filePath;
        private CalibrationOffset _cached;

        public CalibrationOffsetLoader(string customFilePath = null)
        {
            _filePath = string.IsNullOrWhiteSpace(customFilePath)
                ? Path.Combine(Application.persistentDataPath, FileName)
                : customFilePath;
        }

        public CalibrationOffset Load()
        {
            if (_cached != null) return _cached;
            try
            {
                if (!File.Exists(_filePath))
                {
                    Save(CalibrationOffset.Default);
                    return _cached;
                }
                string json = File.ReadAllText(_filePath);
                var dto = JsonUtility.FromJson<CalibrationDto>(json);
                _cached = dto == null
                    ? CalibrationOffset.Default
                    : new CalibrationOffset(
                        dto.fov_scale_x,
                        dto.fov_scale_y,
                        dto.yaw_offset_deg,
                        dto.pitch_offset_deg,
                        dto.default_fallback_depth_m,
                        dto.min_depth_confidence,
                        dto.depth_offset_m,
                        dto.horizontal_fov_deg,
                        dto.max_raycast_distance_m,
                        dto.max_box_half_depth_m,
                        dto.surface_alignment_mode == (int)SurfaceAlignmentMode.SurfaceFlush
                            ? SurfaceAlignmentMode.SurfaceFlush
                            : SurfaceAlignmentMode.UprightObject);
                return _cached;
            }
            catch
            {
                _cached = CalibrationOffset.Default;
                return _cached;
            }
        }

        public void Save(CalibrationOffset offset)
        {
            CalibrationOffset src = offset ?? CalibrationOffset.Default;
            _cached = src;
            var dto = new CalibrationDto
            {
                fov_scale_x = src.FovScaleX,
                fov_scale_y = src.FovScaleY,
                yaw_offset_deg = src.YawOffsetDeg,
                pitch_offset_deg = src.PitchOffsetDeg,
                default_fallback_depth_m = src.DefaultFallbackDepthM,
                min_depth_confidence = src.MinDepthConfidence,
                depth_offset_m = src.DepthOffsetMeters,
                horizontal_fov_deg = src.HorizontalFovDeg,
                max_raycast_distance_m = src.MaxRaycastDistanceMeters,
                max_box_half_depth_m = src.MaxBoxHalfDepthMeters,
                surface_alignment_mode = (int)src.SurfaceAlignment
            };
            try
            {
                string dir = Path.GetDirectoryName(_filePath);
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                File.WriteAllText(_filePath, JsonUtility.ToJson(dto, true));
            }
            catch { }
        }
    }
}

using System;
using System.Collections.Generic;
using AuraGuide.SpatialAnchoring.Core;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.XR.ARFoundation;

namespace AuraGuide.SpatialAnchoring.ARFoundation
{
    /// <summary>
    /// Manages up to 6 simultaneous per-label ARAnchor roots with child VisualRoots
    /// and safe eviction events.
    /// </summary>
    public sealed class ARFoundationAnchorAdapter : IAnchorPort
    {
        private const int MaxActiveBoxes = 6;

        private sealed class AnchorSlot
        {
            public string Key;
            public GameObject AnchorGo;
            public GameObject VisualRootGo;
            public long LastUpdatedOrder;
        }

        private readonly Dictionary<string, AnchorSlot> _slots = new(StringComparer.OrdinalIgnoreCase);
        private ARAnchorManager _anchorManager;
        private long _updateCounter;

        public WorldBox3D? ActiveBox { get; private set; }
        public string ActiveLabel { get; private set; }

        public event Action<string, Transform, WorldBox3D> BoxPlacedOrUpdated;
        public event Action<string> BoxEvicted;
        public event Action BoxCleared;

        public ARFoundationAnchorAdapter(ARAnchorManager anchorManager = null) => _anchorManager = anchorManager;

        public void PlaceOrUpdateBox(WorldBox3D box, string label, bool recreateAnchor = true)
        {
            string key = string.IsNullOrWhiteSpace(label) ? "__default__" : label.Trim();
            Vector3 pos = new Vector3(box.Center.X, box.Center.Y, box.Center.Z);
            Quaternion rot = new Quaternion(box.Rotation.X, box.Rotation.Y, box.Rotation.Z, box.Rotation.W);

            if (_anchorManager == null)
                _anchorManager = UnityEngine.Object.FindAnyObjectByType<ARAnchorManager>(FindObjectsInactive.Include);

            if (!_slots.TryGetValue(key, out AnchorSlot slot) || slot.AnchorGo == null || slot.VisualRootGo == null)
            {
                EvictOldestIfAtCapacity();
                slot = CreateSlot(key, pos, rot);
                _slots[key] = slot;
            }
            else
            {
                slot.VisualRootGo.transform.SetPositionAndRotation(pos, rot);
            }

            slot.LastUpdatedOrder = ++_updateCounter;
            ActiveBox = box;
            ActiveLabel = key;
            BoxPlacedOrUpdated?.Invoke(key, slot.VisualRootGo.transform, box);
        }

        public void ClearBoxes()
        {
            BoxCleared?.Invoke();
            ActiveBox = null;
            ActiveLabel = null;
            foreach (AnchorSlot slot in _slots.Values)
                DestroySlot(slot);
            _slots.Clear();
        }

        private AnchorSlot CreateSlot(string key, Vector3 pos, Quaternion rot)
        {
            var anchorGo = new GameObject($"XRBoxAnchor_{key}");
            anchorGo.transform.SetPositionAndRotation(pos, rot);

            if (_anchorManager != null && _anchorManager.enabled)
            {
                try { anchorGo.AddComponent<ARAnchor>(); }
                catch (ArgumentException ex)
                {
                    Debug.LogWarning($"[ARFoundationAnchorAdapter] ARAnchor collision for '{key}': {ex.Message}");
                }
            }

            var visualRootGo = new GameObject("VisualRoot");
            visualRootGo.transform.SetParent(anchorGo.transform, false);
            visualRootGo.transform.localPosition = Vector3.zero;
            visualRootGo.transform.localRotation = Quaternion.identity;

            return new AnchorSlot { Key = key, AnchorGo = anchorGo, VisualRootGo = visualRootGo };
        }

        private void EvictOldestIfAtCapacity()
        {
            if (_slots.Count < MaxActiveBoxes) return;
            string oldestKey = null;
            long oldestOrder = long.MaxValue;
            foreach (var kv in _slots)
            {
                if (kv.Value.LastUpdatedOrder < oldestOrder)
                {
                    oldestOrder = kv.Value.LastUpdatedOrder;
                    oldestKey = kv.Key;
                }
            }
            if (oldestKey != null && _slots.TryGetValue(oldestKey, out AnchorSlot evicted))
            {
                BoxEvicted?.Invoke(oldestKey);
                DestroySlot(evicted);
                _slots.Remove(oldestKey);
            }
        }

        private static void DestroySlot(AnchorSlot slot)
        {
            if (slot == null) return;
            if (slot.VisualRootGo != null) UnityEngine.Object.Destroy(slot.VisualRootGo);
            if (slot.AnchorGo != null) UnityEngine.Object.Destroy(slot.AnchorGo);
        }
    }

    /// <summary>
    /// URP-safe 12-bar unlit mesh wireframe bounding box renderer (immune to LineRenderer billboarding quirks).
    /// </summary>
    public sealed class BoxOutlineRenderer : MonoBehaviour
    {
        private static readonly int BaseColorId = Shader.PropertyToID("_BaseColor");
        private static readonly int ColorId = Shader.PropertyToID("_Color");

        [SerializeField] private Material edgeMaterial;
        [SerializeField] private float lineWidth = 0.008f;
        [SerializeField] private bool scaleLineWidthWithBoxSize = true;

        private Transform[] _edges;
        private MeshRenderer[] _edgeRenderers;
        private MaterialPropertyBlock _mpb;
        private Material _runtimeMaterial;

        public void SetBox(Vec3 extents, Color color)
        {
            EnsureEdges();
            float x = Mathf.Max(0.02f, extents.X);
            float y = Mathf.Max(0.02f, extents.Y);
            float z = Mathf.Max(0.02f, extents.Z);
            float maxExtent = Mathf.Max(x, Mathf.Max(y, z));
            float t = scaleLineWidthWithBoxSize
                ? Mathf.Clamp(Mathf.Max(lineWidth, maxExtent * 0.02f), 0.004f, 0.08f)
                : Mathf.Max(0.004f, lineWidth);
            float sx = x * 2f + t, sy = y * 2f + t, sz = z * 2f + t;

            SetEdge(0, new Vector3(0f, -y, -z), new Vector3(sx, t, t));
            SetEdge(1, new Vector3(0f, y, -z), new Vector3(sx, t, t));
            SetEdge(2, new Vector3(0f, -y, z), new Vector3(sx, t, t));
            SetEdge(3, new Vector3(0f, y, z), new Vector3(sx, t, t));
            SetEdge(4, new Vector3(-x, 0f, -z), new Vector3(t, sy, t));
            SetEdge(5, new Vector3(x, 0f, -z), new Vector3(t, sy, t));
            SetEdge(6, new Vector3(-x, 0f, z), new Vector3(t, sy, t));
            SetEdge(7, new Vector3(x, 0f, z), new Vector3(t, sy, t));
            SetEdge(8, new Vector3(-x, -y, 0f), new Vector3(t, t, sz));
            SetEdge(9, new Vector3(x, -y, 0f), new Vector3(t, t, sz));
            SetEdge(10, new Vector3(-x, y, 0f), new Vector3(t, t, sz));
            SetEdge(11, new Vector3(x, y, 0f), new Vector3(t, t, sz));

            _mpb ??= new MaterialPropertyBlock();
            _mpb.SetColor(BaseColorId, color);
            _mpb.SetColor(ColorId, color);
            for (int i = 0; i < 12; i++)
            {
                _edgeRenderers[i].SetPropertyBlock(_mpb);
                _edgeRenderers[i].enabled = true;
            }
        }

        public void Hide()
        {
            if (_edgeRenderers == null) return;
            for (int i = 0; i < _edgeRenderers.Length; i++)
                if (_edgeRenderers[i] != null) _edgeRenderers[i].enabled = false;
        }

        private void SetEdge(int idx, Vector3 pos, Vector3 scale)
        {
            _edges[idx].localPosition = pos;
            _edges[idx].localRotation = Quaternion.identity;
            _edges[idx].localScale = scale;
        }

        private void EnsureEdges()
        {
            if (_edges != null && _edges.Length == 12 && _edges[0] != null) return;

            Material mat = edgeMaterial;
            if (mat == null)
            {
                Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color") ?? Shader.Find("Standard");
                _runtimeMaterial = new Material(shader);
                mat = _runtimeMaterial;
            }

            _edges = new Transform[12];
            _edgeRenderers = new MeshRenderer[12];
            for (int i = 0; i < 12; i++)
            {
                string edgeName = $"Edge_{i}";
                Transform existing = transform.Find(edgeName);
                GameObject bar = existing != null ? existing.gameObject : GameObject.CreatePrimitive(PrimitiveType.Cube);
                if (existing == null)
                {
                    bar.name = edgeName;
                    bar.transform.SetParent(transform, false);
                }
                bar.layer = gameObject.layer;
                Collider col = bar.GetComponent<Collider>();
                if (col != null)
                {
                    if (Application.isPlaying) Destroy(col);
                    else DestroyImmediate(col);
                }
                MeshRenderer mr = bar.GetComponent<MeshRenderer>();
                mr.sharedMaterial = mat;
                mr.shadowCastingMode = ShadowCastingMode.Off;
                mr.receiveShadows = false;
                _edges[i] = bar.transform;
                _edgeRenderers[i] = mr;
            }
        }

        private void OnDestroy()
        {
            if (_runtimeMaterial != null) Destroy(_runtimeMaterial);
        }
    }

    /// <summary>
    /// Drop-in MonoBehaviour facade for LLM-agnostic 2D-to-3D bounding box anchoring.
    /// Wire your camera frames into RecordFrame() and any vision model's 2D boxes into PlaceBox().
    /// </summary>
    public sealed class XRBoxAnchorRig : MonoBehaviour
    {
        [SerializeField] private ARAnchorManager anchorManager;
        [SerializeField] private ARRaycastManager raycastManager;
        [SerializeField] private ARMeshManager meshManager;
        [SerializeField] private Color defaultBoxColor = new Color(0.25f, 0.88f, 0.95f, 1f);
        [SerializeField] private bool renderWireframeOutlines = true;
        [Tooltip("Auto-derive horizontal FOV from Camera.main (recommended for mobile ARCore/ARKit where Camera.main IS the RGB camera). Leave false for headsets with a separately calibrated RGB camera.")]
        [SerializeField] private bool useCameraFov = false;
        [Tooltip("Fall back to TrackableType.FeaturePoint when Depth and PlaneWithinPolygon miss (useful on mobile ARCore/ARKit with ARPointCloudManager).")]
        [SerializeField] private bool enableFeaturePointFallback = true;
        [Tooltip("Maximum raycast distance in meters (raise to 25-50m for large outdoor objects like vehicles/equipment).")]
        [SerializeField] private float maxRaycastDistanceMeters = 25.0f;
        [Tooltip("Maximum half-depth in meters for UprightObject boxes (0.15m for small parts, 1.5-3.0m for large vehicles).")]
        [SerializeField] private float maxBoxHalfDepthMeters = 1.5f;
        [Tooltip("UprightObject = gravity-aligned 3D volume; SurfaceFlush = thin frame aligned to the hit wall/floor normal.")]
        [SerializeField] private SurfaceAlignmentMode surfaceAlignmentMode = SurfaceAlignmentMode.UprightObject;

        private sealed class RigCalibrationPort : ICalibrationPort
        {
            private readonly CalibrationOffsetLoader _inner;
            private readonly XRBoxAnchorRig _rig;

            public RigCalibrationPort(CalibrationOffsetLoader inner, XRBoxAnchorRig rig)
            {
                _inner = inner;
                _rig = rig;
            }

            public CalibrationOffset Load()
            {
                CalibrationOffset c = _inner.Load() ?? CalibrationOffset.Default;
                return new CalibrationOffset(
                    c.FovScaleX,
                    c.FovScaleY,
                    c.YawOffsetDeg,
                    c.PitchOffsetDeg,
                    c.DefaultFallbackDepthM,
                    c.MinDepthConfidence,
                    c.DepthOffsetMeters,
                    c.HorizontalFovDeg,
                    _rig.maxRaycastDistanceMeters,
                    _rig.maxBoxHalfDepthMeters,
                    _rig.surfaceAlignmentMode);
            }

            public void Save(CalibrationOffset offset) => _inner.Save(offset);
        }

        private PoseRingBuffer _poseBuffer;
        private ICalibrationPort _calibrationPort;
        private ARFoundationRaycastAdapter _raycaster;
        private SpatialDepthGridSampler _depthSampler;
        private ARFoundationAnchorAdapter _anchorAdapter;
        private SpatialBoxAnchoringService _service;
        private readonly Dictionary<string, BoxOutlineRenderer> _outlines = new(StringComparer.OrdinalIgnoreCase);
        private Color _pendingColor;

        public bool UseCameraFov
        {
            get => useCameraFov;
            set => useCameraFov = value;
        }

        public float MaxRaycastDistanceMeters
        {
            get => maxRaycastDistanceMeters;
            set => maxRaycastDistanceMeters = Mathf.Max(1f, value);
        }

        public float MaxBoxHalfDepthMeters
        {
            get => maxBoxHalfDepthMeters;
            set => maxBoxHalfDepthMeters = Mathf.Max(0.03f, value);
        }

        public SurfaceAlignmentMode SurfaceAlignment
        {
            get => surfaceAlignmentMode;
            set => surfaceAlignmentMode = value;
        }

        public event Action<string, Transform, WorldBox3D> BoxPlacedOrUpdated;
        public event Action<string> BoxEvicted;
        public event Action BoxCleared;

        private void Awake()
        {
            _poseBuffer = new PoseRingBuffer(32);
            _calibrationPort = new RigCalibrationPort(new CalibrationOffsetLoader(), this);
            _raycaster = new ARFoundationRaycastAdapter(raycastManager, meshManager, enableFeaturePointFallback);
            _depthSampler = new SpatialDepthGridSampler(_raycaster);
            _anchorAdapter = new ARFoundationAnchorAdapter(anchorManager);
            _service = new SpatialBoxAnchoringService(_poseBuffer, _calibrationPort, _anchorAdapter, _raycaster);

            _anchorAdapter.BoxPlacedOrUpdated += HandleBoxPlacedOrUpdated;
            _anchorAdapter.BoxEvicted += HandleBoxEvicted;
            _anchorAdapter.BoxCleared += HandleBoxCleared;
            _pendingColor = defaultBoxColor;
        }

        public string RecordFrame(Camera cam, int frameWidth, int frameHeight, string frameId = null)
        {
            string id = string.IsNullOrEmpty(frameId)
                ? DateTimeOffset.UtcNow.ToUnixTimeMilliseconds().ToString()
                : frameId;
            Camera targetCam = cam != null ? cam : Camera.main;
            Vector3 p = targetCam != null ? targetCam.transform.position : Vector3.zero;
            Quaternion r = targetCam != null ? targetCam.transform.rotation : Quaternion.identity;
            float aspect = frameHeight > 0
                ? (float)frameWidth / frameHeight
                : (targetCam != null ? targetCam.aspect : 0f);
            float hFov = ComputeCameraHorizontalFovDeg(targetCam, aspect);

            _service.RecordFrame(
                id,
                Time.realtimeSinceStartupAsDouble,
                new HeadPose(new Vec3(p.x, p.y, p.z), new Quat(r.x, r.y, r.z, r.w)),
                aspect,
                horizontalFovDeg: hFov);
            return id;
        }

        public string FormatSpatialContext(string frameId, Camera fallbackCam = null)
        {
            double now = Time.realtimeSinceStartupAsDouble;
            HeadPose pose;
            float aspect = 0f;
            float hFovOverride = 0f;
            if (_poseBuffer.TryLookup(frameId, now, 15.0, out PoseFrameEntry entry))
            {
                pose = entry.Pose;
                aspect = entry.FrameAspect;
                hFovOverride = entry.HorizontalFovDeg;
            }
            else
            {
                Camera cam = fallbackCam != null ? fallbackCam : Camera.main;
                Vector3 p = cam != null ? cam.transform.position : Vector3.zero;
                Quaternion r = cam != null ? cam.transform.rotation : Quaternion.identity;
                pose = new HeadPose(new Vec3(p.x, p.y, p.z), new Quat(r.x, r.y, r.z, r.w));
                aspect = cam != null ? cam.aspect : 0f;
                hFovOverride = ComputeCameraHorizontalFovDeg(cam, aspect);
            }

            CalibrationOffset cal = _calibrationPort.Load();
            DepthPatch patch = _depthSampler.Sample3x3(pose, cal, aspect, hFovOverride);
            return SpatialContextFormatter.FormatFrameContext(frameId, pose, patch, cal, _anchorAdapter.ActiveLabel, _anchorAdapter.ActiveBox);
        }

        private float ComputeCameraHorizontalFovDeg(Camera cam, float aspect)
        {
            if (!useCameraFov || cam == null || aspect <= 0.01f)
                return 0f;
            return Camera.VerticalToHorizontalFieldOfView(cam.fieldOfView, aspect);
        }

        public WorldBox3D PlaceBox(string label, Box2D box2D, Color? color = null, string frameId = null)
        {
            _pendingColor = color ?? defaultBoxColor;
            Camera cam = Camera.main;
            Vector3 p = cam != null ? cam.transform.position : Vector3.zero;
            Quaternion r = cam != null ? cam.transform.rotation : Quaternion.identity;
            var fallback = new HeadPose(new Vec3(p.x, p.y, p.z), new Quat(r.x, r.y, r.z, r.w));
            return _service.PlaceBox2D(label, box2D, frameId, fallback, Time.realtimeSinceStartupAsDouble);
        }

        public void ClearAll() => _service?.ClearAll();

        private void HandleBoxPlacedOrUpdated(string label, Transform visualRoot, WorldBox3D box)
        {
            if (renderWireframeOutlines)
            {
                if (!_outlines.TryGetValue(label, out BoxOutlineRenderer outline) || outline == null)
                {
                    var go = new GameObject($"BoxOutline_{label}");
                    outline = go.AddComponent<BoxOutlineRenderer>();
                    _outlines[label] = outline;
                }
                outline.transform.SetParent(visualRoot, false);
                outline.transform.localPosition = Vector3.zero;
                outline.transform.localRotation = Quaternion.identity;
                outline.SetBox(box.Extents, _pendingColor);
            }
            BoxPlacedOrUpdated?.Invoke(label, visualRoot, box);
        }

        private void HandleBoxEvicted(string label)
        {
            if (_outlines.TryGetValue(label, out BoxOutlineRenderer outline) && outline != null)
                Destroy(outline.gameObject);
            _outlines.Remove(label);
            BoxEvicted?.Invoke(label);
        }

        private void HandleBoxCleared()
        {
            foreach (BoxOutlineRenderer outline in _outlines.Values)
                if (outline != null) Destroy(outline.gameObject);
            _outlines.Clear();
            BoxCleared?.Invoke();
        }

        private void OnDestroy()
        {
            if (_anchorAdapter != null)
            {
                _anchorAdapter.BoxPlacedOrUpdated -= HandleBoxPlacedOrUpdated;
                _anchorAdapter.BoxEvicted -= HandleBoxEvicted;
                _anchorAdapter.BoxCleared -= HandleBoxCleared;
                _anchorAdapter.ClearBoxes();
            }
            _raycaster?.Dispose();
        }
    }
}

using System;
using AuraGuide.SpatialAnchoring.ARFoundation;
using AuraGuide.SpatialAnchoring.Core;
using UnityEngine;

namespace AuraGuide.SpatialAnchoring.Samples.OpenAI
{
    /// <summary>
    /// Example bridge connecting OpenAI Vision / Realtime API tool calls to XRBoxAnchorRig.
    /// </summary>
    public sealed class OpenAIBoxAnchorBridge : MonoBehaviour
    {
        [Serializable]
        private sealed class OpenAIBoxPayload
        {
            public string frame_id;
            public string label;
            public float[] box_2d; // [ymin, xmin, ymax, xmax] normalized 0..1000
            public string severity; // optional: "info" | "caution" | "warning"
        }

        [SerializeField] private XRBoxAnchorRig boxAnchorRig;
        [SerializeField] private Color infoColor = new Color(0.25f, 0.88f, 0.95f, 1f);
        [SerializeField] private Color cautionColor = new Color(1.0f, 0.72f, 0.18f, 1f);
        [SerializeField] private Color warningColor = new Color(1.0f, 0.28f, 0.28f, 1f);

        private string _lastFrameId;

        /// <summary>
        /// Call right when capturing a JPEG to send to OpenAI Vision / Realtime API.
        /// Returns a compact [spatial ...] text note you can include in the user/system message.
        /// </summary>
        public string OnBeforeSendFrameToOpenAI(int frameWidth, int frameHeight, out string frameId)
        {
            frameId = boxAnchorRig.RecordFrame(Camera.main, frameWidth, frameHeight);
            _lastFrameId = frameId;
            return boxAnchorRig.FormatSpatialContext(frameId);
        }

        /// <summary>
        /// Call when OpenAI returns a function/tool call JSON payload containing label + box_2d.
        /// </summary>
        public bool OnOpenAIToolCall(string argsJson)
        {
            if (boxAnchorRig == null || string.IsNullOrWhiteSpace(argsJson))
                return false;

            var dto = JsonUtility.FromJson<OpenAIBoxPayload>(argsJson);
            if (dto == null || dto.box_2d == null || dto.box_2d.Length < 4)
                return false;

            Color col = (dto.severity ?? string.Empty).ToLowerInvariant() switch
            {
                "warning" => warningColor,
                "caution" => cautionColor,
                _ => infoColor
            };

            string fid = string.IsNullOrEmpty(dto.frame_id) ? _lastFrameId : dto.frame_id;
            Box2D box = Box2D.FromNormalized1000(dto.box_2d[0], dto.box_2d[1], dto.box_2d[2], dto.box_2d[3]);
            boxAnchorRig.PlaceBox(dto.label, box, col, fid);
            return true;
        }

        public void OnClearOverlay() => boxAnchorRig?.ClearAll();
    }
}

# OpenVINO Armor Model Alignment Guide

This package currently supports the RobotDetectionModel-style output used by `0526.onnx` and `0708.onnx`.

## 1. Confirm Model IO

Before changing code, inspect the model:

```bash
source /opt/intel/openvino_2024.3.0/setupvars.sh
python3 - <<'PY'
from openvino import Core
model_path = "install/armor_detector_openvino/share/armor_detector_openvino/model/0526.onnx"
model = Core().read_model(model_path)
for i, inp in enumerate(model.inputs):
    print("input", i, inp.get_any_name(), inp.get_element_type(), inp.get_partial_shape())
for i, out in enumerate(model.outputs):
    print("output", i, out.get_any_name(), out.get_element_type(), out.get_partial_shape())
PY
```

Expected RobotDetectionModel layout:

```text
input:  [1,3,640,640]
output: [1,25200,22]
```

## 2. Align Input Preprocessing

The reference model expects camera images as BGR bytes and lets OpenVINO preprocess them:

```text
u8 NHWC BGR -> f32 RGB -> scale 255 -> model NCHW
```

Required code alignment:

- `init()` configures `PrePostProcessor` with `u8`, `NHWC`, `BGR`.
- The ROS image callback requests `bgr8` from `cv_bridge`.
- `processFrame()` feeds an `ov::Tensor` shaped `{1, INPUT_H, INPUT_W, 3}`.
- Do not use `blobFromImage()` in this mode.

If you choose to use `blobFromImage()` instead, change `init()` to `f32/NCHW` and remove OpenVINO color/layout preprocessing. Do not mix both styles.

## 3. Align Resize Policy

The reference code uses direct resize, not letterbox. For this model family:

- Resize the camera image to `640x640`.
- Keep a simple scale matrix to map output points back to the original image.
- Do not use grid/stride offsets to decode keypoints.

If a future model is trained with letterbox preprocessing, both preprocessing and coordinate restoration must be changed together.

## 4. Align Output Decoding

RobotDetectionModel output columns are:

```text
0..7   four keypoints, order TL, BL, BR, TR
8      confidence logit
9..12  color logits: red, blue, none/gray, purple
13..21 number logits: G, 1, 2, 3, 4, 5, O, Bs, Bb
```

Required decoding rules:

- Loop over `output_buffer.rows`, not `grid_strides_.size()`.
- Use keypoints directly from columns `0..7`.
- Apply `sigmoid()` to column `8` before confidence filtering.
- Use `argmax(9..12)` for color.
- Use `argmax(13..22)` for number.
- Map model color IDs to package enum explicitly:
  - `0 -> RED`
  - `1 -> BLUE`
  - `2 -> NONE`
  - `3 -> PURPLE`

## 5. Align Class Tables

The model has 9 number classes:

```text
G, 1, 2, 3, 4, 5, O, Bs, Bb
```

The package enum and name table must contain all 9 entries. If downstream code does not distinguish `Bs` and `Bb`, map both deliberately and document it.

Large armor logic should include:

```text
1, Bs, Bb
```

## 6. Align NMS

Reference behavior uses OpenCV NMS:

```cpp
cv::dnn::NMSBoxes(boxes, scores, conf_threshold, nms_threshold, indices);
```

Use boxes built from decoded keypoints. Keep the score definition consistent. This package currently uses number score for NMS ranking and object confidence for `obj.prob`.

## 7. Keep Runtime Errors Visible

Do not swallow inference exceptions silently. Print `e.what()` in the inference loop. Silent catches make shape/layout mistakes look like "no detections".

## 8. Minimal Verification Flow

After every model alignment change:

```bash
OpenVINO_DIR="/opt/intel/openvino_2024.3.0/runtime/cmake" \
  colcon build --packages-select armor_detector_openvino

source /opt/intel/openvino_2024.3.0/setupvars.sh
source install/setup.bash
ros2 run armor_detector_openvino armor_detector_openvino_node \
  --ros-args \
  --params-file install/armor_detector_openvino/share/armor_detector_openvino/config/armor_detector.yaml
```

Check these in order:

- Node reaches `Initializing finished.`
- Camera FPS is printed.
- No `[OpenVINO] inference loop error` appears.
- `/detector/armors` has a publisher and messages.
- `/detector/debug_img` appears when `debug_mode: true`.

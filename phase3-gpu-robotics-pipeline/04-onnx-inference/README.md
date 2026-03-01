# 04 – ONNX Inference on AMD GPU

> **Week 4 | Estimated time: 12-15 hours**  
> **Goal:** Run neural network models on AMD GPU using MIGraphX and ONNX Runtime.

---

## ONNX: The Universal Model Format

```
PyTorch Model  ──→  .onnx  ──→  MIGraphX (AMD GPU)
TensorFlow     ──→  .onnx  ──→  ONNX Runtime + ROCm EP
JAX            ──→  .onnx  ──→  Any hardware!

ONNX = Open Neural Network Exchange
A hardware-independent model format
```

### Export a PyTorch Model to ONNX

```python
#!/usr/bin/env python3
"""
export_model.py — Export a PyTorch model to ONNX format
"""

import torch
import torchvision.models as models

# Load pretrained model
model = models.mobilenet_v2(weights=models.MobileNet_V2_Weights.DEFAULT)
model.eval()

# Create dummy input (batch=1, channels=3, height=224, width=224)
dummy_input = torch.randn(1, 3, 224, 224)

# Export to ONNX
torch.onnx.export(
    model,
    dummy_input,
    "mobilenet_v2.onnx",
    input_names=["input"],
    output_names=["output"],
    dynamic_axes={
        "input": {0: "batch_size"},
        "output": {0: "batch_size"},
    },
    opset_version=17,
)
print("Exported mobilenet_v2.onnx")
```

---

## Method 1: MIGraphX (AMD's Optimized Inference Engine)

```
MIGraphX Pipeline:
  .onnx → Parse → Optimize → Compile → Run on GPU

Optimizations:
  - Operator fusion (Conv + BN + ReLU → single kernel)
  - Memory planning (minimize allocations)
  - Quantization support (FP16, INT8)
  - AMD GPU-specific optimizations
```

### `migraphx_inference.cpp`

```cpp
/*
 * migraphx_inference.cpp — Run ONNX model with MIGraphX
 *
 * MIGraphX is AMD's optimized inference engine.
 * It automatically fuses operations and optimizes for AMD GPUs.
 *
 * Compile:
 *   g++ migraphx_inference.cpp -o migraphx_inference \
 *       -I/opt/rocm/include -L/opt/rocm/lib \
 *       -lmigraphx -lmigraphx_gpu -lmigraphx_onnx
 */

#include <migraphx/migraphx.h>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <chrono>
#include <fstream>

int main(int argc, char *argv[])
{
    const char *model_path = (argc > 1) ? argv[1] : "mobilenet_v2.onnx";

    printf("MIGraphX Inference Demo\n");
    printf("Model: %s\n\n", model_path);

    // 1. Parse ONNX model
    migraphx_program_t program;
    migraphx_onnx_options_t onnx_options;
    migraphx_onnx_options_create(&onnx_options);

    printf("Parsing ONNX model...\n");
    migraphx_parse_onnx(&program, model_path, onnx_options);
    migraphx_onnx_options_destroy(onnx_options);

    // 2. Compile for AMD GPU
    migraphx_compile_options_t compile_options;
    migraphx_compile_options_create(&compile_options);

    migraphx_target_t target;
    migraphx_target_create(&target, "gpu");

    printf("Compiling for GPU...\n");
    auto comp_start = std::chrono::high_resolution_clock::now();
    migraphx_program_compile(program, target, compile_options);
    auto comp_end = std::chrono::high_resolution_clock::now();
    double comp_ms = std::chrono::duration<double, std::milli>(
        comp_end - comp_start).count();
    printf("Compilation time: %.1f ms\n\n", comp_ms);

    migraphx_target_destroy(target);
    migraphx_compile_options_destroy(compile_options);

    // 3. Get input shape
    migraphx_program_parameters_t params;
    migraphx_program_get_parameter_shapes(program, &params);

    size_t num_params;
    migraphx_program_parameters_size(params, &num_params);
    printf("Model has %zu parameters\n", num_params);

    // 4. Create input tensor (1, 3, 224, 224)
    size_t input_size = 1 * 3 * 224 * 224;
    std::vector<float> input_data(input_size);

    // Fill with test data (normally: preprocessed camera frame)
    for (size_t i = 0; i < input_size; i++) {
        input_data[i] = ((float)(i % 256) / 255.0f - 0.485f) / 0.229f;
    }

    // 5. Run inference
    printf("\nRunning inference...\n");

    // Warmup
    for (int i = 0; i < 5; i++) {
        migraphx_program_parameters_t args;
        migraphx_program_parameters_create(&args);

        // Create argument shape and data
        size_t lens[] = {1, 3, 224, 224};
        size_t strides[] = {3*224*224, 224*224, 224, 1};
        migraphx_shape_t shape;
        migraphx_shape_create_with_strides(&shape, migraphx_shape_float_type,
                               lens, 4, strides, 4);

        migraphx_argument_t arg;
        migraphx_argument_create(&arg, shape, input_data.data());

        const char *name = "input";
        migraphx_program_parameters_add(args, name, arg);

        migraphx_arguments_t results;
        migraphx_program_run(program, args, &results);

        migraphx_argument_destroy(arg);
        migraphx_shape_destroy(shape);
        migraphx_program_parameters_destroy(args);
        migraphx_arguments_destroy(results);
    }

    // Benchmark
    const int ITERATIONS = 100;
    auto start = std::chrono::high_resolution_clock::now();

    for (int i = 0; i < ITERATIONS; i++) {
        migraphx_program_parameters_t args;
        migraphx_program_parameters_create(&args);

        size_t lens[] = {1, 3, 224, 224};
        size_t strides[] = {3*224*224, 224*224, 224, 1};
        migraphx_shape_t shape;
        migraphx_shape_create_with_strides(&shape, migraphx_shape_float_type,
                               lens, 4, strides, 4);

        migraphx_argument_t arg;
        migraphx_argument_create(&arg, shape, input_data.data());

        const char *name = "input";
        migraphx_program_parameters_add(args, name, arg);

        migraphx_arguments_t results;
        migraphx_program_run(program, args, &results);

        migraphx_argument_destroy(arg);
        migraphx_shape_destroy(shape);
        migraphx_program_parameters_destroy(args);
        migraphx_arguments_destroy(results);
    }

    auto end = std::chrono::high_resolution_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(
        end - start).count();

    printf("\nResults (%d iterations):\n", ITERATIONS);
    printf("  Total:   %.1f ms\n", total_ms);
    printf("  Average: %.2f ms/inference\n", total_ms / ITERATIONS);
    printf("  Throughput: %.0f fps\n", ITERATIONS / (total_ms / 1000.0));

    migraphx_program_destroy(program);
    return 0;
}
```

---

## Method 2: ONNX Runtime with ROCm

### `onnxrt_inference.py`

```python
#!/usr/bin/env python3
"""
onnxrt_inference.py — Run ONNX model with ONNX Runtime + ROCm EP

ONNX Runtime supports multiple backends:
  - CPU (default)
  - ROCm (AMD GPU)
  - CUDA (NVIDIA GPU)
  - TensorRT, OpenVINO, etc.
"""

import onnxruntime as ort
import numpy as np
import time


def check_providers():
    """Show available execution providers."""
    providers = ort.get_available_providers()
    print("Available providers:")
    for p in providers:
        print(f"  - {p}")
    return providers


def run_inference(model_path: str, use_gpu: bool = True):
    """Run inference and benchmark."""

    # Select provider
    if use_gpu:
        providers = ['ROCMExecutionProvider', 'CPUExecutionProvider']
    else:
        providers = ['CPUExecutionProvider']

    # Create session
    print(f"\nLoading model: {model_path}")
    print(f"Providers: {providers}")

    sess_options = ort.SessionOptions()
    sess_options.graph_optimization_level = \
        ort.GraphOptimizationLevel.ORT_ENABLE_ALL

    session = ort.InferenceSession(
        model_path, sess_options, providers=providers)

    # Print actual provider being used
    actual = session.get_providers()
    print(f"Active provider: {actual[0]}")

    # Get model info
    input_info = session.get_inputs()[0]
    output_info = session.get_outputs()[0]
    print(f"Input:  {input_info.name} {input_info.shape} {input_info.type}")
    print(f"Output: {output_info.name} {output_info.shape}")

    # Create input data (batch=1, channels=3, height=224, width=224)
    input_shape = [1, 3, 224, 224]
    input_data = np.random.randn(*input_shape).astype(np.float32)

    # Normalize like ImageNet
    mean = np.array([0.485, 0.456, 0.406]).reshape(1, 3, 1, 1)
    std = np.array([0.229, 0.224, 0.225]).reshape(1, 3, 1, 1)
    input_data = (input_data - mean) / std
    input_data = input_data.astype(np.float32)

    # Warmup
    print("\nWarming up...")
    for _ in range(10):
        session.run(None, {input_info.name: input_data})

    # Benchmark
    iterations = 100
    print(f"Benchmarking ({iterations} iterations)...")

    latencies = []
    for _ in range(iterations):
        start = time.perf_counter()
        output = session.run(None, {input_info.name: input_data})
        end = time.perf_counter()
        latencies.append((end - start) * 1000)  # ms

    latencies = np.array(latencies)
    print(f"\nResults:")
    print(f"  Average: {latencies.mean():.2f} ms")
    print(f"  Median:  {np.median(latencies):.2f} ms")
    print(f"  P99:     {np.percentile(latencies, 99):.2f} ms")
    print(f"  Min:     {latencies.min():.2f} ms")
    print(f"  Max:     {latencies.max():.2f} ms")
    print(f"  Throughput: {1000 / latencies.mean():.0f} fps")

    # Show top-5 predictions
    logits = output[0][0]
    top5_idx = np.argsort(logits)[-5:][::-1]
    print(f"\nTop-5 predictions (class indices):")
    for i, idx in enumerate(top5_idx):
        print(f"  {i+1}. Class {idx}: {logits[idx]:.4f}")

    return session


def compare_cpu_vs_gpu(model_path: str):
    """Compare CPU vs GPU inference speed."""
    print("=" * 60)
    print("CPU vs GPU Comparison")
    print("=" * 60)

    print("\n--- CPU ---")
    run_inference(model_path, use_gpu=False)

    print("\n--- GPU (ROCm) ---")
    run_inference(model_path, use_gpu=True)


if __name__ == "__main__":
    import sys
    model = sys.argv[1] if len(sys.argv) > 1 else "mobilenet_v2.onnx"

    check_providers()
    compare_cpu_vs_gpu(model)
```

---

## Complete Pipeline: Camera → GPU Preprocessing → Inference

### `full_pipeline.py`

```python
#!/usr/bin/env python3
"""
full_pipeline.py — End-to-end GPU pipeline

Camera → GPU Preprocess → ONNX Inference → Results

In production, preprocessing would be HIP kernels (see 03-camera-pipeline).
Here we use numpy for simplicity on the inference side.
"""

import onnxruntime as ort
import numpy as np
import time


class RobotPerceptionPipeline:
    """Complete perception pipeline for a robot."""

    IMAGENET_CLASSES = {
        0: "background", 1: "person", 2: "bicycle", 3: "car",
        # ... (in real code, load from a file)
    }

    def __init__(self, model_path: str, input_size: int = 224):
        self.input_size = input_size

        # Initialize ONNX Runtime
        providers = ['ROCMExecutionProvider', 'CPUExecutionProvider']
        self.session = ort.InferenceSession(model_path, providers=providers)

        self.input_name = self.session.get_inputs()[0].name
        self.active_provider = self.session.get_providers()[0]

        print(f"Pipeline initialized: {self.active_provider}")
        print(f"Input size: {input_size}×{input_size}")

        # ImageNet normalization
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        self.std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

        # Performance tracking
        self.frame_count = 0
        self.total_preprocess_ms = 0
        self.total_inference_ms = 0

    def preprocess(self, image: np.ndarray) -> np.ndarray:
        """
        Preprocess image for inference.

        Input: HWC uint8 BGR/RGB image (any size)
        Output: NCHW float32 normalized tensor (1, 3, 224, 224)
        """
        h, w = image.shape[:2]

        # Resize (center crop + resize)
        # Simple nearest-neighbor for demo; use bilinear in production
        scale = self.input_size / min(h, w)
        new_h, new_w = int(h * scale), int(w * scale)

        # Resize using numpy (in production: GPU kernel)
        resized = np.zeros((new_h, new_w, 3), dtype=np.uint8)
        for y in range(new_h):
            for x in range(new_w):
                src_y = int(y / scale)
                src_x = int(x / scale)
                resized[y, x] = image[min(src_y, h-1), min(src_x, w-1)]

        # Center crop
        cy = (new_h - self.input_size) // 2
        cx = (new_w - self.input_size) // 2
        cropped = resized[cy:cy+self.input_size, cx:cx+self.input_size]

        # Normalize: uint8 [0,255] → float32 [0,1] → standardize
        tensor = cropped.astype(np.float32) / 255.0
        tensor = (tensor - self.mean) / self.std

        # HWC → CHW → NCHW
        tensor = tensor.transpose(2, 0, 1)  # CHW
        tensor = tensor[np.newaxis, ...]     # NCHW

        return tensor

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """Run inference on preprocessed tensor."""
        output = self.session.run(None, {self.input_name: tensor})
        return output[0]

    def process_frame(self, image: np.ndarray) -> dict:
        """Full pipeline: preprocess + infer + postprocess."""
        # Preprocess
        t0 = time.perf_counter()
        tensor = self.preprocess(image)
        t1 = time.perf_counter()

        # Infer
        logits = self.infer(tensor)
        t2 = time.perf_counter()

        preprocess_ms = (t1 - t0) * 1000
        inference_ms = (t2 - t1) * 1000

        self.frame_count += 1
        self.total_preprocess_ms += preprocess_ms
        self.total_inference_ms += inference_ms

        # Postprocess: get top prediction
        top_idx = np.argmax(logits[0])
        confidence = float(np.exp(logits[0][top_idx]) /
                          np.sum(np.exp(logits[0])))

        return {
            "class_id": int(top_idx),
            "confidence": confidence,
            "preprocess_ms": preprocess_ms,
            "inference_ms": inference_ms,
            "total_ms": preprocess_ms + inference_ms,
        }

    def get_stats(self) -> dict:
        """Get average performance statistics."""
        if self.frame_count == 0:
            return {}
        return {
            "frames": self.frame_count,
            "avg_preprocess_ms": self.total_preprocess_ms / self.frame_count,
            "avg_inference_ms": self.total_inference_ms / self.frame_count,
            "avg_total_ms": (self.total_preprocess_ms +
                            self.total_inference_ms) / self.frame_count,
            "avg_fps": self.frame_count / (
                (self.total_preprocess_ms + self.total_inference_ms) / 1000),
        }


if __name__ == "__main__":
    import sys
    model = sys.argv[1] if len(sys.argv) > 1 else "mobilenet_v2.onnx"

    pipeline = RobotPerceptionPipeline(model)

    # Simulate camera frames
    print("\nProcessing 100 simulated frames...")
    for i in range(100):
        # Simulated 640×480 RGB image
        frame = np.random.randint(0, 256, (480, 640, 3), dtype=np.uint8)
        result = pipeline.process_frame(frame)

        if (i + 1) % 25 == 0:
            print(f"  Frame {i+1}: class={result['class_id']}, "
                  f"conf={result['confidence']:.3f}, "
                  f"total={result['total_ms']:.1f}ms")

    stats = pipeline.get_stats()
    print(f"\nPerformance Summary:")
    print(f"  Frames:         {stats['frames']}")
    print(f"  Preprocess:     {stats['avg_preprocess_ms']:.2f} ms")
    print(f"  Inference:      {stats['avg_inference_ms']:.2f} ms")
    print(f"  Total:          {stats['avg_total_ms']:.2f} ms")
    print(f"  Throughput:     {stats['avg_fps']:.1f} fps")
```

---

## Exercises

### Exercise 1: Model Zoo
Download and benchmark these models from ONNX Model Zoo:
- MobileNetV2 (classification)
- YOLOv8n (detection)
- ResNet50 (classification)
Compare FPS on CPU vs GPU.

### Exercise 2: FP16 Quantization
Convert a model to FP16 and compare:
- Inference speed
- Accuracy
- Memory usage

### Exercise 3: Batch Inference
Run inference with batch sizes 1, 2, 4, 8, 16.
Plot throughput vs batch size. Find the optimal batch size.

---

## What's Next

Optimize your GPU code for maximum performance:

👉 **[05 – Optimization](../05-optimization/)**

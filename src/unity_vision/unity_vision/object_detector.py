"""ROS 2 image adapter for the single-class rev02 liquid box detector.

Runs on a TensorRT engine, not TensorFlow directly - the Jetson has no
TensorFlow runtime, only TensorRT (2026-09-08). The engine is built once
per target device from the ONNX export
(unity_vision/models/liquid_rev02_20260907/liquid_detector_rev02_finetuned.onnx)
with `trtexec --onnx=... --saveEngine=...` run ON that device - a TensorRT
engine built on one GPU/TensorRT version does not run on another, so this
node does not build the engine itself, only loads an existing `.engine`
file (model_path parameter).

The model is loaded lazily when the node starts. Importing this module does
not load TensorRT, CUDA, a camera or model weights.
"""

import time
from datetime import datetime, timezone
from pathlib import Path

import cv2

from cv_bridge import CvBridge

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image

from unity_vision.liquid_detector_core import decode_grid, pixel_box

from vision_msgs.msg import (
    Detection2D, Detection2DArray, ObjectHypothesisWithPose,
)


IMPLEMENTATION_STATUS = 'implemented_mock_tested'


def _required(node, name, parameter_type):
    node.declare_parameter(name, parameter_type)
    value = node.get_parameter(name).value
    if value is None or value == '':
        raise RuntimeError(f'required parameter {name!r} was not set')
    return value


class ObjectDetector(Node):
    """Preserve image headers while producing standard 2D detections."""

    def __init__(self, **kwargs):
        """Load required parameters, the engine and ROS endpoints."""
        super().__init__('unity_object_detector', **kwargs)
        model_path = Path(_required(
            self, 'model_path', rclpy.Parameter.Type.STRING)).resolve()
        if not model_path.is_file() or model_path.suffix != '.engine':
            raise RuntimeError(
                f'TensorRT .engine file does not exist: {model_path}')
        self._score_threshold = float(_required(
            self, 'score_threshold', rclpy.Parameter.Type.DOUBLE))
        self._nms_iou = float(_required(
            self, 'nms_iou', rclpy.Parameter.Type.DOUBLE))
        max_rate = float(_required(
            self, 'max_inference_hz', rclpy.Parameter.Type.DOUBLE))
        if max_rate <= 0:
            raise RuntimeError('max_inference_hz must be positive')
        self._minimum_period = 1 / max_rate
        self._last_started = None
        self._capture_dir = self.declare_parameter('capture_dir', '').value or None
        self._capture_min_interval_sec = float(self.declare_parameter(
            'capture_min_interval_sec', 2.0).value)
        self._last_captured = None
        self._bridge = CvBridge()
        try:
            import tensorrt as trt
            from cuda.bindings import runtime as cudart
        except ImportError as exc:
            raise RuntimeError(
                'TensorRT inference runtime is not installed') from exc
        self._cudart = cudart
        logger = trt.Logger(trt.Logger.WARNING)
        runtime = trt.Runtime(logger)
        self._engine = runtime.deserialize_cuda_engine(model_path.read_bytes())
        if self._engine is None:
            raise RuntimeError(f'failed to deserialize engine: {model_path}')
        self._context = self._engine.create_execution_context()
        names = [self._engine.get_tensor_name(i)
                for i in range(self._engine.num_io_tensors)]
        if len(names) != 2:
            raise RuntimeError(
                f'expected exactly one input and one output tensor, got {names}')
        self._input_name, self._output_name = names
        input_shape = tuple(self._engine.get_tensor_shape(self._input_name))
        output_shape = tuple(self._engine.get_tensor_shape(self._output_name))
        if input_shape != (1, 224, 224, 3) or output_shape != (1, 7, 7, 5):
            raise RuntimeError(
                'engine must use input (1,224,224,3) and output (1,7,7,5), '
                f'got input={input_shape} output={output_shape}')
        self._host_input = np.empty((1, 224, 224, 3), dtype=np.float32)
        self._host_output = np.empty((1, 7, 7, 5), dtype=np.float32)
        err, self._device_input = cudart.cudaMalloc(self._host_input.nbytes)
        self._check(err)
        err, self._device_output = cudart.cudaMalloc(self._host_output.nbytes)
        self._check(err)
        err, self._stream = cudart.cudaStreamCreate()
        self._check(err)
        self._context.set_tensor_address(self._input_name, self._device_input)
        self._context.set_tensor_address(self._output_name, self._device_output)
        self._detections = self.create_publisher(
            Detection2DArray, '/unity/detections', 1)
        self._annotated = self.create_publisher(
            Image, '/unity/detection_image', 1)
        self.create_subscription(
            Image, '/camera/color/image_raw', self._on_image,
            qos_profile_sensor_data)

    def _check(self, err):
        if err != self._cudart.cudaError_t.cudaSuccess:
            raise RuntimeError(f'CUDA error: {err}')

    def _infer(self, image):
        """image: HxWx3 float32, RGB, 0..1, already resized to 224x224."""
        cudart = self._cudart
        np.copyto(self._host_input[0], image)
        self._check(cudart.cudaMemcpyAsync(
            self._device_input, self._host_input.ctypes.data,
            self._host_input.nbytes,
            cudart.cudaMemcpyKind.cudaMemcpyHostToDevice, self._stream)[0])
        if not self._context.execute_async_v3(stream_handle=self._stream):
            raise RuntimeError('TensorRT execute_async_v3 failed')
        self._check(cudart.cudaMemcpyAsync(
            self._host_output.ctypes.data, self._device_output,
            self._host_output.nbytes,
            cudart.cudaMemcpyKind.cudaMemcpyDeviceToHost, self._stream)[0])
        self._check(cudart.cudaStreamSynchronize(self._stream)[0])
        return self._host_output[0].copy()

    def _on_image(self, message):
        started = time.monotonic()
        if (self._last_started is not None
                and started - self._last_started < self._minimum_period):
            return
        self._last_started = started
        try:
            rgb = self._bridge.imgmsg_to_cv2(message, 'rgb8')
            resized = cv2.resize(rgb, (224, 224),
                                 interpolation=cv2.INTER_LINEAR)
            image = resized.astype(np.float32) / 255.0
            output = self._infer(image)
            boxes = decode_grid(
                output, score_threshold=self._score_threshold,
                nms_iou=self._nms_iou)
            array = Detection2DArray(header=message.header)
            annotated = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            capture_original = (annotated.copy()
                                if self._capture_dir is not None else None)
            height, width = rgb.shape[:2]
            for box in boxes:
                center_x, center_y, size_x, size_y = pixel_box(
                    box, width=width, height=height)
                result = ObjectHypothesisWithPose()
                result.hypothesis.class_id = 'liquid'
                result.hypothesis.score = box.score
                detection = Detection2D(header=message.header,
                                        results=[result], id='')
                detection.bbox.center.position.x = center_x
                detection.bbox.center.position.y = center_y
                detection.bbox.size_x = size_x
                detection.bbox.size_y = size_y
                array.detections.append(detection)
                x1, y1 = int(box.xmin * width), int(box.ymin * height)
                x2, y2 = int(box.xmax * width), int(box.ymax * height)
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(annotated, f'liquid {box.score:.2f}', (x1, y1),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            annotated_message = self._bridge.cv2_to_imgmsg(
                annotated, encoding='bgr8')
            annotated_message.header = message.header
            self._detections.publish(array)
            self._annotated.publish(annotated_message)
            if boxes and self._capture_dir is not None:
                self._maybe_capture(capture_original, annotated)
        except Exception as exc:  # noqa: B902 - report frame and continue
            self.get_logger().error(f'liquid inference failed: {exc}')

    def _maybe_capture(self, original_bgr, annotated_bgr):
        now = time.monotonic()
        if (self._last_captured is not None
                and now - self._last_captured < self._capture_min_interval_sec):
            return
        self._last_captured = now
        stamp = datetime.now(timezone.utc)
        directory = (Path(self._capture_dir) / stamp.strftime('%Y-%m-%d')
                    / stamp.strftime('%H-%M-%S-%f'))
        try:
            directory.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(directory / 'original.jpg'), original_bgr)
            cv2.imwrite(str(directory / 'annotated.jpg'), annotated_bgr)
        except OSError as exc:
            self.get_logger().error(f'failed to save capture: {exc}')

    def destroy_node(self):
        cudart = getattr(self, '_cudart', None)
        if cudart is not None:
            cudart.cudaFree(self._device_input)
            cudart.cudaFree(self._device_output)
            cudart.cudaStreamDestroy(self._stream)
        return super().destroy_node()


def main(args=None):
    """Start the ROS 2 liquid detector adapter."""
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

"""CUDA configuration shared by isolated ONNX workers, never imported by ROS."""
import os
import sys


def prepare_cuda(ort):
    if ('CUDAExecutionProvider' not in ort.get_available_providers()
            or os.environ.get('CUDA_VISIBLE_DEVICES', 'all').strip() in ('', '-1')):
        return False
    try:
        if hasattr(ort, 'preload_dlls'):
            # Prefer libraries installed with this worker, without importing torch.
            ort.preload_dlls(directory='')
    except (ImportError, OSError, RuntimeError) as exc:
        print('CUDA preload failed:', exc, file=sys.stderr)
        return False
    return True


def cuda_provider():
    # Keep FP32 precision on Ampere and newer hardware. Avoid long first-run
    # convolution searches when the wrist camera requests one frame at a time.
    return 'CUDAExecutionProvider', {'use_tf32': '0', 'cudnn_conv_algo_search': 'HEURISTIC'}

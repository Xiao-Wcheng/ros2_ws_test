"""One inference session per worker. Local pipes only. Invoked by Studio, not a ROS node."""
import base64
from io import BytesIO
import json
import os
from pathlib import Path
import sys
import time


def infer(detector, payload, params):
    import numpy as np
    from PIL import Image, ImageOps

    try:
        with Image.open(BytesIO(payload), formats=('JPEG', 'PNG')) as original:
            if original.width * original.height > 12_000_000 or getattr(original, 'is_animated', False):
                raise ValueError
            picture = ImageOps.exif_transpose(original).convert('RGB')
            mime = original.format.lower()
            if original.getexif().get(274, 1) != 1 or original.mode == 'CMYK':
                # Normalize once, so exported boxes use the displayed orientation.
                out = BytesIO()
                picture.save(out, 'PNG')
                payload, mime = out.getvalue(), 'png'
            rgb = np.asarray(picture)
    except (OSError, SyntaxError, ValueError, Image.DecompressionBombError) as exc:
        raise ValueError('需要有效的单帧 PNG 或 JPEG，最多 1200 万像素') from exc
    start = time.monotonic()
    boxes = detector.detect(rgb, params['conf'], params['iou'])
    elapsed = round((time.monotonic() - start) * 1000, 2)
    result = dict(width=picture.width, height=picture.height, elapsed_ms=elapsed,
                  image=f'data:image/{mime};base64,' + base64.b64encode(payload).decode('ascii'),
                  detections=boxes, device=detector.info['device'])
    if detector.info.get('fallback_reason'):
        result['fallback_reason'] = detector.info['fallback_reason']
    return result


def main():
    # Native runtime messages must never be interpreted as protocol replies.
    out = os.fdopen(os.dup(sys.stdout.fileno()), 'wb')
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    def send(obj):
        out.write(json.dumps(obj, allow_nan=False, separators=(',', ':')).encode() + b'\n')
        out.flush()

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    try:
        from robot_vision.detector import Detector, providers
        detector = Detector(sys.argv[1])
        send(dict(info=detector.info, providers=providers()))
    except ImportError:
        send({'error': '未安装视觉推理依赖，请检查 Studio 专用推理环境', 'status': 503})
        return
    except ValueError as exc:
        send({'error': str(exc)[:240]})
        return
    stream = sys.stdin.buffer
    while line := stream.readline():
        params = json.loads(line)
        image = stream.read(params['size'])
        if len(image) != params['size']:
            return
        try:
            send(infer(detector, image, params))
        except ValueError as exc:
            send({'error': str(exc)[:240]})


if __name__ == '__main__':
    main()

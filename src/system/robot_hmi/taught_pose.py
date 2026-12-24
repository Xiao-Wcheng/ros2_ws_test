"""Record a stationary Abc orientation in Base from Studio-owned arm feedback."""
import json
import os
from pathlib import Path
import tempfile
import time

import pose_capture as pc


def _sources(capture):
    if capture is None:
        raise ValueError('缺少现场姿态配置')
    try:
        publishers, issues = capture._sources(arm_only=True)
    except RuntimeError as error:
        raise ValueError('暂时无法读取机械臂状态，请检查连接') from error
    if issues:
        raise ValueError(issues[0])
    return publishers


def available(capture):
    """Return an empty string when an operator can request a fresh measurement."""
    try:
        _sources(capture)
        with capture.cv:
            now = capture.now()
            if any(k not in capture.latest or not 0 <= now - capture.latest[k] <= pc.MAX_AGE
                   for k in pc.ARM):
                return '等待机械臂 Base / Abc 位姿和工具偏移反馈'
    except ValueError as error:
        return str(error)
    return ''


def _measure(capture):
    publishers = _sources(capture)
    with capture.cv:
        if capture.queues is not None:
            raise ValueError('正在采集，请稍后重试')
        capture.start = capture.now()
        capture.queues = {k: {} for k in pc.ARM}
        tool, offset = capture.queues['tool'], capture.queues['offset']
        deadline = time.monotonic() + 2
        try:
            while True:
                common = sorted(tool.keys() & offset.keys())
                if len(common) >= 2:
                    first, last = common[-2:]
                    now = capture.now()
                    if 0 < last-first <= pc.MAX_ARM_GAP and last <= now <= first+pc.MAX_AGE:
                        before = tool[first], offset[first]
                        after = tool[last], offset[last]
                        break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ValueError('未收到两组同步的机械臂反馈，请检查 Base、Abc 和停稳状态')
                capture.cv.wait(remaining)
        finally:
            capture.queues = None
    # Use the latest measured pose directly, without sampling a camera.
    bg = pc.stationary_pose(capture.cfg, before, after, {'color': last})
    if _sources(capture) != publishers:
        raise ValueError('记录期间机械臂反馈来源发生变化')
    return pc._rotation(bg[:3, :3]).tolist()


def record(capture, path):
    """The caller serializes capture/record and updates its cache after success."""
    path = Path(path)
    if capture is None or path.is_symlink() or not path.is_file():
        raise ValueError('未找到可更新的现场标定文件')
    try:
        cfg = pc._read_site(path)
        if cfg != capture.cfg:
            raise ValueError('现场配置已变化，请重新加载后再记录')
        rotation = _measure(capture)
        updated = dict(cfg, R_taught=rotation, taught_source='recorded')
        f = tempfile.NamedTemporaryFile(dir=path.parent, mode='w', encoding='utf8', delete=False)
        tmp = Path(f.name)
        try:
            with f:
                json.dump(updated, f, ensure_ascii=False, allow_nan=False, indent=2)
                f.write('\n')
                f.flush()
                os.fsync(f.fileno())
            if path.is_symlink() or pc._read_site(path) != cfg:
                raise ValueError('现场配置已变化，未覆盖当前文件')
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
    except (OSError, KeyError, TypeError, OverflowError, json.JSONDecodeError) as error:
        raise ValueError('无法更新现场标定文件，请检查文件内容和读写权限') from error
    return rotation

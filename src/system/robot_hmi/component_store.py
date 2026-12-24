"""Versioned, local RebarPose weight selections. Never modify the approved package."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile


class VisionError(Exception):
    def __init__(self, message, status=400):
        self.status = status
        super().__init__(message)


# Only the four existing inference interfaces are interchangeable.
SLOTS = {
    'two_class': ('找交点并初判', '同时找交点、初判已绑或未绑。与另一检测器合并候选。'
                  'RGB 544 × 960 → candidates [1,11,10710]', 200),
    'single_class': ('仅找交点', '只找交点，不区分绑扎状态。两个检测器处理同一张图，与钢筋层数无关。'
                     'RGB 544 × 960 → candidates [1,9,10710]', 200),
    'local_conv': ('绑扎状态判定', '合并并筛选交点后，逐点查看细节图和周边图，最终判定是否绑扎。'
                   '两种尺度的 160 × 160 RGB 和掩码 → logits [N,2]，依次为未绑、已绑', 200),
    'foundationstereo': ('双目深度', '根据左右红外图估算视差，供后续深度计算和位姿解算使用。'
                         '左右图 480 × 640 → disp [1,1,480,640]，单位为像素', 2048),
}


def check_name(name):
    if (not isinstance(name, str) or not name.lower().endswith('.onnx') or len(name) > 180
            or re.search(r'[/\\\x00-\x1f\x7f\u202a-\u202e\u2066-\u2069]', name)
            or not name[:-5].strip()):
        raise VisionError('请选择单文件 ONNX 模型')


class Components:
    def __init__(self, folder, pipeline, interpreter, validator):
        self.folder = folder.resolve()
        self.index = self.folder / 'weights.json'
        self.pipeline = pipeline
        self.interpreter = interpreter
        self.validator = validator
        manifest = (pipeline.package / 'SHA256SUMS').read_bytes()
        if hashlib.sha256(manifest).hexdigest() != pipeline.key:
            raise ValueError('Invalid RebarPose manifest')
        records = {name: sha for sha, name in (r.split('  ', 1) for r in manifest.decode().splitlines())}
        self.originals = {}
        for key in SLOTS:
            filename = key + '.onnx'
            digest = records.get('models/' + filename, '')
            if not re.fullmatch('[0-9a-f]{64}', digest):
                raise ValueError('Missing RebarPose weight')
            self.originals[key] = dict(name=filename, sha256=digest, size=self.builtin(key).stat().st_size)
        selected = {}
        if self.index.exists():
            saved = json.loads(self.index.read_bytes())
            if not isinstance(saved, dict) or saved.get('base') != pipeline.key:
                raise ValueError('Incompatible RebarPose selection')
            selected = saved.get('selected')
            if not isinstance(selected, dict) or not selected.keys() <= SLOTS.keys():
                raise ValueError('Invalid RebarPose selection')
            for key, entry in selected.items():
                if (not isinstance(entry, dict) or set(entry) != {'name', 'sha256', 'size'}
                        or not isinstance(entry['sha256'], str) or not re.fullmatch('[0-9a-f]{64}', entry['sha256'])
                        or type(entry['size']) is not int or not 0 < entry['size'] <= self.limit(key)):
                    raise ValueError('Invalid RebarPose weight')
                check_name(entry['name'])
        self.publish(selected)

    def builtin(self, key):
        return self.pipeline.package / 'models' / (key + '.onnx')

    def path(self, entry):
        return self.folder / (entry['sha256'] + '.onnx')

    @staticmethod
    def limit(key):
        return SLOTS[key][2] * 1024**2

    def encode(self, selected):
        return json.dumps(dict(base=self.pipeline.key, selected=selected), sort_keys=True).encode()

    def publish(self, selected):
        self.selected = selected
        self.pipeline.overrides = {k: dict(path=str(self.path(v)), sha256=v['sha256'])
                                   for k, v in selected.items()}
        rows = [dict(key=k, label=label, contract=contract, max_bytes=self.limit(k),
                     custom=k in selected, **selected.get(k, self.originals[k]))
                for k, (label, contract, _) in SLOTS.items()]
        self.snapshot = dict(revision=hashlib.sha256(self.encode(selected)).hexdigest(), components=rows)

    def check_revision(self, revision):
        if revision != self.snapshot['revision']:
            raise VisionError('模型权重已切换，请刷新后重试', 409)

    def validate(self, key, candidate):
        try:
            completed = subprocess.run(
                [str(self.interpreter), '-IB', str(self.validator), key, str(candidate), str(self.builtin(key))],
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, timeout=300, check=True)
            data = json.loads(completed.stdout)
        except (subprocess.SubprocessError, OSError, ValueError) as error:
            raise VisionError('权重校验进程失败，未修改当前模型', 503) from error
        if data.get('ok') is not True:
            raise VisionError(data.get('error') or '模型与此组件不兼容')

    def change(self, key, revision, name=None, source=None, size=0):
        self.check_revision(revision)
        if not isinstance(key, str) or key not in SLOTS:
            raise VisionError('未知的 RebarPose 组件')
        if source is not None:
            check_name(name)
            if not 0 < size <= self.limit(key):
                raise VisionError('文件大小超出该组件允许范围')
        self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        previous = self.selected.get(key)
        updated = self.selected.copy()
        updated.pop(key, None)
        with tempfile.TemporaryDirectory(dir=self.folder) as directory:
            candidate = Path(directory) / (key + '.onnx')
            if source is not None:
                digest = hashlib.sha256()
                with candidate.open('xb') as out:
                    remaining = size
                    while remaining:
                        chunk = source.read(min(remaining, 1024**2))
                        if not chunk:
                            raise VisionError('上传中断，原模型保持不变')
                        digest.update(chunk)
                        out.write(chunk)
                        remaining -= len(chunk)
                sha = digest.hexdigest()
                if sha != self.originals[key]['sha256']:
                    self.validate(key, candidate)
                    updated[key] = dict(name=name, sha256=sha, size=size)
            meta = Path(directory) / 'weights.json'
            meta.write_bytes(self.encode(updated))
            destination = self.path(updated[key]) if key in updated else None
            if destination:
                os.replace(candidate, destination)
            try:
                os.replace(meta, self.index)
            except OSError:
                self.discard(destination, self.selected)
                raise
            self.publish(updated)
            if previous:
                self.discard(self.path(previous), updated)
        return previous != updated.get(key)

    def discard(self, path, selected):
        if path and all(path != self.path(v) for v in selected.values()):
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass  # Never report a failed switch after the index has committed.

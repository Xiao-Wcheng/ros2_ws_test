"""Prepare an exported, unbuilt G-Robot tree. Never run on the working tree."""
import json
import re
from pathlib import Path


def sanitize(root):
    """Strip field records from a fresh export, leaving CAD and tests intact."""
    root = Path(root).resolve(strict=True)
    desc = root / 'src/system/robot_description'
    if (any((root / key).exists() for key in ('.git', 'install', 'build')) or
            not (desc / 'urdf/robot.urdf.xacro').is_file()):
        raise ValueError('Expected an unbuilt export without version control')
    tests = desc / 'test'
    docs = root / 'docs/architecture'
    edits = {}

    def read(path):
        if path.resolve(strict=True) != path or path.stat().st_nlink != 1:
            raise ValueError(f'Expected an independent copy of {path.name}')
        return path.read_text(encoding='utf-8')

    def sub(text, pattern, replacement):
        result, count = re.subn(pattern, lambda _: replacement, text, flags=re.M)
        if count != 1:
            raise ValueError(f'Unexpected layout in export for {pattern!r}')
        return result

    # Leave measured records unconfigured. Never supply an identity or synthetic
    # tool as a production default. CAD geometry and the display HOME stay intact.
    cal = desc / 'config/assembly_calibration.yaml'
    fields = read(cal)
    fields = re.sub(r'^( +verified:) .*$', r'\1 false', fields, flags=re.M)
    fields = re.sub(r'^( +(?:xyz_m|rpy_rad|controller_weight_kg|mass_kg|com_m|inertia_kg_m2):) .*$',
                    r'\1 null', fields, flags=re.M)
    if 'arm_tip_to_abc:\n  xyz_m: null\n  rpy_rad: null\n  controller_weight_kg: null' not in fields:
        raise ValueError('Review changed tool calibration schema before exporting')
    edits[cal] = fields

    # Synthetic MDH case, independent of field data. "pendant" is the fixture
    # key also consumed by robot_bringup/test/test_arm_feedback.py.
    sample = tests / 'data/rml63_iii_b.json'
    read(sample)
    edits[sample] = json.dumps({
        'scope': 'Synthetic RML63 III-B MDH example for tests only. No measurements.',
        'tool_fixture': {'xyz_m': [0.01, -0.02, 0.15], 'rpy_rad': [0, 0, 0]},
        'pendant': {'work': 'Base', 'tool': 'Abc', 'joint_deg': [30, -20, -75, 10, -60, 15],
                    'xyz_mm': [-623.264178691121, -423.413538893196, 325.286657199309],
                    'rpy_rad': [-2.84341588149, -0.364129591726, -2.988966103662]}
    }, indent=2) + '\n'

    kin = tests / 'test_rml63_kinematics.py'
    edits[kin] = sub(read(kin), r"^    tool = .*\['arm_tip_to_abc'\]$",
                     "    tool = DATA['tool_fixture']").replace(
        'test_pendant_base_abc_sample', 'test_synthetic_base_abc_sample').replace(
        'rounded pendant values', 'the synthetic MDH reference')
    diag = root / 'tools/diagnostics/rml63_model_check.py'
    if diag.is_file():
        edits[diag] = sub(read(diag), r"^    tool = .*\['arm_tip_to_abc'\]$",
                          "    tool = json.loads((package / 'test/data/rml63_iii_b.json').read_text())['tool_fixture']").replace(
            'recorded pendant sample', 'synthetic MDH sample').replace(
            "'pendant_Base_Abc':", "'synthetic_Base_Abc':")

    # Recomputed from the manufacturer's link moments and the same synthetic
    # angles. Retain the separate zero-pose and stationary-seat checks.
    iner = tests / 'test_rml63_inertials.py'
    edits[iner] = sub(read(iner), r'^    \(np\.deg2rad\(\[.*?[\s\S]*?\]\]\),$', '''    (np.deg2rad([30, -20, -75, 10, -60, 15]),
     [-0.19081832425003, -0.14955798442514, 0.37975539122379],
     [[1.90485522968033, -0.41334034185297, 0.87451041313928],
      [-0.41334034185297, 2.21882421645151, 0.63635205370415],
      [0.87451041313928, 0.63635205370415, 0.91748689010940]]),''').replace(
        "'zero_mdh', 'pendant'", "'zero_mdh', 'synthetic'")
    test = tests / 'test_calibration.py'
    text = sub(read(test), r"^        \('arm_tip_ref', 'abc_tcp', .*$",
               "        ('arm_tip_ref', 'abc_tcp', [0.01, -0.02, 0.15], [0, 0, 0]),")
    edits[test] = sub(text, r'^def test_abc_is_relative_to_arm_tip_only\(tmp_path, calibration\):$',
                      '''def test_abc_is_relative_to_arm_tip_only(tmp_path, calibration):
    calibration['arm_tip_to_abc'].update(xyz_m=[0.01, -0.02, 0.15], rpy_rad=[0, 0, 0])''')
    profile = tests / 'test_rml63_profiles.py'
    text = sub(read(profile), r"^    preview = model\(show_nominal_abc='true'\)$",
               '''    config = yaml.safe_load((PKG / 'config/assembly_calibration.yaml').read_text())
    assert config['arm_tip_to_abc']['xyz_m'] is None
    assert config['arm_tip_to_abc']['rpy_rad'] is None
    config['arm_tip_to_abc'].update(xyz_m=[0.01, -0.02, 0.15], rpy_rad=[0, 0, 0])
    filename = tmp_path / 'synthetic-tool.yaml'
    filename.write_text(yaml.safe_dump(config))
    preview = model(show_nominal_abc='true', calibration_file=str(filename))''')
    text = sub(text, r'^    np\.testing\.assert_allclose\(1000 \* xyz, .*$',
               '    np.testing.assert_allclose(1000 * xyz, [10, -20, 150])')
    edits[profile] = sub(text, r"^        model\(show_nominal_abc='true', use_arm_control='true'\)\n\n    config = .*?$",
                         "        model(show_nominal_abc='true', use_arm_control='true', calibration_file=str(filename))")

    report = docs / 'RML63-model-audit.json'
    if report.is_file():
        original = json.loads(read(report))
        public = {k: original[k] for k in ('scope', 'URDF_d4_d6_mm', 'RML63-III-B_MDH', 'vendor_xacro')
                  if k in original}
        edits[report] = json.dumps(public, indent=2, ensure_ascii=False) + '\n'
    report = docs / 'RML63-model-audit.md'
    if report.is_file():
        text = sub(read(report), r'^## 对照依据[\s\S]*?^## 坐标约定$', '''## 对照依据

采用[睿尔曼 RML63 参数](https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/)中的 III-B 公称模型。[合成测试样本](../../src/system/robot_description/test/data/rml63_iii_b.json)仅用于离线检验关节角和工具坐标变换。交付包不附带现场示教记录。工具变换应在实际设备上重新标定。

## 坐标约定''')
        text = re.sub(r'未用铭牌[^\n]*', '末端总负载须另行核实。', text)
        edits[report] = text.replace('示教器样本', '合成样本').replace('实机已确认底座', '模型底座')
    assembly = docs / 'RML63-D435i.md'
    if assembly.is_file():
        text = sub(read(assembly), r'^\| `abc_tcp` \| .*$', '| `abc_tcp` | 相对于 `Arm_Tip` 的现场工具变换 | 请在接收设备上重新标定 |')
        text = sub(text, r'^\[装配标定配置\].*$',
                   '[装配标定配置](../../src/system/robot_description/config/assembly_calibration.yaml)是空模板。复制到独立文件，按现场示教器填写 `arm_tip_to_abc` 的平移（米）、姿态（弧度）和负载（千克）。用 `calibration_file` 传入该文件的绝对路径。使用 `show_nominal_abc:=true` 前必须填写工具变换。只有核实并填写 `tool0_to_arm_tip` 后才可将其设为 `verified: true`。')
        edits[assembly] = re.sub(r'在 [\w.-]+ 主机的 G-Robot', '在目标主机的 G-Robot', text)
    checklist = root / 'docs/现场核对.md'
    if checklist.is_file():
        edits[checklist] = re.sub(r'\| 机械臂驱动 \| [^|]*\|',
                                 '| 机械臂驱动 | RML63 III-B 公称模型，默认模拟和 HOME 预览 |', read(checklist))
    readme = root / 'README.md'
    if readme.is_file():
        text = re.sub(r'[ \t]*·?[ \t]*\[[^\]\n]*\]\(真机测试\.md\)', '', read(readme))
        edits[readme] = re.sub(r' [A-Za-z0-9_.-]+ 主机', '目标主机', text)

    for path, text in edits.items():
        if path.suffix == '.py':
            compile(text, str(path), 'exec')
    for path, text in edits.items():
        path.write_text(text, encoding='utf-8')
    history = root / '真机测试.md'
    history.unlink(missing_ok=True)
    return [str(path.relative_to(root)) for path in edits]

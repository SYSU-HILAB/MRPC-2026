"""Local checks, run snapshots and ZIP export for the course."""
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import uuid
import zipfile

COURSE_VERSION = "mrpc-v8.4"
SCHEMA_VERSION = 1
CHAPTER02_ITEMS = ('path_valid', 'continuity', 'motion_bounds', 'trajectory_safety', 'flight_success')
CHAPTER04_TEXT = 'chapter04/short_answers.json'
CHAPTER04_FIELDS = {
    'planner': ('v8-04-writing-plan', '规划器改进方法总结'),
    'controller': ('v8-04-writing-control', '控制器改进方法总结'),
    'reflection': ('v8-04-writing-control', '其他心得'),
}
STAGES = ("01", "02", "03", "04")
STAGE_MAPS = {"01": (), "02": ("M0",), "03": ("M0",),
              "04": ("M1", "M2", "M3", "M4", "M5")}
STAGE_PROFILES = {"02": "baseline", "03": "challenge", "04": "challenge"}
BASE_FILES = ("student/dynamics.h", "student/planner.inc", "student/controller.h",
              "answers.json", "parameters.json")
LEARNING_FILES = ()
MAX_BYTES = 4 * 1024 * 1024
MAX_FILE_BYTES = 512 * 1024
MAX_ENTRIES = 128
METRICS = ("time_s", "position_rmse_m", "velocity_rmse_mps", "attitude_rmse_rad")
RUN_STATES = {"not_run", "passed", "failed", "compile_error", "no_solution",
              "timeout", "invalid_evidence", "worker_error", "submission_error"}


class ContractError(ValueError):
    """An actionable formatting or binding failure, not an incorrect answer."""


def now():
    return datetime.now(timezone.utc).isoformat()


def json_bytes(value):
    try:
        return (json.dumps(value, ensure_ascii=False, sort_keys=True,
                           separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
    except (TypeError, ValueError) as exc:
        raise ContractError("JSON 必须只包含有限数值和可序列化数据：" + str(exc)) from exc


def hash_object(value):
    return hashlib.sha256(json_bytes(value)).hexdigest()


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _pairs(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ContractError("JSON 出现重复字段：" + key)
        value[key] = item
    return value


def parse_json(data):
    def reject(value):
        raise ContractError("JSON 不允许 NaN 或 Infinity：" + value)
    try:
        return json.loads(data, parse_constant=reject, object_pairs_hook=_pairs)
    except (UnicodeError, json.JSONDecodeError) as exc:
        raise ContractError("JSON 格式错误：" + str(exc)) from exc


def read_json(path):
    return parse_json(Path(path).read_bytes())


def save_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name("." + path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        temp.write_bytes(json_bytes(value))
        os.replace(str(temp), str(path))
    finally:
        if temp.exists():
            temp.unlink()


def load_rules():
    return read_json(Path(__file__).with_name("rules.json"))


def _stage(stage):
    stage = str(stage).zfill(2)
    if stage not in STAGES:
        raise ContractError("章节须为 01、02、03、04")
    return stage


def _student_id(student_id):
    if not isinstance(student_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", student_id):
        raise ContractError("学号须为 1–48 位字母、数字、短横线或下划线")
    return student_id


def _safe_name(name):
    if not isinstance(name, str) or not name or "\\" in name or "\x00" in name:
        raise ContractError("非法文件路径")
    parts = name.split("/")
    if any(p in ("", ".", "..") for p in parts) or ":" in name:
        raise ContractError("文件路径必须为不含 .. 的相对路径：" + name)
    return str(PurePosixPath(name))


def _hex(value, label):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{64}", value):
        raise ContractError(label + " 必须为 SHA256")
    return value


def _finite(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _vector(value, size, label):
    if not isinstance(value, list) or len(value) != size or not all(_finite(v) for v in value):
        raise ContractError(label + " 的尺寸或数值不正确")


def validate_answers(value):
    if not isinstance(value, dict) or set(value) != {"rotation_matrix", "world_vector"}:
        raise ContractError("answers.json 须包含 rotation_matrix 和 world_vector；未答填 null")
    if value["rotation_matrix"] is not None:
        if not isinstance(value["rotation_matrix"], list) or len(value["rotation_matrix"]) != 3:
            raise ContractError("rotation_matrix 须为 3×3 数组或 null")
        for row in value["rotation_matrix"]:
            _vector(row, 3, "rotation_matrix")
    if value["world_vector"] is not None:
        _vector(value["world_vector"], 3, "world_vector")


def validate_parameters(value):
    if not isinstance(value, dict) or set(value) != {"kp", "kd", "kR", "kOmega"}:
        raise ContractError("parameters.json 接受 kp、kd、kR、kOmega 四组三轴增益")
    for key in ("kp", "kd", "kR", "kOmega"):
        _vector(value[key], 3, key)


def validate_trajectory(value, map_id):
    """Check transport shape only. Physics and collision checks belong to ROS.

    A null artifact is a valid unfinished submission, not a passing trajectory.
    The trusted runner must check map identity/hash, endpoints and constraints.
    """
    if value is None:
        return
    if not isinstance(value, dict) or not isinstance(value.get("trajectory"), dict):
        raise ContractError("轨迹须为原工程 artifact.json 结构，未完成时填 null")
    actual_map = value.get("map_id", value.get("map", {}).get("id"))
    if actual_map != map_id:
        raise ContractError("轨迹地图不匹配：期望 " + map_id)
    _hex(value.get("map_sha256"), "map_sha256")
    trajectory = value["trajectory"]
    count = trajectory.get("num_segment")
    if type(count) is not int or not 1 <= count <= 80:
        raise ContractError("轨迹段数须为 1–80")
    if trajectory.get("num_order") != 5 or trajectory.get("order") != [5] * count:
        raise ContractError("本版轨迹接口要求每段为五次多项式")
    durations = trajectory.get("time")
    _vector(durations, count, "分段时长")
    if any(t < .05 for t in durations) or sum(durations) > 60:
        raise ContractError("每段至少 0.05 s，总时长不得超过 60 s")
    for axis in ("x", "y", "z"):
        _vector(trajectory.get("coef_" + axis), count * 6, "coef_" + axis)
    for key in ("start_yaw", "final_yaw"):
        if not _finite(trajectory.get(key, 0)):
            raise ContractError(key + " 必须为有限数值")
    if value.get("frame", "world") != "world":
        raise ContractError("轨迹须采用 world 坐标系")
    if value.get("time_basis", "normalized_segment") != "normalized_segment":
        raise ContractError("多项式采用分段归一化时间 u=t/T")


def _allowed(stage):
    return set(BASE_FILES) | (set(LEARNING_FILES) if stage=='03' else set()) | {
        "trajectories/" + m + ".json" for m in STAGE_MAPS[stage]}


def _validate_payload(name, data):
    if len(data) > MAX_FILE_BYTES:
        raise ContractError("单个文件超过 512 KiB：" + name)
    if name.endswith((".h", ".inc", ".py")):
        try:
            text = data.decode("utf-8")
        except UnicodeError as exc:
            raise ContractError("源码须为 UTF-8：" + name) from exc
        if "\x00" in text:
            raise ContractError("源码不能包含二进制 NUL 字符")
    elif name == "answers.json":
        validate_answers(parse_json(data))
    elif name == "parameters.json":
        validate_parameters(parse_json(data))
    elif name.startswith("trajectories/"):
        validate_trajectory(parse_json(data), PurePosixPath(name).stem)


def _record_consistency(stage, record, files, read_payload):
    if not isinstance(record, dict):
        raise ContractError("运行记录须为 JSON 对象")
    rows = record.get("runs", [])
    if not isinstance(rows, list):
        raise ContractError("运行记录 runs 须为数组")
    found = set()
    for run in rows:
        if not isinstance(run, dict):
            raise ContractError("每条运行记录须为对象")
        map_id = run.get("map_id")
        if stage == "01":
            continue
        if (("profile" in run or run.get("status")=="passed") and
                run.get("profile") != STAGE_PROFILES[stage]):
            raise ContractError("该章节扰动配置不匹配：" + stage)
        if map_id not in STAGE_MAPS[stage] or map_id in found:
            raise ContractError("该章节地图错误或重复：" + str(map_id))
        found.add(map_id)
        baseline = run.get("controller_source") == "course_baseline"
        if baseline and stage != "02":
            raise ContractError("只有第二章可以使用课程起步控制器")
        for field, name in (("controller_sha256", "student/controller.h"),
                            ("parameters_sha256", "parameters.json")):
            observed = run.get(field)
            # A failed/unfinished run may never have reached compilation. A
            # successful five-map record must identify the common implementation.
            if stage in ("03", "04") and run.get("status") == "passed" and observed is None:
                raise ContractError("通过记录缺少 " + field)
            if baseline:
                # Stage 02 runs the public course controller with its own
                # published parameters. Keep its actual hash; do not pretend
                # that the unfinished student controller was executed.
                if observed is not None:
                    _hex(observed, field)
                elif run.get("status") == "passed":
                    raise ContractError("起步控制器通过记录缺少 " + field)
                continue
            if observed is not None and (name not in files or observed != files[name]["sha256"]):
                raise ContractError("运行后源码或参数发生变化；请选择原快照：" + name)
        name = "trajectories/" + map_id + ".json"
        observed = run.get("trajectory_sha256")
        if run.get("status") == "passed" and observed is None:
            raise ContractError("通过记录缺少 trajectory_sha256")
        if observed is not None and (name not in files or observed != files[name]["sha256"]):
            raise ContractError("运行轨迹与所选快照不一致：" + map_id)
    # Completeness is recorded, not required: partial work must remain submittable.
    return set(STAGE_MAPS[stage]).issubset(found)


def create_snapshot(workspace, snapshots_dir, stage, run_record, *, student_id,
                    course_version=COURSE_VERSION, files=None, allow_partial=True):
    """Freeze small files now; later export never reads the mutable workspace.

    ``files`` optionally maps canonical archive names to actual source Paths.
    Missing files/answers are allowed for partial credit. Incorrect JSON shapes
    and stale successful-run hashes are actionable export errors.
    """
    stage = _stage(stage)
    student_id = _student_id(student_id)
    workspace, snapshots_dir = Path(workspace), Path(snapshots_dir)
    snapshots_dir.mkdir(parents=True, exist_ok=True)
    supplied = ({n: workspace / n for n in _allowed(stage)} if files is None else dict(files))
    if any(_safe_name(n) not in _allowed(stage) for n in supplied):
        raise ContractError("快照含有非规定文件")
    snapshot_id = stage + "-" + uuid.uuid4().hex
    destination = snapshots_dir / snapshot_id
    temporary = snapshots_dir / (".tmp-" + snapshot_id)
    temporary.mkdir()
    entries = {}
    try:
        for name, source in sorted(supplied.items()):
            source = Path(source)
            if not source.exists():
                continue
            if source.is_symlink() or not source.is_file():
                raise ContractError("提交文件须为普通文件：" + name)
            data = source.read_bytes()
            _validate_payload(name, data)
            target = temporary / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            entries[name] = {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}
        missing = sorted(_allowed(stage) - set(entries))
        complete_run = _record_consistency(stage, run_record, entries,
                                            lambda n: (temporary / n).read_bytes())
        if missing and not allow_partial:
            raise ContractError("缺少文件：" + ", ".join(missing))
        preview = dict(run_record)
        preview["mode"] = "local_preview"
        raw = json_bytes(preview)
        if len(raw) > MAX_FILE_BYTES:
            raise ContractError("预览记录过大；原始轨迹采样应保存在实验目录")
        (temporary / "preview.json").write_bytes(raw)
        entries["preview.json"] = {"sha256": hashlib.sha256(raw).hexdigest(), "bytes": len(raw)}
        meta = {"schema": "mrpc.snapshot.v1", "schema_version": SCHEMA_VERSION,
                "snapshot_id": snapshot_id, "student_id": student_id, "stage": stage,
                "course_version": course_version, "created_at": now(), "files": entries,
                "missing": missing, "complete_run": complete_run,
                "status": "partial" if missing or not complete_run else "complete"}
        meta["snapshot_sha256"] = hash_object({k: v for k, v in meta.items()
                                               if k not in ("snapshot_id", "created_at")})
        save_json(temporary / "snapshot.json", meta)
        if sum(p.stat().st_size for p in temporary.rglob("*") if p.is_file()) > MAX_BYTES:
            raise ContractError("快照超过 4 MiB")
        os.replace(str(temporary), str(destination))
        return meta
    except BaseException:
        shutil.rmtree(temporary, ignore_errors=True)
        raise


def verify_snapshot(folder):
    folder = Path(folder)
    if folder.is_symlink() or not folder.is_dir():
        raise ContractError("快照目录无效")
    meta = read_json(folder / "snapshot.json")
    if meta.get("schema") != "mrpc.snapshot.v1" or meta.get("schema_version") != SCHEMA_VERSION:
        raise ContractError("不支持的快照版本")
    stage = _stage(meta.get("stage"))
    _student_id(meta.get("student_id"))
    if not re.fullmatch(stage + r"-[0-9a-f]{32}", str(meta.get("snapshot_id"))):
        raise ContractError("快照编号无效")
    files = meta.get("files")
    if not isinstance(files, dict) or set(files) - (_allowed(stage) | {"preview.json"}):
        raise ContractError("快照文件清单无效")
    expected_hash = hash_object({k: v for k, v in meta.items()
                                if k not in ("snapshot_id", "created_at", "snapshot_sha256")})
    if expected_hash != meta.get("snapshot_sha256"):
        raise ContractError("快照清单发生变化")
    actual = set()
    for path in folder.rglob("*"):
        if path.is_symlink():
            raise ContractError("快照不能包含符号链接")
        if path.is_file():
            actual.add(path.relative_to(folder).as_posix())
    if actual != set(files) | {"snapshot.json"}:
        raise ContractError("快照出现缺失或额外文件")
    for name, info in files.items():
        _safe_name(name)
        path = folder / name
        if path.stat().st_size != info.get("bytes") or digest(path) != info.get("sha256"):
            raise ContractError("快照文件已被修改：" + name)
        if name != "preview.json":
            _validate_payload(name, path.read_bytes())
    missing = sorted(_allowed(stage) - set(files))
    if missing != meta.get("missing"):
        raise ContractError("快照缺失文件清单不一致")
    _record_consistency(stage, read_json(folder / "preview.json"), files,
                        lambda n: (folder / n).read_bytes())
    return meta


def list_snapshots(snapshots_dir):
    root = Path(snapshots_dir)
    if not root.exists():
        return []
    results = []
    for folder in sorted(root.iterdir()):
        if not folder.is_dir() or not re.fullmatch(r"0[1-4]-[0-9a-f]{32}", folder.name):
            continue
        try:
            row = verify_snapshot(folder)
            row["preview"] = read_json(folder / "preview.json")
            results.append(row)
        except (ContractError, OSError) as exc:
            results.append({"snapshot_id": folder.name, "status": "invalid", "reason": str(exc)})
    return results


def select_snapshot(snapshots_dir, stage, snapshot_id):
    stage = _stage(stage)
    if not isinstance(snapshot_id, str) or not re.fullmatch(stage + r"-[0-9a-f]{32}", snapshot_id):
        raise ContractError("请选择本章的快照编号")
    root = Path(snapshots_dir)
    meta = verify_snapshot(root / snapshot_id)
    path = root / "selection.json"
    selection = read_json(path) if path.exists() else {"schema": "mrpc.selection.v1", "stages": {}}
    selection["stages"][stage] = snapshot_id
    save_json(path, selection)
    return meta


def validate_chapter04_text(value, snapshot_id):
    """Only plain text belongs in this supplement to a frozen five-map run."""
    if not isinstance(value, dict) or set(value) != set(CHAPTER04_FIELDS) | {'snapshot_id'}:
        raise ContractError('第 4.3 节应包含三个回答字段和所选记录编号')
    if value['snapshot_id'] != snapshot_id:
        raise ContractError('第 4.3 节简答与所选五图记录不一致')
    for key, (_, label) in CHAPTER04_FIELDS.items():
        text = value[key]
        if not isinstance(text, str) or re.search(r'[\x00-\x08\x0b\x0c\x0e-\x1f\x7f\ud800-\udfff]', text):
            raise ContractError('第 4.3 节「' + label + '」应填写纯文字')
        if key != 'reflection' and not text.strip():
            raise ContractError('请填写第 4.3 节「' + label + '」并保存 Notebook')
        if len(text) > 150:
            raise ContractError(f'第 4.3 节「{label}」共 {len(text)} 字，请缩减至 150 字以内')
    return value


def chapter04_text_from_notebook(notebook, snapshot_id):
    book = read_json(notebook)
    cells = {cell.get('id'): cell for cell in book['cells']}
    answers = {'snapshot_id': snapshot_id}
    for key, (cell_id, _) in CHAPTER04_FIELDS.items():
        if cell_id not in cells:
            raise ContractError('请恢复第四章 4.3 节的两个简答单元格')
        answers[key] = cells[cell_id].get('metadata', {}).get('mrpc_text_' + key, '')
    return validate_chapter04_text(answers, snapshot_id)


def export_submission(snapshots_dir, output_zip, student_id, *, course_version=COURSE_VERSION,
                      chapter04_notebook=None):
    root, output_zip = Path(snapshots_dir), Path(output_zip)
    _student_id(student_id)
    selection = read_json(root / "selection.json")
    selected = selection.get("stages", {})
    if not selected or set(selected) - set(STAGES):
        raise ContractError("请先为至少一章选择提交快照")
    payload, stages = {}, {}
    for stage, snapshot_id in sorted(selected.items()):
        if not re.fullmatch(stage + r"-[0-9a-f]{32}", str(snapshot_id)):
            raise ContractError("所选快照编号无效")
        folder = root / snapshot_id
        meta = verify_snapshot(folder)
        if meta["student_id"] != student_id or meta["course_version"] != course_version:
            raise ContractError("所选快照的学号或课程版本不一致")
        prefix = "stages/" + stage + "/"
        for name in sorted(set(meta["files"]) | {"snapshot.json"}):
            payload[prefix + name] = (folder / name).read_bytes()
        stages[stage] = {"snapshot_id": snapshot_id, "snapshot_sha256": meta["snapshot_sha256"],
                         "status": meta["status"]}
    # Text can be edited after a run. Include it in the ZIP digest without
    # touching any file in the student's immutable flight snapshot.
    if '04' in stages and chapter04_notebook is not None:
        text = chapter04_text_from_notebook(chapter04_notebook, stages['04']['snapshot_id'])
        payload[CHAPTER04_TEXT] = json_bytes(text)
    manifest = {"schema": "mrpc.submission.v1", "schema_version": SCHEMA_VERSION,
                "student_id": student_id, "course_version": course_version,
                "stages": stages, "unselected_stages": sorted(set(STAGES) - set(stages)),
                "files": {n: {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}
                          for n, data in sorted(payload.items())}}
    manifest["submission_sha256"] = hash_object(manifest)
    payload["manifest.json"] = json_bytes(manifest)
    if sum(map(len, payload.values())) > MAX_BYTES or len(payload) > MAX_ENTRIES:
        raise ContractError("提交包超过 4 MiB 或文件数限制")
    output_zip.parent.mkdir(parents=True, exist_ok=True)
    if output_zip.exists():
        raise ContractError("输出文件已存在，请另取名字以保留原提交")
    with zipfile.ZipFile(output_zip, "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for name, data in sorted(payload.items()):
            info = zipfile.ZipInfo(name, date_time=(2026, 1, 1, 0, 0, 0))
            info.external_attr = (stat.S_IFREG | 0o600) << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            archive.writestr(info, data)
    if output_zip.stat().st_size > MAX_BYTES:
        output_zip.unlink()
        raise ContractError("压缩提交包超过 4 MiB")
    return manifest


def import_submission(archive_path, destination, expected_course_version=COURSE_VERSION):
    """Validate before extraction; student preview scores remain untrusted."""
    archive_path, destination = Path(archive_path), Path(destination)
    if archive_path.stat().st_size > MAX_BYTES:
        raise ContractError("压缩提交包超过 4 MiB")
    if destination.exists():
        raise ContractError("导入目录已存在；不能覆盖另一份提交")
    temporary = destination.with_name("." + destination.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        with zipfile.ZipFile(archive_path) as archive:
            infos = archive.infolist()
            if len(infos) > MAX_ENTRIES or sum(i.file_size for i in infos) > MAX_BYTES:
                raise ContractError("解压大小或文件数超过限制")
            names = []
            for info in infos:
                name = _safe_name(info.filename)
                mode = info.external_attr >> 16
                if info.is_dir() or (stat.S_IFMT(mode) not in (0, stat.S_IFREG)) or info.flag_bits & 1:
                    raise ContractError("提交包只接受未加密的普通文件")
                if info.file_size > MAX_FILE_BYTES:
                    raise ContractError("单个文件超过 512 KiB")
                names.append(name)
            if len(names) != len(set(names)) or "manifest.json" not in names:
                raise ContractError("压缩包含重复路径或缺少 manifest.json")
            manifest = parse_json(archive.read("manifest.json"))
            if manifest.get("schema") != "mrpc.submission.v1" or manifest.get("schema_version") != SCHEMA_VERSION:
                raise ContractError("提交格式版本不兼容")
            _student_id(manifest.get("student_id"))
            if expected_course_version is not None and manifest.get("course_version") != expected_course_version:
                raise ContractError("课程版本不匹配")
            expected_hash = hash_object({k: v for k, v in manifest.items() if k != "submission_sha256"})
            if expected_hash != manifest.get("submission_sha256"):
                raise ContractError("提交清单校验失败")
            entries, stages = manifest.get("files"), manifest.get("stages")
            if not isinstance(entries, dict) or not isinstance(stages, dict) or not stages or set(stages) - set(STAGES):
                raise ContractError("提交清单缺少有效章节")
            if set(names) != set(entries) | {"manifest.json"}:
                raise ContractError("实际文件与清单不一致")
            if manifest.get("unselected_stages") != sorted(set(STAGES) - set(stages)):
                raise ContractError("未提交章节清单不一致")
            allowed = {"stages/" + s + "/" + n for s in stages
                       for n in _allowed(s) | {"snapshot.json", "preview.json"}}
            if '04' in stages:
                # Previously distributed v8.4 submissions have no supplement.
                allowed.add(CHAPTER04_TEXT)
            if set(entries) - allowed:
                raise ContractError("提交包含非规定源码或评分文件")
            temporary.mkdir(parents=True)
            for name in names:
                data = archive.read(name)
                if name != "manifest.json":
                    expected = entries[name]
                    if len(data) != expected.get("bytes") or hashlib.sha256(data).hexdigest() != expected.get("sha256"):
                        raise ContractError("文件校验失败：" + name)
                target = temporary / name
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(data)
        for stage, info in stages.items():
            meta = verify_snapshot(temporary / "stages" / stage)
            if (meta["student_id"] != manifest["student_id"] or
                    meta["course_version"] != manifest["course_version"] or
                    meta["stage"] != stage or
                    any(meta[key] != info.get(key) for key in ("snapshot_id", "snapshot_sha256", "status"))):
                raise ContractError("章节快照与提交清单不一致")
        if CHAPTER04_TEXT in entries:
            validate_chapter04_text(read_json(temporary / CHAPTER04_TEXT), stages['04']['snapshot_id'])
        os.replace(str(temporary), str(destination))
        return manifest
    except (zipfile.BadZipFile, RuntimeError) as exc:
        raise ContractError("压缩包不可读取：" + str(exc)) from exc
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)


def chapter02_checks(value=None):
    """Report each of the five local checks by status."""
    if value is None:
        return {name: {'status': 'not_run'} for name in CHAPTER02_ITEMS}
    if not isinstance(value, dict) or set(value) != set(CHAPTER02_ITEMS):
        raise ContractError('请重新运行第二章，生成完整的五项检查记录。')
    if any(not isinstance(item, dict) or item.get('status') not in RUN_STATES for item in value.values()):
        raise ContractError('第二章检查记录的状态无效。')
    if value['flight_success']['status'] == 'passed' and any(value[name]['status'] != 'passed'
            for name in ('continuity', 'motion_bounds', 'trajectory_safety')):
        raise ContractError('飞行检查要求连续性、运动约束和轨迹安全均通过。')
    return value


def complete_chapter02(checks, flight_result=None):
    """Combine the geometry checks with the ROS flight result."""
    result = {name: dict(checks[name]) for name in CHAPTER02_ITEMS}
    dependencies = ['continuity', 'motion_bounds', 'trajectory_safety']
    ready = all(result[name]['status'] == 'passed' for name in dependencies)
    passed = ready and flight_result is not None and flight_result.get('status') == 'passed'
    result['flight_success'] = dict(status='passed' if passed else ('failed' if flight_result else 'not_run'),
            dependencies=dependencies,
            reason='原 ROS 完整记录、实际机体安全和稳定到达均通过' if passed else (
                '连续性、运动约束或参考轨迹安全未通过，禁止飞行' if not ready else
                (flight_result.get('reason') or '原 ROS 飞行未通过') if flight_result else '尚未取得原 ROS 飞行结果'))
    return chapter02_checks(result)

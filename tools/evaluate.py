#!/usr/bin/env python3
"""TUM 轨迹评测：封装 evo，给出 ATE 与 RPE。

这是**可选路径**。`sfc_evaluate`（C++ 工具，见 `tools/evaluate_trajectory.cpp`）
没有外部依赖，指标定义与这个脚本读的是同一份实现，两者数字可以直接对照。
需要画图、需要换对齐方式、或者要跟论文里的数字逐个比对时，再用这个脚本。

用法：
    python tools/evaluate.py <真值轨迹> <估计轨迹> [--label 名字] [--out 结果文件]

前置：
    pip install evo

退出码：0 成功；1 参数错误；2 缺少 evo；3 评测失败。
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="用 evo 评测 TUM 八列轨迹")
    parser.add_argument("reference", help="真值轨迹（TUM 八列，无表头）")
    parser.add_argument("estimate", help="估计轨迹（TUM 八列，无表头）")
    parser.add_argument("--label", default="", help="报告标题里用的名字，默认取估计文件名")
    parser.add_argument("--out", default="", help="把报告另存一份到该文件")
    parser.add_argument(
        "--delta",
        type=float,
        default=1.0,
        help="RPE 的时间间隔（秒），默认 1.0",
    )
    parser.add_argument(
        "--max-diff",
        type=float,
        default=0.02,
        help="时间戳关联上限（秒），默认 0.02",
    )
    parser.add_argument(
        "--no-align",
        action="store_true",
        help="ATE 不做对齐（默认做 SE(3) 对齐，与 C++ 工具一致）",
    )
    return parser.parse_args()


def require_evo() -> None:
    """evo 缺失时给出可执行的提示，而不是抛 ImportError 栈。"""
    try:
        import evo  # noqa: F401
    except ImportError:
        print(
            "缺少 evo。请先安装：pip install evo\n"
            "或者改用无依赖的 C++ 工具：sfc_evaluate <真值> <估计>",
            file=sys.stderr,
        )
        raise SystemExit(2)


def run_evo(command: list[str]) -> str:
    """跑一条 evo 命令，把它的 stdout 原样带回来。"""
    completed = subprocess.run(command, capture_output=True, text=True, check=False)
    if completed.returncode != 0:
        raise RuntimeError(
            f"evo 调用失败（退出码 {completed.returncode}）：\n"
            f"命令：{' '.join(command)}\n"
            f"stderr：{completed.stderr.strip()}"
        )
    return completed.stdout.strip()


def main() -> int:
    arguments = parse_arguments()
    reference = Path(arguments.reference)
    estimate = Path(arguments.estimate)
    for path in (reference, estimate):
        if not path.is_file():
            print(f"轨迹文件不存在：{path}", file=sys.stderr)
            return 1
    if arguments.max_diff <= 0.0:
        print("--max-diff 必须是正数", file=sys.stderr)
        return 1

    label = arguments.label or estimate.stem

    require_evo()

    # evo 的 --t_max_diff 单位是秒；--align 只有在对齐时才传，否则 evo 走未对齐分支。
    common = [
        "evo_ape",
        "tum",
        str(reference),
        str(estimate),
        "--t_max_diff",
        str(arguments.max_diff),
        "--no_warnings",
    ]
    if not arguments.no_align:
        common += ["--align", "--correct_scale", "false"]

    ate_output = run_evo(common)
    rpe_output = run_evo(
        [
            "evo_rpe",
            "tum",
            str(reference),
            str(estimate),
            "--t_max_diff",
            str(arguments.max_diff),
            "--delta",
            str(arguments.delta),
            "--delta_unit",
            "s",
            "--no_warnings",
        ]
    )

    report_lines = [
        f"== 轨迹评测（evo）：{label} ==",
        "",
        "--- ATE ---",
        ate_output,
        "",
        "--- RPE ---",
        rpe_output,
        "",
    ]
    report = "\n".join(report_lines)
    print(report)

    if arguments.out:
        target = Path(arguments.out)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(3)

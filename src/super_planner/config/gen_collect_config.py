#!/usr/bin/env python3
"""用模板生成每轮采集的 SUPER 运行配置（替换初始位姿与 PCD 路径）。"""

import argparse
import math
import sys
from pathlib import Path

PLACEHOLDERS = ("{{PCD_PATH}}", "{{INIT_X}}", "{{INIT_Y}}", "{{INIT_Z}}", "{{INIT_YAW}}", "{{MAX_VEL}}")


def main():
    parser = argparse.ArgumentParser(description="生成 SUPER 采集运行配置")
    parser.add_argument("--out", required=True, help="输出 yaml 路径")
    parser.add_argument("--pcd", required=True, help="场景 PCD 绝对路径")
    parser.add_argument("--init-x", type=float, required=True)
    parser.add_argument("--init-y", type=float, required=True)
    parser.add_argument("--init-z", type=float, required=True)
    parser.add_argument("--init-yaw", type=float, required=True)
    parser.add_argument("--max-vel", type=float, default=3.0,
                        help="规划器速度上限 (m/s)")
    args = parser.parse_args()

    if not math.isfinite(args.max_vel) or args.max_vel <= 0.0:
        raise SystemExit("--max-vel 必须是有限正数: %s" % args.max_vel)

    template_path = Path(__file__).with_name("collect.yaml.in")
    if not template_path.is_file():
        raise SystemExit(f"模板不存在: {template_path}")
    text = template_path.read_text()

    values = {
        "{{PCD_PATH}}": args.pcd,
        "{{INIT_X}}": repr(float(args.init_x)),
        "{{INIT_Y}}": repr(float(args.init_y)),
        "{{INIT_Z}}": repr(float(args.init_z)),
        "{{INIT_YAW}}": repr(float(args.init_yaw)),
        "{{MAX_VEL}}": repr(float(args.max_vel)),
    }

    missing = [name for name in PLACEHOLDERS if name not in text]
    if missing:
        raise SystemExit(f"模板缺少占位符: {', '.join(missing)}")

    for name, value in values.items():
        text = text.replace(name, value)

    leftover = [name for name in PLACEHOLDERS if name in text]
    if leftover:
        raise SystemExit(f"占位符未替换干净: {', '.join(leftover)}")

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(text)

    print(f"[gen_collect_config] -> {out_path}")
    print(
        "[gen_collect_config] init_position=({}, {}, {}), init_yaw={}, max_vel={}, pcd={}".format(
            values["{{INIT_X}}"], values["{{INIT_Y}}"], values["{{INIT_Z}}"],
            values["{{INIT_YAW}}"], values["{{MAX_VEL}}"], args.pcd
        )
    )


if __name__ == "__main__":
    sys.exit(main())

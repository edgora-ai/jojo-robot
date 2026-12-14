#!/bin/zsh
set -eu
cd "${0:A:h}/.."
if [[ -L sim/.venv && -f "$HOME/.local/share/agent-storage/move_verified_storage.py" ]]; then
  python3 -B "$HOME/.local/share/agent-storage/move_verified_storage.py" check-mount >/dev/null || {
    print -u2 '外置开发盘未通过校验。请先检查原 APFS 开发卷；不会重建或替换环境。'
    exit 2
  }
fi
if [[ ! -x sim/.venv/bin/python ]]; then
  print -u2 '找不到 JoJo 仿真环境。请检查开发盘或按 sim/README.md 在新副本中安装；不要删除原链接。'
  exit 2
fi
exec sim/.venv/bin/python -B -m sim.a3 view "$@"

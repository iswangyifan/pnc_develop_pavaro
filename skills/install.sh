#!/bin/bash
# 把 skills/ 下的各 skill 软链到 agent 的 skill 目录，让 agent 能按名字直接调用。可选：不装也能用，agent 读 AGENTS.md 会来这里找。
#   bash skills/install.sh                 装到 ~/.claude/skills（Claude Code）
#   bash skills/install.sh -t ~/.agents/skills -t ~/.codex/skills   装到指定目录（可多个）
#   加 -f：目标里已有同名软链时改指向这里（同名真实目录永远不动）
set -e
SRC=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
TARGETS=() FORCE=0
while [ $# -gt 0 ]; do
  case "$1" in
    -t) TARGETS+=("$2"); shift 2 ;;
    -f) FORCE=1; shift ;;
    *) sed -n '2,6p' "$0"; exit 1 ;;
  esac
done
[ ${#TARGETS[@]} -eq 0 ] && TARGETS=("$HOME/.claude/skills")
for t in "${TARGETS[@]}"; do
  mkdir -p "$t"
  for d in "$SRC"/*/; do
    d=${d%/}; n=$(basename "$d"); dst="$t/$n"
    [ -f "$d/SKILL.md" ] || continue
    if [ -L "$dst" ]; then
      [ "$(readlink -f "$dst")" = "$d" ] && { echo "ok    $dst"; continue; }
      [ $FORCE -eq 1 ] || { echo "skip  $dst -> $(readlink "$dst")（已有同名软链，-f 改指向这里）"; continue; }
      ln -sfn "$d" "$dst"; echo "relink $dst"
    elif [ -e "$dst" ]; then
      echo "skip  $dst（已有同名目录，先自己挪走）"
    else
      ln -s "$d" "$dst"; echo "link  $dst"
    fi
  done
done

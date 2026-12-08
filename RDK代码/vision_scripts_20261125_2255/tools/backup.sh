#!/bin/bash
# backup.sh —— 把当前代码备份成一个 git 版本：拷快照 → 提交 → 打标签
# 用法：bash tools/backup.sh "这次改了什么"
set -eu
MSG="${1:?用法: bash tools/backup.sh \"这次改了什么\"}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

# 开机时钟没对上时拒绝备份：否则标签日期和提交时间都会错，事后改不了
[ "$(date +%Y)" -ge 2020 ] || { echo "系统时间不对（$(date '+%F %T')），先对时再备份"; exit 1; }

# 工程目录以外的相关文件各拷一份快照进仓库
mkdir -p snapshot/color_model snapshot/handover
cp /home/sunrise/logistics_vision_data/color_model/material_color_thresholds.json snapshot/color_model/
cp /home/sunrise/handover_docs/交接文档/交接文档.md /home/sunrise/handover_docs/agent.md snapshot/handover/

git add -A
[ -n "$(git status --porcelain)" ] || { echo "没有任何改动，不需要备份"; exit 1; }
git commit -m "$MSG"
DAY="$(date +%Y%m%d)"
TAG="backup-$DAY-$(( $(git tag -l "backup-$DAY-*" | wc -l) + 1 ))"
git tag -a "$TAG" -m "$MSG"
echo "备份完成：$TAG  $(date '+%F %T')"
echo "记得：1）核对交接文档 §10 的备份索引表里有没有这一行；2）要带到别处时导出单文件，命令见 §10"

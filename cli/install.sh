#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$(realpath -e -- "$0")")"
if (( EUID == 0 )); then echo '请用普通项目用户执行，不要加 sudo。' >&2; exit 1; fi
/usr/bin/python3 -B -c 'import sys, yaml; assert sys.version_info >= (3,10)' || {
    echo '需要 Python 3.10 或更高版本及 python3-yaml。' >&2; exit 1; }
sha256sum --quiet --check SHA256SUMS
target="$HOME/.local/bin/lite3"
hub="$HOME/lite3_projects_hub/launchers"
mkdir -p -- "$HOME/.local/bin" "$hub"
for entry in "$target" "$hub/lite3"; do
    if [[ -e "$entry" || -L "$entry" ]]; then
        [[ "$(readlink -f -- "$entry")" == "$PWD/lite3" ]] || {
            echo "已有其他入口，保留原件 $entry" >&2; exit 1; }
    fi
done
chmod u+x lite3
for entry in "$target" "$hub/lite3"; do
    if [[ ! -e "$entry" ]]; then ln -sT -- "$PWD/lite3" "$entry"; fi
done
echo '已接入现有 launchers 和用户命令目录。未更改启动项或启动任何服务。'
echo '当前终端可执行 export PATH="$HOME/.local/bin:$PATH"'
"$target" --help

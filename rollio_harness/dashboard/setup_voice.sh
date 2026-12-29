#!/usr/bin/env bash
# Fetch public Mandarin models once. The dashboard itself never downloads them.
set -euo pipefail
base=$(cd "$(dirname "$0")/.." && pwd)
dest=${1:-"$base/runs/voice"}
mkdir -p "$dest"
cd "$dest"
temp=$(mktemp -d .setup-XXXXXXXX)
trap 'rm -rf "$temp"' EXIT
verified() {
    echo "$1  $2" | sha256sum --check --status
}
download() {
    local file=$1 url=$2 hash=$3
    if [[ -e $file ]]; then
        verified "$hash" "$file" || { echo "Existing file differs: $file" >&2; exit 1; }
        return
    fi
    curl --proto '=https' --proto-redir '=https' -fsSL --retry 2 "$url" -o "$temp/$file"
    verified "$hash" "$temp/$file"
    mv "$temp/$file" "$file"
}
model=vosk-model-small-cn-0.22
if [[ ! -d $model ]]; then
    download cn.zip "https://alphacephei.com/vosk/models/$model.zip" 3af8b0e7e0f835ae9d414ce5df580237a3cfb08d586c9fbbb0f7ff29ad5b14ba
    unzip -qo cn.zip -d "$temp"
    mv "$temp/$model" .
fi
voice=zh_CN-huayan-medium.onnx
source_url="https://huggingface.co/rhasspy/piper-voices/resolve/main/zh/zh_CN/huayan/medium"
download "$voice" "$source_url/$voice" 9929917bf8cabb26fd528ea44d3a6699c11e87317a14765312420be230be0f3d
download "$voice.json" "$source_url/$voice.json" d521dc45504a8ccc99e325822b35946dd701840bfb07e3dbb31a40929ed6a82b
echo "Voice models ready in $PWD"

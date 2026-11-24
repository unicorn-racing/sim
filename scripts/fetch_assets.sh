#!/usr/bin/env bash
# Get the racing-sim assets (repo sim-assets: car and sensor USDs, hall twin) from a release folder: copy, check the sha256, unpack, check every file.
#
#   scripts/fetch_assets.sh <release folder | host:folder> [destination]
#
# The release folder holds sim-assets-<version>.tar.zst and its .sha256 (made by sim-assets/make_archive.sh).
# Destination: the 2nd argument, else $RACING_SIM_ASSETS, else ~/.local/share/racing-sim/assets.
# Writes "assets: <destination>" to ~/.config/racing-sim/config.yaml so racing-sim finds them without an env var.
set -euo pipefail
SRC=${1:?"usage: $0 <release folder | host:folder> [destination]"}
VER=0.1.1-beta
NAME=sim-assets-$VER.tar.zst
DEST=$(realpath -m "${2:-${RACING_SIM_ASSETS:-$HOME/.local/share/racing-sim/assets}}")
command -v zstd >/dev/null || { echo "zstd is missing (Ubuntu: sudo apt install zstd)"; exit 1; }
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
echo "[fetch_assets] $SRC/$NAME -> $DEST"
if [[ "$SRC" == *:* && ! -e "$SRC" ]]; then
  scp -q "$SRC/$NAME" "$SRC/$NAME.sha256" "$TMP/"
else
  cp "$SRC/$NAME" "$SRC/$NAME.sha256" "$TMP/"
fi
(cd "$TMP" && sha256sum -c --quiet "$NAME.sha256") || { echo "[fetch_assets] archive checksum does not match"; exit 1; }
echo "[fetch_assets] archive sha256 ok: $(cut -c1-16 "$TMP/$NAME.sha256")..."
if [ -d "$DEST/hall_v2" ] || [ -d "$DEST/car" ]; then
  echo "[fetch_assets] replacing the assets already in $DEST"
  rm -rf "$DEST/hall_v2" "$DEST/car"
fi
mkdir -p "$DEST"
zstd -dc "$TMP/$NAME" | tar -x -C "$DEST"
(cd "$DEST" && sha256sum -c --quiet MANIFEST.sha256) || { echo "[fetch_assets] a file does not match MANIFEST.sha256"; exit 1; }
cp "$TMP/$NAME.sha256" "$DEST/ARCHIVE.sha256"
CFG=${XDG_CONFIG_HOME:-$HOME/.config}/racing-sim/config.yaml
mkdir -p "$(dirname "$CFG")"
touch "$CFG"
grep -v '^assets:' "$CFG" > "$CFG.tmp" || true
echo "assets: $DEST" >> "$CFG.tmp"
mv "$CFG.tmp" "$CFG"
echo "[fetch_assets] $(wc -l < "$DEST/MANIFEST.sha256") files ok, version $(cat "$DEST/VERSION"), $(du -sh "$DEST" | cut -f1); config: $CFG"

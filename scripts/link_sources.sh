#!/usr/bin/env bash
SOURCE=${BASH_SOURCE[0]}
while [ -L "$SOURCE" ]; do
  SCRIPT_DIR=$(cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd)
  SOURCE=$(readlink "$SOURCE")
  [[ $SOURCE != /* ]] && SOURCE=$SCRIPT_DIR/$SOURCE
done
SCRIPT_DIR=$(cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd)

BLENDER_VERSION=""
PS3="Select Blender version: "
select BLENDER_VERSION in 3.6 4.5 5.2; do
  [[ -n $BLENDER_VERSION ]] && break
  echo "Invalid choice, please enter 1, 2 or 3." >&2
done

# Abort if input ended (e.g. Ctrl-D) without a selection
if [[ -z $BLENDER_VERSION ]]; then
  echo "No Blender version selected, aborting." >&2
  exit 1
fi

ADDON_DIR="$HOME/.config/blender/$BLENDER_VERSION/scripts/addons/urmoco"
URMOCO_DIR=$(readlink -f "$SCRIPT_DIR/../urmoco")

mkdir -p "$ADDON_DIR"
rm -rf "$ADDON_DIR"
ln -s "$URMOCO_DIR" "$ADDON_DIR"

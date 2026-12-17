#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
VIEW="${1:-top}"
case "$VIEW" in
  top)
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
      --req 'pose: {position: {x: 2.8, y: -2.5, z: 6.8}, orientation: {w: 0.5, x: -0.5, y: 0.5, z: 0.5}}'
    ;;
  side)
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
      --req 'pose: {position: {x: 2.8, y: -7.5, z: 8.0}, orientation: {w: 0.6239, x: -0.3328, y: 0.3328, z: 0.6239}}'
    ;;
  follow)
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \"${2:-iris}\""
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req 'x: 0.0, y: -1.5, z: 5.5'
    ;;
  *)
    echo "usage: gui_view.sh top|side|follow [model]"; exit 1
    ;;
esac

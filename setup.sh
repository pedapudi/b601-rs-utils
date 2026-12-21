#!/usr/bin/env bash
# setup.sh: idempotent environment installer for b601-rs-utils on Linux hosts.
#
# Sets up a local .venv (via uv, no sudo required), installs Python dependencies
# for webcam hand-following + 3D MuJoCo/Viser simulation, caches the MediaPipe
# hand_landmarker.task model and Seeed B601-RS URDF/meshes, and checks webcam + CAN.
#
# Usage:
#   ./setup.sh [options]
#
# Options:
#   --minimal       install only hand-following deps (skip mujoco/viser/URDF)
#   --rebuild-venv  preserve the old .venv under .venv-backup.* and recreate it after a move
#   --skip-assets   skip downloading MediaPipe model and Seeed URDF meshes
#   --fix-perms     add $USER to the 'video' group and grant immediate /dev/video* ACL (uses sudo)
#   --python VER    Python version for .venv (default: host python3 if >= 3.10, else 3.12)
#   -h, --help      show this help

set -euo pipefail

REPO_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
VENV_DIR="$REPO_DIR/.venv"
CACHE_DIR="$HOME/.cache/b601-rs"
MODEL_URL="https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
MODEL_PATH="$CACHE_DIR/hand_landmarker.task"
URDF_REPO="https://github.com/Seeed-Projects/reBotArm_control_py.git"
URDF_DIR="$CACHE_DIR/reBotArm_control_py"

MINIMAL=0
REBUILD_VENV=0
SKIP_ASSETS=0
FIX_PERMS=0
PY_VER=""

usage() { sed -n '2,/^$/{s/^# \{0,1\}//;p}' "$0"; }
die()   { echo "error: $*" >&2; exit 1; }
info()  { printf '\n==> %s\n' "$*"; }

while [[ $# -gt 0 ]]; do
  case $1 in
    --minimal)     MINIMAL=1; shift ;;
    --rebuild-venv) REBUILD_VENV=1; shift ;;
    --skip-assets) SKIP_ASSETS=1; shift ;;
    --fix-perms)   FIX_PERMS=1; shift ;;
    --python)      [[ $# -ge 2 ]] || die "--python needs a version"; PY_VER=$2; shift 2 ;;
    -h|--help)     usage; exit 0 ;;
    *)             die "unknown option: $1 (see --help)" ;;
  esac
done

export PATH="$HOME/.local/bin:$PATH"

# 1. Ensure uv is installed (no sudo needed)
if ! command -v uv >/dev/null 2>&1; then
  info "Installing uv to ~/.local/bin"
  command -v curl >/dev/null 2>&1 || die "curl is required to install uv (install curl or uv first)"
  curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$HOME/.local/bin" UV_NO_MODIFY_PATH=1 sh
fi
echo "uv: $(uv --version)"

# 2. Pick Python version (>= 3.10) and create/update .venv
if [[ -z $PY_VER ]]; then
  if command -v python3 >/dev/null 2>&1 && python3 -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)'; then
    PY_VER=$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')
  else
    PY_VER="3.12"
  fi
fi

info "Creating/updating virtual environment at $VENV_DIR (Python $PY_VER)"
if (( REBUILD_VENV )) && [[ -e "$VENV_DIR" ]]; then
  backup=$(mktemp -d "$REPO_DIR/.venv-backup.XXXXXXXX")
  mv -- "$VENV_DIR" "$backup/.venv"
  echo "Previous environment preserved at $backup/.venv"
fi
if [[ ! -e "$VENV_DIR" ]]; then
  uv venv --relocatable "$VENV_DIR" --python "$PY_VER"
elif [[ ! -x "$VENV_DIR/bin/python" || ! -f "$VENV_DIR/bin/activate" ]]; then
  die "Incomplete .venv. Run ./setup.sh --rebuild-venv to preserve it and install a fresh environment."
elif grep -Eq "^VIRTUAL_ENV=['\"]/" "$VENV_DIR/bin/activate" &&
     ! grep -Fq -- "$VENV_DIR" "$VENV_DIR/bin/activate"; then
  die "The virtual environment points to an old checkout. Run ./setup.sh --rebuild-venv."
else
  echo "using existing $VENV_DIR ($("$VENV_DIR/bin/python" --version))"
fi

# 3. Install Python dependencies
PKGS=(mediapipe pillow)
if (( ! MINIMAL )); then
  PKGS+=(mujoco viser yourdfpy trimesh)
fi
info "Installing Python packages: ${PKGS[*]}"
uv pip install --python "$VENV_DIR/bin/python" "${PKGS[@]}"

# 4. Cache MediaPipe model and Seeed URDF/meshes
if (( ! SKIP_ASSETS )); then
  mkdir -p "$CACHE_DIR"
  if [[ ! -f "$MODEL_PATH" ]]; then
    info "Downloading MediaPipe hand_landmarker.task"
    curl -fsSL "$MODEL_URL" -o "$MODEL_PATH.tmp"
    mv "$MODEL_PATH.tmp" "$MODEL_PATH"
  else
    echo "MediaPipe model cached: $MODEL_PATH"
  fi

  if (( ! MINIMAL )); then
    if [[ ! -f "$URDF_DIR/urdf/RS/urdf/ReBot_Arm_RS.urdf" ]]; then
      if command -v git >/dev/null 2>&1; then
        info "Fetching Seeed B601-RS URDF + meshes to $URDF_DIR"
        if [[ -e "$URDF_DIR" ]]; then
          die "Incomplete URDF cache at $URDF_DIR. Move it aside before retrying, or use --skip-assets."
        fi
        git clone --depth 1 --filter=blob:none --sparse "$URDF_REPO" "$URDF_DIR"
        git -C "$URDF_DIR" sparse-checkout set urdf/RS
      else
        echo "warning: git not installed; skipping Seeed URDF fetch (needed for sim-follow-hand-3d.py)" >&2
      fi
    else
      echo "Seeed URDF cached: $URDF_DIR/urdf/RS/urdf/ReBot_Arm_RS.urdf"
    fi
  fi
fi

# 5. Optional webcam permission fix
if (( FIX_PERMS )); then
  info "Granting video group + /dev/video* ACL to $USER (sudo)"
  sudo usermod -aG video "$USER"
  shopt -s nullglob
  vdevs=(/dev/video*)
  shopt -u nullglob
  if (( ${#vdevs[@]} > 0 )); then
    sudo setfacl -m "u:${USER}:rw" "${vdevs[@]}" 2>/dev/null || true
  fi
fi

# 6. Verify imports & probe hardware
info "Verifying Python environment"
"$VENV_DIR/bin/python" -c "
import cv2, mediapipe as mp, numpy as np, PIL
print('  cv2:', cv2.__version__, '| mediapipe:', mp.__version__, '| numpy:', np.__version__, '| pillow:', PIL.__version__)
if not $MINIMAL:
    import mujoco, viser, yourdfpy, trimesh
    print('  mujoco:', mujoco.__version__, '| viser:', viser.__version__, '| trimesh:', trimesh.__version__)
"

info "Probing attached webcams"
"$VENV_DIR/bin/python" "$REPO_DIR/scripts/follow-hand.py" --list-cameras || true
if ls /dev/video* >/dev/null 2>&1 && ! [[ -r /dev/video0 && -w /dev/video0 ]]; then
  echo "tip: /dev/video0 is not readable/writable by $USER; run './setup.sh --fix-perms' or:"
  echo "  sudo usermod -aG video $USER && sudo setfacl -m u:$USER:rw /dev/video*"
fi

info "Checking CAN interface"
if command -v ip >/dev/null 2>&1; then
  ip -br link show type can || true
fi
if ! command -v candump >/dev/null 2>&1; then
  echo "tip: optional CAN diagnostics: sudo apt-get install -y can-utils"
fi

cat <<EOF

Setup complete! Quick commands:
  # List webcams & supported resolutions:
  .venv/bin/python scripts/follow-hand.py --list-cameras

  # 3D simulation on http://127.0.0.1:8080/
  .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p

  # 2D simulation on the same port. Run one preview at a time.
  .venv/bin/python scripts/follow-hand.py --mode external --res=1080p --web-preview=8080

  # Both previews default to simulation. See notes/hand-following.md for hardware controls.
EOF

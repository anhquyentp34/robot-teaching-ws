#!/usr/bin/env bash
# Prepare a cloned noetic branch so Gazebo/RViz/nav can run on any Ubuntu 20.04 machine.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

DO_INSTALL=0
if [[ "${1:-}" == "--install" ]]; then
  DO_INSTALL=1
fi

pass=()
fail=()
warn=()

ok() { pass+=("$1"); echo "[OK] $1"; }
bad() { fail+=("$1"); echo "[FAIL] $1"; }
note() { warn+=("$1"); echo "[WARN] $1"; }

echo "== robot-teaching-ws Noetic setup =="
echo "Repo: $REPO_ROOT"

# Ubuntu / ROS
if [[ -f /etc/os-release ]]; then
  # shellcheck source=/dev/null
  . /etc/os-release
  if [[ "${VERSION_ID:-}" == "20.04" ]]; then
    ok "Ubuntu 20.04"
  else
    bad "Ubuntu 20.04 required (found VERSION_ID=${VERSION_ID:-unknown})"
  fi
else
  bad "Cannot read /etc/os-release"
fi

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  ok "ROS Noetic at /opt/ros/noetic"
  # shellcheck source=/dev/null
  source /opt/ros/noetic/setup.bash
else
  bad "ROS Noetic missing (/opt/ros/noetic). Install ROS Noetic first, then re-run."
fi

# Apt deps (Gazebo + mapping + A*/TEB navigation)
APT_LIST="$REPO_ROOT/scripts/apt_packages_noetic.txt"
APT_PKGS=()
if [[ -f "$APT_LIST" ]]; then
  while IFS= read -r line || [[ -n "$line" ]]; do
    [[ -z "$line" || "$line" =~ ^# ]] && continue
    APT_PKGS+=("$line")
  done < "$APT_LIST"
else
  APT_PKGS=(
    ros-noetic-gazebo-ros-pkgs
    ros-noetic-rviz
    python3-yaml
    git-lfs
  )
  note "Missing $APT_LIST — using minimal fallback list"
fi

missing=()
for p in "${APT_PKGS[@]}"; do
  if dpkg -s "$p" >/dev/null 2>&1; then
    ok "apt: $p"
  else
    missing+=("$p")
    bad "apt: $p missing"
  fi
done

if ((${#missing[@]} > 0)); then
  echo
  echo "Install missing packages with:"
  echo "  sudo apt update && sudo apt install -y ${missing[*]}"
  if ((DO_INSTALL)); then
    sudo apt update
    sudo apt install -y "${missing[@]}"
  else
    echo "(Re-run with --install to run the apt command automatically.)"
  fi
fi

# pynput (keyboard teleop) — pip user install if missing
if python3 -c "import pynput" 2>/dev/null; then
  ok "python3 pynput"
else
  note "pynput missing (keyboard teleop)"
  if ((DO_INSTALL)); then
    python3 -m pip install --user pynput && ok "pip install pynput" || bad "pip install pynput failed"
  else
    echo "  pip3 install --user pynput   (or ./scripts/setup_noetic.sh --install)"
  fi
fi

# --- Clone ROS stacks into src/ (navigation, gmapping, TEB, ...) ---
# Only with --install (needs git + network). List: scripts/src_overlay.repos
SRC_REPOS="$REPO_ROOT/scripts/src_overlay.repos"
clone_src_overlay() {
  local dest url branch commit target
  [[ -f "$SRC_REPOS" ]] || { bad "Missing $SRC_REPOS"; return 1; }
  mkdir -p "$REPO_ROOT/src"
  while read -r dest url branch commit || [[ -n "${dest:-}" ]]; do
    [[ -z "${dest:-}" || "$dest" =~ ^# ]] && continue
    target="$REPO_ROOT/src/$dest"
    if [[ ! -d "$target/.git" ]]; then
      if [[ -d "$target" ]]; then
        note "src/$dest exists but is not a git repo — skip clone"
        continue
      fi
      echo "Cloning $dest ($branch @ ${commit:0:8}) -> src/$dest ..."
      # A depth-1 clone of the tip may not contain the pinned SHA → clone the full branch, then check out
      if ! git clone -b "$branch" "$url" "$target"; then
        bad "git clone failed: $dest"
        continue
      fi
    fi
    if [[ -n "${commit:-}" ]]; then
      if git -C "$target" checkout -q "$commit" 2>/dev/null; then
        ok "src/$dest @ ${commit:0:8}"
      else
        # fetch if the existing clone does not have the SHA
        git -C "$target" fetch --depth 1 origin "$commit" 2>/dev/null || git -C "$target" fetch origin "$branch" || true
        if git -C "$target" checkout -q "$commit" 2>/dev/null; then
          ok "src/$dest @ ${commit:0:8}"
        else
          bad "checkout $commit failed for $dest"
        fi
      fi
    else
      ok "src/$dest (no pin)"
    fi
  done < "$SRC_REPOS"
}

if ((DO_INSTALL)); then
  echo "Cloning third-party stacks into $REPO_ROOT/src ..."
  clone_src_overlay
else
  # If the overlay is missing: warn (apt packages can still be used if already installed)
  missing_src=0
  for d in navigation teb_local_planner slam_gmapping; do
    if [[ ! -d "$REPO_ROOT/src/$d" ]]; then
      missing_src=1
      break
    fi
  done
  if ((missing_src)); then
    note "navigation/TEB/gmapping not found in src/ — run: ./scripts/setup_noetic.sh --install"
  else
    ok "src overlay (navigation/TEB/gmapping) present"
  fi
fi

# Git LFS meshes only
if command -v git-lfs >/dev/null 2>&1; then
  ok "git-lfs available"
else
  bad "git-lfs not on PATH"
fi

mesh_sample="src/robot_thi_nghiem_description/meshes/base_link_000.stl"
need_lfs_pull=0
if [[ -f "$mesh_sample" ]]; then
  if head -1 "$mesh_sample" 2>/dev/null | grep -q 'version https://git-lfs.github.com/spec/v1'; then
    need_lfs_pull=1
    note "Mesh files still look like LFS pointers"
  else
    ok "Mesh sample is materialized (not an LFS pointer)"
  fi
else
  need_lfs_pull=1
  note "Mesh sample missing: $mesh_sample"
fi

if ((need_lfs_pull)); then
  echo "Running: git lfs pull --include='*.stl' --exclude='*.mp4'"
  if git lfs pull --include='*.stl' --exclude='*.mp4'; then
    if [[ -f "$mesh_sample" ]] && ! head -1 "$mesh_sample" | grep -q 'version https://git-lfs.github.com/spec/v1'; then
      ok "git lfs pull (meshes) succeeded"
    else
      bad "git lfs pull finished but mesh still missing/pointer"
    fi
  else
    bad "git lfs pull failed"
  fi
fi

PKG="$REPO_ROOT/src/robot_thi_nghiem_description"

# Generate URDF/SDF for current clone path
BUILD_PY="$PKG/scripts/build_gazebo_urdf.py"
CAD_URDF="$PKG/urdf/robot_thi_nghiem.urdf"
if [[ ! -f "$CAD_URDF" ]]; then
  bad "CAD URDF missing: $CAD_URDF"
else
  ok "CAD URDF present"
fi

if [[ -f "$BUILD_PY" ]]; then
  echo "Generating stage URDF/SDF via build_gazebo_urdf.py --all ..."
  if python3 "$BUILD_PY" --all; then
    ok "Generated robot_thi_nghiem_gazebo_stage{1,2,3}.{urdf,sdf}"
  else
    bad "build_gazebo_urdf.py --all failed"
  fi
else
  bad "Missing $BUILD_PY"
fi

WORLD_PY="$PKG/scripts/build_world.py"
if [[ -f "$WORLD_PY" ]]; then
  echo "Generating lab_arena.world (+ obstacles) via build_world.py ..."
  if python3 "$WORLD_PY" \
    && python3 "$WORLD_PY" \
         --yaml "$PKG/config/arena_obstacles.yaml" \
         --out "$PKG/worlds/lab_arena_obstacles.world"; then
    ok "Generated worlds/lab_arena.world + lab_arena_obstacles.world"
  else
    bad "build_world.py failed"
  fi
else
  bad "Missing $WORLD_PY"
fi

MAP_PY="$PKG/scripts/build_arena_map.py"
mkdir -p "$PKG/maps"
if [[ -f "$MAP_PY" ]]; then
  echo "Generating ground-truth arena map via build_arena_map.py ..."
  if python3 "$MAP_PY" --out "$PKG/maps/lab_arena_gt"; then
    ok "Generated $PKG/maps/lab_arena_gt.{pgm,yaml}"
  else
    bad "build_arena_map.py failed"
  fi
else
  note "Missing $MAP_PY (optional GT map)"
fi

# Build overlay so rosrun/roslaunch resolve package scripts
if [[ ! -e "$REPO_ROOT/src/CMakeLists.txt" ]]; then
  ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "$REPO_ROOT/src/CMakeLists.txt"
  ok "Linked src/CMakeLists.txt (catkin toplevel)"
fi
echo "Building catkin workspace (catkin_make) ..."
if catkin_make -C "$REPO_ROOT"; then
  ok "catkin_make succeeded"
else
  bad "catkin_make failed"
fi

# env.sh (local only)
ENV_SH="$REPO_ROOT/env.sh"
cat > "$ENV_SH" << EOF
# Auto-generated by scripts/setup_noetic.sh — do not commit.
# Usage: source $ENV_SH
_REPO_ROOT="$REPO_ROOT"
# shellcheck source=/dev/null
source /opt/ros/noetic/setup.bash
if [[ -f "\${_REPO_ROOT}/devel/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "\${_REPO_ROOT}/devel/setup.bash"
else
  export ROS_PACKAGE_PATH="\${_REPO_ROOT}/src:\${ROS_PACKAGE_PATH}"
fi
# Avoid Gazebo hanging on the online model database
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="\${_REPO_ROOT}/src:\${GAZEBO_MODEL_PATH:-}"
EOF
chmod 644 "$ENV_SH"
ok "Wrote env.sh"

echo
echo "==== summary ===="
echo "PASS (${#pass[@]}): ${pass[*]:-}"
echo "FAIL (${#fail[@]}): ${fail[*]:-}"
echo "WARN (${#warn[@]}): ${warn[*]:-}"
echo
echo "Next (any machine after clone):"
echo "  ./scripts/setup_noetic.sh --install   # apt + clone stacks into src/ + build"
echo "  source $ENV_SH"
echo "  ./scripts/run_lab_nav.sh              # Gazebo lab_arena + A*/TEB + RViz 2D Nav Goal"
echo "Overlay repos: $SRC_REPOS -> $REPO_ROOT/src/{navigation,teb_local_planner,...}"

if ((${#fail[@]} > 0)); then
  exit 1
fi
exit 0

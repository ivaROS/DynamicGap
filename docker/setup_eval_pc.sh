#!/usr/bin/env bash
# Set up an il-arena container for long evals on a Linux PC (run on the host, not in a container).
# Creates its own container (never touches existing ones), puts the fork's dagger branch in it,
# builds dynamic_gap, and copies models and suites from the share folder if they are there.
# Deletes nothing. Safe to re-run: every step skips what is already done.
#
# Usage: docker/setup_eval_pc.sh [CONTAINER] [SHARE_DIR]
#   CONTAINER  default il_$USER     SHARE_DIR  default ~/il_share  (mounted as /root/share)
# Put models in SHARE_DIR/import/models/<name>/ and suite files in SHARE_DIR/import/suites/ first.
set -euo pipefail
NAME=${1:-il_$USER}
SHARE=$(realpath -m "${2:-$HOME/il_share}")
IMAGE=ghcr.io/ivaros/il-arena:latest
FORK=https://github.com/am-2003/DynamicGap
BRANCH=dagger
say() { echo "[setup] $*"; }

command -v docker >/dev/null || { say "Docker is not installed. Install Docker Engine (docs.docker.com/engine/install) or ask the PC's admin, then re-run."; exit 1; }
docker info >/dev/null 2>&1 || { say "Docker is installed but this user can't reach it (add the user to the docker group, or ask the admin)."; exit 1; }
mkdir -p "$SHARE/evals" "$SHARE/import"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then say "pulling $IMAGE (4.6 GB)"; docker pull "$IMAGE"; fi

if docker container inspect "$NAME" >/dev/null 2>&1; then
  say "container $NAME exists; starting it if stopped"
  docker start "$NAME" >/dev/null
else
  GPU=()
  if nvidia-smi >/dev/null 2>&1; then
    if docker run --rm --device nvidia.com/gpu=all "$IMAGE" true >/dev/null 2>&1; then GPU=(--device nvidia.com/gpu=all)
    elif docker run --rm --gpus all "$IMAGE" true >/dev/null 2>&1; then GPU=(--gpus all)
    fi
  fi
  if [ ${#GPU[@]} -eq 0 ]; then say "no working GPU access: CPU only (fine for evals; RViz renders in software)"; fi
  command -v xhost >/dev/null && xhost +local:root >/dev/null 2>&1 || true
  say "creating $NAME ${GPU[*]:-}"
  docker run -dit --name "$NAME" ${GPU[@]+"${GPU[@]}"} \
    -v "${NAME}_sessions:/root/il_data/il_gap_selection" -v "$SHARE:/root/share" \
    -e DISPLAY="${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix "$IMAGE" bash >/dev/null
fi

say "fork branch $BRANCH + build"
docker exec "$NAME" bash -lc "
  set -e; cd /root/arena_ws/src/planners/dynamic_gap
  git remote get-url fork >/dev/null 2>&1 || git remote add fork $FORK
  git fetch -q fork $BRANCH
  if [ \"\$(git branch --show-current)\" != $BRANCH ]; then
    git show-ref -q --verify refs/heads/$BRANCH && git switch -q $BRANCH || git switch -q -c $BRANCH --track fork/$BRANCH
  fi
  git pull -q --ff-only fork $BRANCH || echo 'not fast-forward: leaving the local branch as it is'
  cd /root/arena_ws && catkin build -s dynamic_gap 2>&1 | tail -n 3"

say "models and suites from the share (no overwriting)"
docker exec "$NAME" bash -lc "
  S=/root/arena_ws/src/arena/arena-rosnav/arena_bringup/configs/benchmark/suites
  [ -d /root/share/import/models ] && cp -rn /root/share/import/models/. /root/il_data/models/ || echo '  no share/import/models'
  [ -d /root/share/import/suites ] && cp -n /root/share/import/suites/*.yaml \$S/ 2>/dev/null || echo '  no share/import/suites'
  ls /root/il_data/models | grep -c . | xargs echo '  models in container:'"

say "il_check_install"
docker exec "$NAME" bash -ic "il_check_install" || true
say "done. Start a campaign with: docker/run_campaign.sh $NAME /root/arena_ws/src/planners/dynamic_gap/il_tools/eval_plans/hg_iwr_generalization.yaml 1/1"

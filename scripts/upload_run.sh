#!/usr/bin/env bash
# Copy a recorded run to the lab server over Tailscale. Safe to repeat: rsync resumes.
#   scripts/upload_run.sh              newest run
#   scripts/upload_run.sh <run folder>
source "$(dirname "$0")/env.sh" || exit 1
run="${1:-$(ls -td "$RUNS_DIR"/*/ 2>/dev/null | head -1)}"
[[ -d "$run" ]] || { echo "No run folder found in $RUNS_DIR."; exit 1; }
run="${run%/}"
echo "Uploading $run to $SERVER_SSH:$SERVER_RUNS_DIR/"
ssh "$SERVER_SSH" mkdir -p "$SERVER_RUNS_DIR" || exit 1
rsync -a --partial --info=progress2 "$run" "$SERVER_SSH:$SERVER_RUNS_DIR/" || exit 1
touch "$run/.uploaded"
echo "Done: $SERVER_RUNS_DIR/$(basename "$run")"

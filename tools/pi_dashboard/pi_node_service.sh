#!/bin/bash
# ExecStart of pi-node.service: runs pi_node with the arguments the dashboard
# wrote to ~/.config/motion/pi_node.env (PI_NODE_ARGS) and keeps the same
# evidence as a manual run: ~/evidence/<stamp>-console.log (commit, addresses,
# arguments, all output) and ~/evidence/<stamp>-pi_journal.csv.
# The output also goes to the systemd journal (journalctl -u pi-node).
set -u -f -o pipefail   # -f: no globbing when PI_NODE_ARGS is split into words
cd "$(dirname "$0")/../.." || exit 1
mkdir -p "$HOME/evidence"
STAMP=$(date +%Y%m%d-%H%M%S)
LOG="$HOME/evidence/$STAMP-console.log"
{
  echo "started by: pi-node.service (dashboard)"
  echo "commit: $(git log -1 --oneline 2>/dev/null || echo unknown)"
  ip -4 -br addr | grep -v "^lo"
  echo "args: ${PI_NODE_ARGS:-} --journal $HOME/evidence/$STAMP-pi_journal.csv"
} 2>&1 | tee "$LOG"
# exec: pi_node becomes the main process, so systemd's stop signal (SIGINT,
# like Ctrl+C) reaches it directly and its exit code is the unit's result.
# tee ignores INT/TERM (systemd signals the whole unit) so the final summary
# lines of pi_node still reach the log and the journal.
# shellcheck disable=SC2086 # word splitting of the validated argument list is intended
exec ./build/pi_node ${PI_NODE_ARGS:-} --journal "$HOME/evidence/$STAMP-pi_journal.csv" \
  > >(exec env --ignore-signal=INT --ignore-signal=TERM tee -a "$LOG") 2>&1

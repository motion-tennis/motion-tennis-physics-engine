#!/bin/bash
# Installs or updates the dashboard and its process control on the Pi. Idempotent:
# run it again after every update of tools/pi_dashboard. Needs sudo; run as the
# user that owns the checkout (the unit files assume user "user" and
# /home/user/motion-tennis-physics-engine).
#
#   cd ~/motion-tennis-physics-engine && tools/pi_dashboard/install_on_pi.sh
#
# What it does:
#   1. venvs: ~/dash-venv (protobuf) for the dashboard, ~/sim-venv (protobuf,
#      grpcio-tools) for the simulators tools/fake_*.py
#   2. systemd units: motion-dashboard.service (enabled), pi-node.service and
#      motion-sim@.service (installed, NOT enabled at boot)
#   3. polkit rule /etc/polkit-1/rules.d/50-motion-dashboard.rules: the dashboard
#      (user "user") may start/stop/restart exactly pi-node and the three simulator
#      units. polkit instead of sudo because the dashboard runs with
#      NoNewPrivileges=yes, which blocks sudo; polkit asks systemd over D-Bus.
#   4. ~/.config/motion and ~/evidence, then restarts the dashboard and checks it.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SVC_USER=user
if [ "$(id -un)" != "$SVC_USER" ] || [ "$REPO" != "/home/$SVC_USER/motion-tennis-physics-engine" ]; then
  echo "note: the unit files expect user '$SVC_USER' and /home/$SVC_USER/motion-tennis-physics-engine;" >&2
  echo "      you are $(id -un) in $REPO. Edit User=/paths in the *.service files first." >&2
  exit 1
fi
step() { printf '\n== %s\n' "$*"; }

step "Python environments"
[ -x "$HOME/dash-venv/bin/python" ] || python3 -m venv "$HOME/dash-venv"
"$HOME/dash-venv/bin/pip" install -q -r "$HERE/requirements.txt"
[ -x "$HOME/sim-venv/bin/python" ] || python3 -m venv "$HOME/sim-venv"
"$HOME/sim-venv/bin/pip" install -q -r "$REPO/tools/requirements.txt"
[ -x "$REPO/build/pi_node" ] || echo "warning: $REPO/build/pi_node is missing: build it before Start (see docs/integration-test.md)"

step "Unit tests"
"$HOME/dash-venv/bin/python" "$HERE/test_control.py" 2>&1 | tail -1

step "Folders"
mkdir -p "$HOME/.config/motion" "$HOME/evidence"
chmod 700 "$HOME/.config/motion"
chmod +x "$HERE/pi_node_service.sh"

step "systemd units"
changed=0
for unit in motion-dashboard.service pi-node.service motion-sim@.service; do
  if ! cmp -s "$HERE/$unit" "/etc/systemd/system/$unit"; then
    sudo install -m 644 "$HERE/$unit" "/etc/systemd/system/$unit"; changed=1; echo "installed $unit"
  fi
done
[ "$changed" = 1 ] && sudo systemctl daemon-reload
for unit in pi-node.service; do   # never at boot: started from the dashboard only
  if systemctl is-enabled -q "$unit" 2>/dev/null; then sudo systemctl disable "$unit"; fi
done
sudo systemctl enable -q motion-dashboard.service
for f in /etc/systemd/system/pi-node.service /etc/systemd/system/motion-sim@.service; do
  sudo systemd-analyze verify "$f" 2>&1 | grep -v "^$" || true
done

step "polkit rule"
RULE=/etc/polkit-1/rules.d/50-motion-dashboard.rules
if ! cmp -s "$HERE/motion-dashboard.rules" "$RULE"; then
  sudo install -m 644 "$HERE/motion-dashboard.rules" "$RULE"
  echo "installed $RULE (polkit reloads rules by itself)"
  sleep 1
fi
# A real test of the rule: stopping an inactive simulator unit is harmless and
# fails with "Access denied" / "Interactive authentication required" without it.
if systemctl --no-ask-password stop motion-sim@fake_camera.service; then
  echo "ok: user $SVC_USER may control the units without a password"
else
  echo "ERROR: the polkit rule does not apply; check: journalctl -u polkit -n 20" >&2
  exit 1
fi

step "Restart the dashboard"
sudo systemctl restart motion-dashboard.service
for _ in $(seq 1 30); do
  if curl -fsS -o /dev/null http://127.0.0.1:8080/api/health; then break; fi
  sleep 0.5
done
curl -fsS http://127.0.0.1:8080/api/health && echo
curl -fsS http://127.0.0.1:8080/api/control | "$HOME/dash-venv/bin/python" -c \
  'import json,sys; d=json.load(sys.stdin); print("process control available:", d["available"], "| pi_node:", d["pi_node"]["state"])'
echo "done: open http://$(hostname -I | awk '{print $1}'):8080/#setup"

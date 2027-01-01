#!/usr/bin/env bash
# OpenFleet Air-Gapped A/B OTA Boot Watchdog (Jetson Orin Nano / Raspberry Pi 5)
# Launches fleet-edge-agent from the active A/B slot and rolls back automatically
# if a newly staged OTA binary exits before confirming health.

set -euo pipefail

OTA_ROOT="${OPENFLEET_OTA_ROOT:-/opt/openfleet/ota}"
OTA_CLI="${OPENFLEET_OTA_CLI:-/usr/local/bin/fleet-ota-cli}"
HEALTH_GRACE_SEC="${OPENFLEET_HEALTH_GRACE_SEC:-20}"

active_slot_dir() {
  local slot
  slot="$(python3 -c "import json; print(json.load(open('${OTA_ROOT}/active_slot.json'))['active_slot'])")"
  echo "${OTA_ROOT}/${slot}"
}

SLOT_DIR="$(active_slot_dir)"
BIN="${SLOT_DIR}/fleet-edge-agent"
if [[ ! -x "${BIN}" ]]; then
  echo "[OTA-WATCHDOG] Missing executable ${BIN}; attempting rollback..." >&2
  "${OTA_CLI}" rollback --ota-root "${OTA_ROOT}" --reason "missing_slot_binary"
  SLOT_DIR="$(active_slot_dir)"
  BIN="${SLOT_DIR}/fleet-edge-agent"
fi

START_TS="$(date +%s)"
set +e
"${BIN}" --ota-root "${OTA_ROOT}" "$@"
EXIT_CODE=$?
set -e
END_TS="$(date +%s)"
UPTIME="$((END_TS - START_TS))"

if [[ ${EXIT_CODE} -ne 0 && ${UPTIME} -lt ${HEALTH_GRACE_SEC} ]]; then
  echo "[OTA-WATCHDOG] Agent exited (${EXIT_CODE}) after ${UPTIME}s (<${HEALTH_GRACE_SEC}s); checking rollback..." >&2
  "${OTA_CLI}" rollback --ota-root "${OTA_ROOT}" --reason "early_exit_${EXIT_CODE}_after_${UPTIME}s"
fi

exit "${EXIT_CODE}"

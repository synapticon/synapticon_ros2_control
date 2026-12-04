#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2025-2026 Synapticon GmbH
# Copyright (c) 2026 b-robotized GmbH

# drive_commission refuses incomplete or wrong options with exit code 2, and a HAL without SDO access with 1.
# Usage: test_drive_commission_options.sh <path to drive_commission>

set -u
failed=0
expect() {
  local wanted=$1
  shift
  "$TOOL" "$@" >/dev/null 2>&1
  local status=$?
  if [ "$status" -ne "$wanted" ]; then
    echo "expected exit code $wanted, got $status: $*"
    failed=1
  fi
}

TOOL=$1
expect 2 commission --hal mock_cia402
expect 2 units --hal mock_cia402
expect 2 units --to 0.5rpm --hal mock_cia402
expect 2 units --to 0x12345678 --hal mock_cia402
expect 2 units --to 0.01rpm --store --hal mock_cia402
expect 2 show --apply --hal mock_cia402
expect 2 show --to rpm --hal mock_cia402
expect 2 show --ring-position 65536 --hal mock_cia402
expect 2 torque-sensor --to rpm --hal mock_cia402
expect 2 show
expect 1 show --hal mock_cia402
expect 1 units --to 0.01rpm --apply --hal mock_cia402
expect 1 torque-sensor --hal mock_cia402
exit "$failed"

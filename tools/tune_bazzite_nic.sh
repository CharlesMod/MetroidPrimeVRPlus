#!/usr/bin/env bash
# Low-latency Ethernet NIC tuning for Bazzite / Linux VR streaming (e.g. Sprinter RTL8125 2.5GbE).
# Disables RX/TX interrupt coalescing so Quest 3 pose packets & AV1 slices never wait in NIC batches.
set -euo pipefail

IFACE="${1:-$(ip -o link show | awk -F': ' '$2 ~ /^(en|eth)/ {print $2; exit}')}"
if [[ -z "${IFACE}" ]]; then
    echo "Usage: sudo $0 <ethernet-interface>"
    exit 1
fi

echo "Tuning ${IFACE} for ultra-low-latency VR streaming..."
ethtool -C "${IFACE}" rx-usecs 0 tx-usecs 0 2>/dev/null || echo "Note: NIC does not support manual coalescing override"
ethtool -K "${IFACE}" gro off lro off 2>/dev/null || true
echo "Done. Current coalescing settings on ${IFACE}:"
ethtool -c "${IFACE}" 2>/dev/null | grep -E "rx-usecs|tx-usecs" || true

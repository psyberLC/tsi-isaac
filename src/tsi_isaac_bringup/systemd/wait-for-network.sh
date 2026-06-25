#!/usr/bin/env bash
#
# wait-for-network.sh
# ===================
# Pre-launch guard for the tsi-isaac systemd service.
#
# The robot connects as a WiFi CLIENT to an external access point.
# web_node binds 0.0.0.0:8080; if the stack starts before the WiFi
# join + DHCP have completed, that bind can fail or the UI is
# unreachable. systemd's network-online.target is not reliable
# enough on its own (it varies across distros / JetPack releases),
# so this script is a second, explicit guard:
#
#   it blocks until a non-loopback interface has a routable IPv4
#   address, then exits 0 -- or exits non-zero after a timeout so a
#   genuinely network-less boot fails VISIBLY in journalctl rather
#   than hanging forever.
#
# It is intentionally verbose: on a headless robot, journalctl is
# the only window into a failed boot.
#
# Exit codes:  0 = network ready   1 = timed out

set -u

TIMEOUT_SEC="${TSI_NET_TIMEOUT:-60}"   # max wait
GRACE_SEC="${TSI_NET_GRACE:-3}"        # settle time after IP appears
POLL_SEC=2

echo "wait-for-network: waiting up to ${TIMEOUT_SEC}s for a routable IPv4..."

deadline=$(( $(date +%s) + TIMEOUT_SEC ))

have_ip() {
    # An address on any interface that is NOT loopback and NOT a
    # link-local 169.254.x.x (DHCP-failed) address. `ip -4 route`
    # having a default route is an even stronger signal, but a
    # global-scope address is the minimum web_node needs to bind.
    ip -4 -o addr show scope global 2>/dev/null \
        | grep -v ' lo ' \
        | grep -vq ' 169\.254\.'
    return $?
}

while true; do
    if have_ip; then
        addr=$(ip -4 -o addr show scope global 2>/dev/null \
               | grep -v ' lo ' | awk '{print $2" "$4}' | head -1)
        echo "wait-for-network: network ready -- ${addr}"
        # Brief grace period: an interface having an IP does not mean
        # DDS discovery has fully settled. The launch tolerates late
        # discovery (nodes retry), but a few seconds of slack here is
        # cheap insurance against web_node racing the bind.
        echo "wait-for-network: ${GRACE_SEC}s grace for DDS to settle..."
        sleep "${GRACE_SEC}"
        exit 0
    fi

    now=$(date +%s)
    if [ "${now}" -ge "${deadline}" ]; then
        echo "wait-for-network: TIMEOUT after ${TIMEOUT_SEC}s -- no" \
             "routable IPv4 found." >&2
        echo "wait-for-network: current interfaces:" >&2
        ip -4 -o addr show 2>/dev/null >&2 || true
        echo "wait-for-network: the stack will start anyway, but" \
             "web_node may be unreachable until the network comes up." >&2
        # Exit 1: the service is configured to start the stack anyway
        # (see the unit file) -- a timeout should not permanently
        # block a robot whose network is merely slow or absent.
        exit 1
    fi

    echo "wait-for-network: no routable IPv4 yet, retrying in ${POLL_SEC}s..."
    sleep "${POLL_SEC}"
done

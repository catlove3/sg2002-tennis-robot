#!/bin/sh
# R07S uses only the frozen, local akars and stock model. One on-device
# preparation command schedules the next cold start. No motion on install.
set -eu
cd /root/single
umask 077
validate() {
    case "$1" in ''|-*|*[!A-Za-z0-9_-]*) echo 'Invalid trial ID'; exit 2;; esac
    [ "${#1}" -le 32 ] || exit 2
    [ ! -e "$1.csv" ] && [ ! -e "$1.log" ] || { echo 'Use a fresh trial ID'; exit 2; }
}
case "${1:-status}" in
    status)
        if [ -f next ]; then echo "Pending $(cat next)"; else echo 'No pending run'; fi
        ./akars check-config single.toml ;;
    once)
        [ "$#" = 2 ] && [ ! -e next ] || { echo 'Expected once TRIAL_ID, check status'; exit 2; }
        validate "$2"
        ./akars check-config single.toml
        printf '%s\n' "$2" > pending.tmp
        mv pending.tmp next
        sync
        [ "$(cat next)" = "$2" ]
        echo "R07S_NEXT_BOOT $2" ;;
    cancel)
        if [ -f next ]; then mv next cancelled; sync; fi
        echo 'R07S_OFF' ;;
    boot)
        [ -f next ] || exit 0
        mv next used
        sync
        [ ! -e next ] || exit 1
        id=$(cat used)
        validate "$id"
        [ ! -e /run/akars.pid ] || exit 1
        echo "R07S_ONCE $id"
        # Fixed options, never source a user-controlled file or execute a slot.
        rc=0
        ./akars /root/yolov8n_tennis_v4.cvimodel --config single.toml \
            --camera /dev/cvi-usb-camera0 --motor /dev/ttyS1 --arm /dev/ttyS2 \
            --direct-input --single-ball --tracking kalman --brake-lead-ms 65 \
            --require-motor-ack --wheel-status --require-grip --time-limit-s 45 \
            --trace "$id.csv" > "$id.log" 2>&1 || rc=$?
        echo "R07S_EXIT $rc" >> "$id.log"
        sync
        exit "$rc" ;;
    *) echo 'status | once TRIAL_ID | cancel'; exit 2 ;;
esac

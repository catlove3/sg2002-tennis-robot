#!/bin/sh
echo 'P2_START R09'
/bin/sh /root/run.sh
echo 'P2_DEBUG_READY R09'
/etc/init.d/starry-sync
AKARS_SERVO_LOG=1 AKARS_BUCKET_LOG=1 /usr/bin/p2wifi --serve </dev/null &

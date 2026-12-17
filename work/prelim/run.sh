#!/bin/sh
# Auto mode runs once before Wi-Fi starts. Manual mode waits.
AKARS_SERVO_LOG=1 AKARS_BUCKET_LOG=1 /usr/bin/p2wifi --boot </dev/null

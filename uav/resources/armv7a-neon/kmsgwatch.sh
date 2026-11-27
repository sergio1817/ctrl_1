#!/bin/sh
# Keeps the kernel messages of the AR.Drone 2 across reboots (battery changes).
#
# syslogd writes them with the date in /var/log/messages, which is in RAM: this copies the new
# kernel lines to $LOG every 5 s, so rare events can be dated afterwards against the ctrl1
# console and the logs (e.g. 27/11: I2C hang of the bottom camera after an emergency stop,
# Wi-Fi re-association 10 s later, ground station link lost).
#
#   kmsgwatch.sh            start in the background (one copy per boot)
#   kmsgwatch.sh mark TEXT  write a dated marker line (the launch script marks ctrl1 runs)
#
# $LOG is capped at 128 kB (the previous one is kept as $LOG.old); /home has little room.

LOG=${KMSGWATCH_LOG:-/home/root/sergio/kmsgwatch.log}
PIDFILE=/tmp/kmsgwatch.pid
MAX=131072

if [ "$1" = "mark" ]; then
  shift
  echo "$(date '+%b %d %H:%M:%S') ---- $*" >> "$LOG"
  exit 0
fi

if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  exit 0
fi

(
  trap '' INT HUP
  echo "$(date '+%b %d %H:%M:%S') ---- boot $(cut -d' ' -f1 /proc/uptime) s ago, kmsgwatch started" >> "$LOG"
  # lines already there, without the boot messages (all stamped with the first second)
  first=$(grep -m 1 ' kernel: ' /var/log/messages 2>/dev/null | cut -c1-15)
  grep ' kernel: ' /var/log/messages 2>/dev/null | grep -v "^$first" | grep -v 'read_persistent_clock: WRAP' >> "$LOG"
  done=$(grep -c ' kernel: ' /var/log/messages 2>/dev/null)
  [ -z "$done" ] && done=0
  while true; do
    sleep 5
    total=$(grep -c ' kernel: ' /var/log/messages 2>/dev/null)
    [ -z "$total" ] && total=0
    # syslogd rotated the file: start again from its first line
    [ "$total" -lt "$done" ] && done=0
    if [ "$total" -gt "$done" ]; then
      grep ' kernel: ' /var/log/messages | tail -n $((total - done)) | grep -v 'read_persistent_clock: WRAP' >> "$LOG"
      done=$total
    fi
    if [ "$(wc -c < "$LOG")" -gt $MAX ]; then
      mv "$LOG" "$LOG.old"
    fi
  done
) > /dev/null 2>&1 &
echo $! > "$PIDFILE"

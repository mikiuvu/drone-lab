#!/bin/sh
out="$1"; max="$2"
printf '%s\n' "up_s memavail_kb cpu_user cpu_nice cpu_system cpu_idle cpu_iowait cpu_irq cpu_softirq cpu_steal thermal0_mdeg loadavg1" > "$out"
i=0
while [ "$i" -lt "$max" ]; do
  up=$(cut -d' ' -f1 /proc/uptime)
  ma=$(awk '/^MemAvailable:/{print $2}' /proc/meminfo)
  cpu=$(awk '/^cpu /{print $2, $3, $4, $5, $6, $7, $8, $9; exit}' /proc/stat)
  th=$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)
  la=$(cut -d' ' -f1 /proc/loadavg)
  printf '%s\n' "$up $ma $cpu $th $la" >> "$out"
  i=$((i+1))
  sleep 0.5
done

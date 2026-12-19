#!/bin/sh
pid="$1"; want_start="$2"; out="$3"; max="$4"
printf '%s\n' "up_s p_utime p_stime p_rss_kb p_hwm_kb memavail_kb cpu_user cpu_nice cpu_system cpu_idle cpu_iowait cpu_irq cpu_softirq cpu_steal thermal0_mdeg loadavg1" > "$out"
i=0
while [ "$i" -lt "$max" ]; do
  up=$(cut -d' ' -f1 /proc/uptime)
  pt=$(awk '{print $14, $15, $22}' "/proc/$pid/stat" 2>/dev/null)
  if [ -z "$pt" ]; then
    printf '%s\n' "$up - - - - - - - - - - - - - - -" >> "$out"
    break
  fi
  ptu=$(printf '%s' "$pt" | cut -d' ' -f1)
  pts=$(printf '%s' "$pt" | cut -d' ' -f2)
  ptst=$(printf '%s' "$pt" | cut -d' ' -f3)
  if [ "$ptst" != "$want_start" ]; then
    printf '%s\n' "$up - - - - - - - - - - - - - - -" >> "$out"
    break
  fi
  rss=$(awk '/^VmRSS:/{r=$2} /^VmHWM:/{h=$2} END{print r, h}' "/proc/$pid/status" 2>/dev/null)
  r=$(printf '%s' "$rss" | cut -d' ' -f1)
  h=$(printf '%s' "$rss" | cut -d' ' -f2)
  [ -n "$r" ] || r=-
  [ -n "$h" ] || h=-
  ma=$(awk '/^MemAvailable:/{print $2}' /proc/meminfo)
  cpu=$(awk '/^cpu /{print $2, $3, $4, $5, $6, $7, $8, $9; exit}' /proc/stat)
  th=$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)
  la=$(cut -d' ' -f1 /proc/loadavg)
  printf '%s\n' "$up $ptu $pts $r $h $ma $cpu $th $la" >> "$out"
  i=$((i+1))
  sleep 0.5
done

#!/bin/bash
# Biyobot simulasyon durumu: gzserver, robot basina konum + surecler.
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
alive() { pgrep -f -- "$1( |\$)" >/dev/null; }
if pgrep -x gzserver >/dev/null; then echo "gzserver: CANLI (pid $(pgrep -x gzserver))"
else echo "gzserver: KAPALI"; exit 1; fi
robots=$(ls /tmp/biyobot/ 2>/dev/null | grep -o '^biyobot_[0-9]*\.urdf' | sed 's/\.urdf//' | sort -t_ -k2 -n)
[ -z "$robots" ] && { echo "Hic bocek yok."; exit 0; }
printf "%-11s %-22s %s\n" ROBOT "KONUM (x y z)" "bocek rsp"
for ns in $robots; do
    pose=$(gz model -m "$ns" -p 2>/dev/null | head -1 | awk '{printf "%.2f %.2f %.3f", $1,$2,$3}')
    s=""
    for p in "bug_process.py.* $ns" "__ns:=/$ns"; do
        alive "$p" && s+="  +   " || s+="  -   "
    done
    z=$(echo "$pose" | awk '{print $3}')
    warn=""; awk "BEGIN{exit !($z < -0.05)}" && warn="  <-- ZEMINE GOMULDU"
    printf "%-11s %-22s %s%s\n" "$ns" "$pose" "$s" "$warn"
done
errs=$(grep -l "Traceback" ${BIYOBOT_WS:-$HOME/biyobot_ws}/logs/*.log 2>/dev/null)
[ -n "$errs" ] && echo "Python hatasi olan loglar: $errs"
exit 0

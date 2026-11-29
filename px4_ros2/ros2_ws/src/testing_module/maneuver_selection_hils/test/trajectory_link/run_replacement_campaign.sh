#!/usr/bin/env bash
# Test-side only: six unique physical-Pi/SILS flights, archive, then a 24+6 report.
set -eu
hils=${1:?}; series=${2:?}; new=${3:?}; plan=${4:?}; rootfs=${5:?}
scripts="$new/setup"
result="$hils/result"
state="$result/summary/$series/progress.json"
on_exit() {
    rc=$?
    if ((rc)); then
        notify-send -a '군집비행 시험' -u critical -t 0 '24+6 시험 확인 필요' "중단 사유: $state 또는 systemd 실행 로그" || true
    fi
}
trap on_exit EXIT
/usr/bin/python3 "$hils/test/trajectory_link/run_random_series.py" "$plan" "$series" &
runner=$!
while [[ ! -s "$state" ]] && kill -0 "$runner" 2>/dev/null; do sleep 1; done
if [[ ! -s "$state" ]]; then wait "$runner"; exit 1; fi
/usr/bin/python3 "$scripts/archive_random_series.py" --result "$result" --archive "$new" --rootfs "$rootfs" --plan "$plan" --series "$series" &
arch=$!
rstatus=0; astatus=0
wait "$runner" || rstatus=$?
wait "$arch" || astatus=$?
if ((rstatus || astatus)); then exit 1; fi
/usr/bin/python3 "$scripts/replacement_cohort.py" report "$new"
result_line=$(jq -r '.populations.combined | "전체 \(.total)회 · 200초 평가 \(.evaluated)회 · 10 m 충족 \(.safe)회"' "$new/combined30_final.json")
notify-send -a '군집비행 시험' -u critical -t 0 '24+6 통합 시험·분석 완료' "$result_line. $new/combined30_final.txt" || true

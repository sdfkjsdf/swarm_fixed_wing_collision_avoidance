"""Summarize archived zero-injection flights offline, keeping mission failures in the denominator."""
import argparse
import hashlib
import json
from pathlib import Path
from statistics import median


def read(path):
    return json.loads(path.read_text())


def replace(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(data)
    tmp.replace(path)


def report(archive, state_path, final):
    state = read(state_path)
    index = read(archive / "index.json")
    plan = archive / "initial_conditions.json"
    if not (hashlib.sha256(plan.read_bytes()).hexdigest() == state["plan_sha256"] == index["plan_sha256"]):
        raise ValueError("plan hash mismatch")
    cases = state["cases"]
    planned = [x["case_id"] for x in read(plan)["cases"]]
    ids = [x["case_id"] for x in cases]
    if ids != planned[:len(ids)] or state["completed"] != len(ids) or state["requested_added_delay_ms"] != 0:
        raise ValueError("inconsistent series or initial-condition list")
    if final and not (ids == planned and state["stage"] == index["flight_stage"] == "complete" and
                      index.get("integrity") and not index["archive_errors"] and
                      index["archived"] == len(ids) and len(index["cases"]) == len(ids) and
                      all(len(x["ulogs"]) == 5 for x in index["cases"]) and (archive/"sha256.json").is_file()):
        raise ValueError("final results require complete flight outcomes and verified archives")
    scored, no_entry = [], []
    end_active = []
    for c in cases:
        if c["flight_status"] == "formation_not_reached" and c["safety_pass"] is None:
            no_entry.append(c)
        elif c["flight_status"] == "scored" and isinstance(c["safety_pass"], bool):
            scored.append(c)
            s = read(archive / f"case_{c['case_id']:02d}/summary/link_test/score.json")
            if s["run"] != c["run"] or s["measurement_window_s"] != 200:
                raise ValueError("mismatched score or incomplete window")
            if any(v["active_at_end"] for v in s["execution_requests"].values()):
                end_active.append(c["case_id"])
        else:
            raise ValueError("unexpected or ambiguous outcome")
    failed = [x for x in scored if not x["safety_pass"]]
    n = len(scored)
    passed = n - len(failed)
    key = lambda v: f"{v:.2f}"
    text = ["무인기 5대 무작위 초기 배치 시험 · " + ("최종 분석" if final else "중간 분석"),
            f"무지연 주입 대조군(실제 Wi-Fi 지연은 포함). 계획 {len(planned)}회, 결과 확정 {len(cases)}회.",
            f"5대 모두 군집 제어에 진입해 200초 평가: {n}회. 군집 진입 실패: {len(no_entry)}회.",
            f"200초 평가 중 모든 기체 쌍의 최소 3차원 거리 ≥10 m: {passed}/{n}회. 위반: {len(failed)}회.",
            f"군집 진입과 200초 안전거리를 모두 충족: 결과가 확정된 배치 {len(cases)}개 중 {passed}개.",
            "판정은 공통 군집 진입 이후 0.1초 간격 기록 기준이다. 지상 시작 배치만 10 m 초과로 제한했다."]
    measures = {}
    if scored:
        worst = min(scored, key=lambda x:x["min_m"])
        text += ["", "안전거리", f"배치별 최소거리 중앙값 {key(median(x['min_m'] for x in scored))} m. "
                 f"전체 최저 {key(worst['min_m'])} m: {worst['case_id']}번, 기체 "
                 f"{worst['closest_pair']}, 공통 진입 후 {worst['closest_time_s']:.1f}초."]
    for x in failed:
        text += [f"  {x['case_id']}번: 지상 배치 {key(x['spawn_min_m'])} m → 군집 진입 시 "
                 f"{key(x['formation_start_min_m'])} m → 최저 {key(x['min_m'])} m "
                 f"({x['closest_time_s']:.1f}초, 기체 {x['closest_pair']}). 10 m 미만 누적 {x['under_10_s']:.1f}초."]
    if failed:
        text += [f"위반 {len(failed)}회 중 {sum(x['formation_start_min_m'] < 10 for x in failed)}회는 "
                 "군집 제어 시작 시점부터 이미 10 m 미만이었다. 이 구분은 위반 시점을 설명하며 원인을 단정하지 않는다."]
    if scored:
        text += ["", "군집 성능 · 200초 평가가 가능한 배치 기준"]
        for field, label, unit in [
                ("end_course_spread_deg", "종료 시 기체 간 최대 진행방향 차이", "°"),
                ("end_velocity_sigma_mps", "종료 시 속도벡터 표준편차", " m/s"),
                ("last20s_max_velocity_sigma_mps", "마지막 20초간 속도벡터 표준편차 최댓값", " m/s"),
                ("end_diameter_m", "종료 시 군집 직경", " m")]:
            largest = max(scored, key=lambda x: x[field])
            measures[field] = dict(median=median(x[field] for x in scored),
                                   maximum=largest[field], maximum_case=largest["case_id"])
            text.append(f"{label}: 중앙값 {key(measures[field]['median'])}{unit}, 최대 {key(largest[field])}{unit} "
                        f"({largest['case_id']}번).")
        text += [f"마지막에 회피 실행 요청이 켜져 있던 기체가 있는 배치: {len(end_active)}/{n}회 "
                 f"({', '.join(map(str,end_active)) or '없음'}).",
                 "비행 방향과 속도 일치도는 연속 지표로 제시한다. 별도로 정하지 않은 수렴 합격선을 적용하지 않았다."]
    for x in no_entry:
        text += ["", f"{x['case_id']}번 미진입: 5대 중 {len(x['formation_entered_ids'])}대 진입; "
                 f"rosbag {x['recorded_bag_s']:.1f}초. 공통 200초가 없어 안전거리·종료 군집 지표를 점수화하지 않았다."]
        sim = archive/f"case_{x['case_id']:02d}/log/simulation.log"
        if sim.is_file() and b"Quad-chute triggered" in sim.read_bytes():
            text.append("  PX4에 Quad-chute 보호 작동이 기록됐다. 이 로그만으로 최초 고장 원인이나 기체 수를 단정하지 않는다.")
    if final:
        text += ["", f"기록 보존: rosbag {len(ids)}세트, PX4 ULog {sum(len(x['ulogs']) for x in index['cases'])}개. "
                 "SQLite 무결성·메시지 수 확인 및 SHA-256 목록 작성 완료."]
    result = dict(final=final, planned=len(planned), classified=len(cases), evaluable=n, safety_pass=passed,
                  safety_fail_ids=[x["case_id"] for x in failed], nonformation_ids=[x["case_id"] for x in no_entry],
                  formation_stats=measures, avoidance_request_active_at_end_ids=end_active)
    name = "analysis_final" if final else "analysis_interim"
    replace(archive / (name+".txt"), "\n".join(text)+"\n")
    replace(archive / (name+".json"), json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    replace(archive / "analysis_latest.txt", "\n".join(text)+"\n")
    print(f"10 m 충족 {passed}/{n}회 · 군집 진입 실패 {len(no_entry)}회" +
          (f" · 최저 {key(worst['min_m'])} m" if scored else ""))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("state", type=Path)
    p.add_argument("--final", action="store_true")
    args = p.parse_args()
    report(args.archive, args.state, args.final)

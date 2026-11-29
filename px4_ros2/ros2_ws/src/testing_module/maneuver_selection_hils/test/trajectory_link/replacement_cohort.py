"""Freeze a 24+6 cohort, then report it separately from the original 30 flights."""
import argparse
import hashlib
import json
from pathlib import Path
from statistics import median


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def live(new, state_path):
    """Present a single report link while flying, then the verified final result."""
    import time
    manifest = read(new/"selection_manifest.json")
    base = {c["case_id"]: c for c in read(Path(manifest["original"])/"flight_results.json")["cases"]}
    target = new/"combined30.txt"
    def emit(text):
        tmp=target.with_suffix(".writing")
        tmp.write_text(text)
        tmp.replace(target)
    while True:
        if (new/"combined30_final.txt").exists():
            emit((new/"combined30_final.txt").read_text())
            return
        state = read(state_path)
        done = {c["case_id"]:c for c in state["cases"]}
        rows=[(a, (base if a["source"]=="original" else done).get(a["source_case"])) for a in manifest["slots"]]
        measured=[c for a,c in rows if c and c["flight_status"]=="scored"]
        text=["24+6 통합 평가 · 진행 중 (최종 결과 아님)",f"신규 결과 확정 {len(done)}/6. 기존 24개 비행은 재실행하지 않음.",
              f"현재 확정된 {24+len(done)}개 중 군집 진입 후 200초 평가 {len(measured)}개, 10 m 충족 {sum(c['safety_pass'] for c in measured)}개.",
              "진입하지 못한 비행은 성공으로 계산하지 않음. 신규 6개는 실패해도 재선정하지 않음.",""]
        for a,c in rows:
            if a["source"]!="new": continue
            outcome = ((f"최소거리 {c['min_m']:.2f} m, 10 m 미만 {c['under_10_s']:.1f}초" if c["flight_status"]=="scored" else "5대 공통 군집 미진입") if c else
                       ("시험 중" if state["current_case"]==a["source_case"] else "대기"))
            text.append(f"배치 {a['slot']:02d} · seed {a['seed']}: {outcome}")
        if state["stage"]=="stopped_for_review":
            text.append("시험 중단: "+str(state["note"]))
        if state["stage"]=="complete":
            text.append("6회 비행 종료. 원본 로그 검증 및 최종 집계 대기.")
        emit("\n".join(text)+"\n")
        if state["stage"]=="stopped_for_review": return
        time.sleep(20)


def freeze(base, new, plan):
    old = read(base / "flight_results.json")
    layout = read(plan)
    previous_plan = read(base / "initial_conditions.json")
    if old["stage"] != "complete" or len(old["cases"]) != 30 or not read(base / "index.json").get("integrity"):
        raise ValueError("baseline is incomplete")
    if ({k:v for k,v in layout.items() if k!="cases"} != {k:v for k,v in previous_plan.items() if k!="cases"}
            or [x["case_id"] for x in layout["cases"]] != list(range(1,7))
            or [x["seed"] for x in layout["cases"]] != list(range(previous_plan["cases"][-1]["seed"]+1,previous_plan["cases"][-1]["seed"]+7))):
        raise ValueError("unexpected replacement layouts")
    # Only use the availability and geometry of the common starting state.
    # Do not read outcome, minimum distance during flight, or final flocking to choose slots.
    ranked = sorted(old["cases"], key=lambda c: (c.get("formation_start_min_m") is not None,
                               c.get("formation_start_min_m") or 0, c["case_id"]))
    replace_ids = sorted(c["case_id"] for c in ranked[:6])
    assignments = {slot: i+1 for i, slot in enumerate(replace_ids)}
    manifest = dict(original=str(base), new=str(new), plan=str(plan),
        original_results_sha256=sha(base/"flight_results.json"), replacement_plan_sha256=sha(plan),
        selection="Replace cases without a common Formation entry first; next, the smallest distances at common entry; tie: original case ID. No after-entry score used. Retain all six replacement outcomes without further draws.",
        slots=[dict(slot=c["case_id"], source="new" if c["case_id"] in assignments else "original",
                    source_case=assignments.get(c["case_id"], c["case_id"]),
                    seed=(layout["cases"][assignments[c["case_id"]]-1]["seed"] if c["case_id"] in assignments else c["seed"])) for c in old["cases"]])
    path = new/"selection_manifest.json"
    with path.open("x") as f:
        json.dump(manifest, f, indent=2)
        f.write("\n")
    print("Frozen replacements:", replace_ids, flush=True)


def summarize(new):
    m = read(new/"selection_manifest.json")
    base = Path(m["original"])
    if sha(base/"flight_results.json") != m["original_results_sha256"] or sha(new/"initial_conditions.json") != m["replacement_plan_sha256"]:
        raise ValueError("input changed since selection")
    states = {}; indexes = {}
    for tag, folder, n in [("original",base,30),("new",new,6)]:
        s = read(folder/"flight_results.json"); ix = read(folder/"index.json")
        if (s["stage"] != "complete" or s["completed"] != n or ix["archived"] != n or not ix.get("integrity")
                or ix["archive_errors"] or not (folder/"sha256.json").is_file() or s["plan_sha256"]!=ix["plan_sha256"]):
            raise ValueError(f"{tag}: archive not finalized")
        states[tag] = {c["case_id"]:c for c in s["cases"]}
        indexes[tag] = {c["run"]:c for c in ix["cases"]}
    rows = []
    for a in m["slots"]:
        tag = a["source"]; c = states[tag][a["source_case"]]
        entry = indexes[tag][c["run"]]
        if a["seed"] != c["seed"] or len(entry["ulogs"])!=5:
            raise ValueError("lineage mismatch")
        folder = (new if tag=="new" else base)/entry["folder"]
        rows.append(dict(**a, flight=c, flight_archive=str(folder)))
    if sorted(x["slot"] for x in rows)!=list(range(1,31)) or len({x["flight"]["run"] for x in rows})!=30 or sum(x["source"]=="new" for x in rows)!=6:
        raise ValueError("invalid cohort membership")
    def stats(rows):
        scored = [r for r in rows if r["flight"]["flight_status"]=="scored"]
        ok = [r for r in scored if r["flight"]["safety_pass"] is True]
        w = min(scored,key=lambda r:r["flight"]["min_m"]) if scored else None
        return dict(total=len(rows),evaluated=len(scored),safe=len(ok),
                    nonentry=[r["slot"] for r in rows if r not in scored],
                    violations=[r["slot"] for r in scored if r not in ok],
                    worst_slot=w["slot"] if w else None, minimum_m=w["flight"]["min_m"] if w else None,
                    under_10_s=sum(r["flight"]["under_10_s"] for r in scored),
                    median_min_m=median(r["flight"]["min_m"] for r in scored) if scored else None,
                    end_course_median_deg=median(r["flight"]["end_course_spread_deg"] for r in scored) if scored else None,
                    end_sigma_median_mps=median(r["flight"]["end_velocity_sigma_mps"] for r in scored) if scored else None)
    populations = {tag:stats([r for r in rows if r["source"]==tag]) for tag in ("original","new")}
    populations["combined"]=s=stats(rows)
    target=new/"combined30_final.json"
    tmp=target.with_suffix(".tmp"); tmp.write_text(json.dumps(dict(populations=populations,cases=rows),ensure_ascii=False,indent=2)+"\n"); tmp.replace(target)
    fmt=lambda x: "해당 없음" if x is None else f"{x:.2f}"
    text=["무작위 초기조건 SILS · 24개 기존 비행 + 6개 신규 비행 통합 결과","",
          "기존 30회의 결과(진입 및 200초 안전거리 충족 27/30)는 수정하지 않았다.",
          "교체는 최초 시험의 군집 진입 여부와 진입 시 최소거리로 선정했다. 새 6회는 결과와 관계없이 포함했다.",
          "따라서 다음 수치는 재구성한 평가군의 결과이며 독립적으로 새로 무작위 추출한 30회의 성공률이 아니다.",""]
    for k,label in [("original","유지한 기존 비행"),("new","새로 비행한 배치"),("combined","통합")]:
        x=populations[k]; text.append(f"{label}: {x['total']}회 중 군집 진입 후 200초 평가 {x['evaluated']}회, 10 m 충족 {x['safe']}회.")
    text += ["",f"통합 최저 {fmt(s['minimum_m'])} m ({s['worst_slot']}번), 배치별 최소거리 중앙값 {fmt(s['median_min_m'])} m.",
             f"종료 시 최대 진행방향 차이 중앙값 {fmt(s['end_course_median_deg'])}°, 속도벡터 표준편차 중앙값 {fmt(s['end_sigma_median_mps'])} m/s.",
             f"10 m 위반 배치: {s['violations'] or '없음'}. 군집 미진입 배치: {s['nonentry'] or '없음'}.",
             "공통 군집 진입 후 0.1초 간격 측정. 인위적 지연 주입 없음. 비행 전 구간의 안전 보장을 의미하지 않는다.",
             "", "신규 비행 결과 (번호는 통합 30회의 배치 번호)"]
    for r in rows:
        if r["source"]=="new" or r["slot"] in s["violations"]:
            c=r["flight"]; text.append(f"배치 {r['slot']:02d} · {c['run']} · seed {c['seed']} · {c['flight_status']} · "
                    f"지상 {fmt(c['spawn_min_m'])} m · 진입 시 {fmt(c.get('formation_start_min_m'))} m · 최저 {fmt(c['min_m'])} m · 10 m 미만 {fmt(c['under_10_s'])}초")
    for r in rows:
        c=r["flight"]
        if r["slot"]==s["worst_slot"]:
            text += ["",f"통합 최저거리 기체 쌍 {c['closest_pair']}, 군집 진입 후 {c['closest_time_s']:.1f}초. "
                     f"평가 가능한 모든 배치에서 10 m 미만 시간 합계 {s['under_10_s']:.1f}초."]
    text.append("통합 30개 비행의 rosbag 30세트와 기체별 ULog 150개는 원본별 보관(신규 6세트/30개 추가). 각 비행의 경로는 combined30_final.json을 참조.")
    target=new/"combined30_final.txt"; tmp=target.with_suffix(".tmp"); tmp.write_text("\n".join(text)+"\n"); tmp.replace(target)
    print(text[7], flush=True)


if __name__ == "__main__":
    p=argparse.ArgumentParser(); p.add_argument("action",choices=["freeze","report","live"]); p.add_argument("new",type=Path)
    p.add_argument("--base",type=Path); p.add_argument("--plan",type=Path); p.add_argument("--state",type=Path); a=p.parse_args()
    if a.action=="freeze": freeze(a.base,a.new,a.plan)
    elif a.action=="live": live(a.new,a.state)
    else: summarize(a.new)

"""Aggregate path behavior for known test maps. Centerline only, no motion allowed here."""
import csv,json,gzip,math
from pathlib import Path

def analyze(rows):
    blocked=[r for r in rows if int(r["cost_at_goal"])>=253]
    eligible=[r for r in rows if int(r["cost_at_goal"])<253]
    paths=[r for r in eligible if int(r['points'])>0]
    # Noetic worldToMap subtracts 1/2 for non-legacy planning. Dijkstra converts to int.
    def assigned(r):
        shift=0 if int(r['old']) else .5
        i,j=(int((float(r[k])+5.)/.1-shift) for k in ('gx','gy'))
        return r["trial"]!="short" and math.hypot(i-60,max(0,j-(54 if r["trial"]=="tip" else 99)))<=1.55
    angles=[abs(float(r["err15"]))for r in paths]
    return dict(queries=len(rows),blocked=len(blocked),
        blocked_looking_legal=sum(not assigned(r) for r in blocked),
        legal_looking_blocked=sum(assigned(r) for r in eligible),
        tip_mismatches_to_assigned=sum(r["trial"]=="tip" and ((int(r["points"])>0)==assigned(r)) for r in rows),
        planned_blocked=sum(int(r["points"])>0 for r in blocked),
        passing_cost_goals=len(eligible),plans=len(paths),
        hits_253=sum(float(r["peak"])==253 for r in paths),hits_254=sum(float(r["peak"])==254 for r in paths),
        beyond_wall=sum(r["trial"]=="wall" and float(r["gx"])>=1.1 for r in paths),
        reverse_start=sum(x>90 for x in angles),start_error_gt45=sum(x>45 for x in angles))

summary={}
for source in ["proximity","legacy"]:
    path=Path(source+".csv")
    gz=path.with_suffix(".csv.gz")
    data=path.read_bytes() if path.exists() else gzip.decompress(gz.read_bytes())
    groups={}
    for row in csv.DictReader(data.decode().splitlines()):
        name=f"grid{row['grid']}-old{row['old']}"
        groups.setdefault(name,{}).setdefault(row["trial"],[]).append(row)
    for key,scenes in groups.items():
        assert [len(scenes[k])for k in ('short','tip','wall')]==[4200,1650,1650]
        for k,rows in scenes.items():
            sm=analyze(rows)
            summary.setdefault(key,{})[k]=sm
            print(key,k,*sm.values())
    if path.exists(): gz.write_bytes(gzip.compress(data,mtime=0))
Path("near_summary.json").write_text(json.dumps(summary,indent=2)+"\n")

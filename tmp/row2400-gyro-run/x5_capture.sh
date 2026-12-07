set -eu
service=mango-right-k1.service
cd /home/sunrise/projects/mango_robot/pick_r31
systemctl --user is-active --quiet "$service"
trap 'systemctl --user start "$service"' EXIT
trap 'exit 130' INT TERM HUP
systemctl --user stop "$service"
timeout 175s python3 -u - <<'PY'
import json
from dataclasses import asdict
from x5_pick_link import RowLink, RowMotion

directions = (-1, 1, -1, 1)
completed = []
with RowLink.open(right_k1=True) as link:
    print('TEST_LINK_READY', flush=True)
    while len(completed) < len(directions):
        for event in link.poll(.06):
            if not isinstance(event, RowMotion) or not event.run_id or event.run_id in completed:
                continue
            if not event.auto_pick_jog or event.goal_mm != 2400:
                continue
            print('MOTION '+json.dumps(asdict(event), separators=(',', ':')), flush=True)
            if event.direction != directions[len(completed)]:
                continue
            if event.phase == 'wait' and not event.target_id:
                link.ready(event.run_id)
            if event.phase == 'done':
                completed.append(event.run_id)
                if len(completed) == len(directions):
                    break
            if event.phase == 'fault':
                raise SystemExit('F407 ended the route with a fault')
PY

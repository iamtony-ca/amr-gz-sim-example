#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-03] recovery MPPI 재현 rig 용 BT 를 현장 BT 에서 뽑아 만든다 (현장 BT 파일은 읽기만).

현장 BT 의 Config 시퀀스와 ManeuverSubtree 를 **수정 없이** 옮겨 담고, 그 앞뒤만 rig 용으로 짠다.
  MainTree: Config → SubTree name="IntelligentRecovery"(ID ManeuverRig)
    ManeuverRig = ProgressAwareRoundRobinControl[ PlanA(RecoveryGridBased1), PlanB(RecoveryGridBased2) ]
              (현장 StartOccupied·FailProgress 케이스와 같은 모양, BT:1137-1142·1242-1245)
  SubTree 이름을 IntelligentRecovery 로 둔 것은 robot_status_manager 가 그 이름으로 RECOVERY_RUNNING 을 내기 때문
  (→ velocity_modifier recovery 보정·roi_range_manager footprint_padding 0.0 도 현장처럼 걸린다).

    python3 make_rig_bt.py [--src <현장 BT>] [--out-dir <폴더>]
  → maneuver_rig_AB.xml (PlanA→PlanB), maneuver_rig_A.xml, maneuver_rig_B.xml, BT_SOURCE.txt
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import hashlib
import os
import xml.etree.ElementTree as ET

FIELD_BT = (_SP.AMHS + '/software/navigation/amr_navigation2/amr_bringup/behavior_trees/'
            'moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml')
HERE = os.path.dirname(os.path.abspath(__file__))

PLAN = {
    'A': '<SubTree name="Maneuver_PlanA" ID="ManeuverSubtree" _autoremap="true" planner_id="{cfg_recov_planner_A}" controller_id="{cfg_recov_controller}"/>',
    'B': '<SubTree name="Maneuver_PlanB" ID="ManeuverSubtree" _autoremap="true" planner_id="{cfg_recov_planner_B}" controller_id="{cfg_recov_controller}"/>',
}


def build(src, variant):
    tree = ET.parse(src)
    root = tree.getroot()
    man = root.find(".//BehaviorTree[@ID='ManeuverSubtree']")
    cfg = root.find(".//Sequence[@name='Config']")
    assert man is not None and cfg is not None, 'ManeuverSubtree / Config 를 못 찾음'
    man_s = ET.tostring(man, encoding='unicode')
    cfg_s = ET.tostring(cfg, encoding='unicode')
    kids = '\n        '.join(PLAN[c] for c in variant)
    body = (f'<root BTCPP_format="4" main_tree_to_execute="MainTree">\n'
            f'  <!-- [10-03 recovery MPPI rig] 자동 생성 (make_rig_bt.py). 원본: {src}\n'
            f'       md5(file)={md5(open(src, "rb").read())} md5(ManeuverSubtree)={md5(man_s.encode())} md5(Config)={md5(cfg_s.encode())} -->\n'
            f'  <BehaviorTree ID="MainTree">\n'
            f'    <Sequence name="RigMain">\n'
            f'      {cfg_s}\n'
            f'      <SubTree name="IntelligentRecovery" ID="ManeuverRig" _autoremap="true"/>\n'
            f'    </Sequence>\n'
            f'  </BehaviorTree>\n'
            f'  <BehaviorTree ID="ManeuverRig">\n'
            f'    <ProgressAwareRoundRobinControl name="RigRecovery">\n'
            f'        {kids}\n'
            f'    </ProgressAwareRoundRobinControl>\n'
            f'  </BehaviorTree>\n'
            f'  {man_s}\n'
            f'</root>\n')
    return body, md5(man_s.encode()), md5(cfg_s.encode())


def md5(b):
    return hashlib.md5(b).hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', default=FIELD_BT)
    ap.add_argument('--out-dir', default=os.path.join(HERE, 'bt'))
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    lines = [f'source {a.src} md5 {md5(open(a.src, "rb").read())}']
    for v in ('AB', 'A', 'B'):
        body, mm, cm = build(a.src, v)
        p = os.path.join(a.out_dir, f'maneuver_rig_{v}.xml')
        open(p, 'w').write(body)
        lines.append(f'{os.path.basename(p)} md5 {md5(body.encode())} (ManeuverSubtree {mm}, Config {cm})')
    open(os.path.join(a.out_dir, 'BT_SOURCE.txt'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()

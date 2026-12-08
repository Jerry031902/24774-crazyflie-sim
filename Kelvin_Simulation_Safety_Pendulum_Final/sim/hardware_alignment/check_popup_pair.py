#!/usr/bin/env python3
"""Check matched world exposure before interpreting popup OFF/ON outcomes."""
import argparse
import json
from pathlib import Path


def summarize(off,on):
    checks=dict(both_measured=all(r.get('status')=='measured' for r in (off,on)),
                correct_methods=off.get('method')=='off' and on.get('method')=='on')
    if checks['both_measured']:
        checks.update(protocol_identical=off['protocol']==on['protocol'],model_identical=off['model']==on['model'],
                      sources_identical=off['source_sha256']==on['source_sha256'],
                      native_sources_identical=off['native_v5']['firmware_sha256']==on['native_v5']['firmware_sha256'],
                      binding_identical=bool(off.get('firmware_binding_sha256')) and
                          off['firmware_binding_sha256']==on.get('firmware_binding_sha256'),
                      world_time_identical=off['popup']['appearance_requested_world_s']==on['popup']['appearance_requested_world_s'],
                      world_box_identical=off['popup']['box_center_m']==on['popup']['box_center_m'],
                      nav_start_identical=off['popup']['nav_start_world_s']==on['popup']['nav_start_world_s'],
                      complete_1khz_pre_popup_state_motor_prefix_identical=
                          off['pre_popup_state_motor_sha256']==on['pre_popup_state_motor_sha256'],
                      no_early_safety_intervention=on['interventions_before_popup']==0)
    valid=all(checks.values())
    contrast=bool(valid and off.get('collision') and not on.get('collision'))
    completion=bool(valid and on.get('arrived') and not on.get('collision') and
                    on.get('terminal_phase')=='hold' and on.get('final_true_goal_distance_m',float('inf'))<.15 and
                    on.get('final_true_horizontal_speed_m_s',float('inf'))<.05)
    return dict(experimental_controls_passed=valid,checks=checks,collision_contrast_observed=contrast,
                on_safe_completion=completion,protection_with_completion=contrast and completion,
                outcomes={mode:{key:r.get(key) for key in ('safety_policy','arrived','collision','terminal_phase','nav_seconds',
                          'min_geometric_body_gap_m','final_navigation','recovery')} for mode,r in (('off',off),('on',on))},
                hardware_ready=False,scope='One exploratory native-v5 pair; any extra recovery policy is explicitly '
                    'identified in outcomes.safety_policy/recovery. Stock EKF and no random noise. '
                    'Collision is overlap of a 7 cm horizontal envelope, not a PhysX contact-event measurement. '
                    'High speed exceeds the real braking campaign. A narrow margin is not robust protection. '
                    'An ON timeout/unreachable outcome is not completion, even without collision.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory',type=Path);args=parser.parse_args()
    off=json.loads((args.directory/'off/result.json').read_text());on=json.loads((args.directory/'on/result.json').read_text())
    report=summarize(off,on);(args.directory/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2))
    if not report['experimental_controls_passed']:raise SystemExit(1)

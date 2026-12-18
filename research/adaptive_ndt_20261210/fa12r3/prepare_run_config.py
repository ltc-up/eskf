#!/usr/bin/env python3
"""Derive paired FA12-R3 closed-loop diagnostic configs from the qualified R2 config."""
import argparse, json
from pathlib import Path
import yaml

SWITCH_HEADER_NS = 1796629460668958976  # FA9 heldout start, predeclared
END_RECORD_NS = 1796629540669686016
MAP_B = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/full_validation/map_rois_preceding_lap_pcl/mapB_voxel08.pcd')

def derive(base, output, arm, r2, r3):
    cfg=yaml.safe_load(base.read_text())
    assert arm in ('A','B')
    old=str(r2)+'/install/ndt_overlay/setup.bash'; new=str(r3)+'/install/setup.bash'
    command=cfg['stack_command'][-1]
    if command.count(old)!=1: raise ValueError('R2 NDT overlay setup absent or ambiguous')
    command=command.replace(old,new)
    eskf_setup=f'source {r2}/install/eskf_overlay/setup.bash'
    ndt_setup=f'source {r3}/install/setup.bash'
    adjacent=f'{ndt_setup} && {eskf_setup}'
    if command.count(adjacent)!=1: raise ValueError('overlay source order is ambiguous')
    # The R2 ESKF setup also sources its underlay NDT. Source R3 NDT last.
    command=command.replace(adjacent,f'{eskf_setup} && {ndt_setup}')
    marker=' && export OMP_NUM_THREADS=4 GOMP_SPINCOUNT=100 && ros2 launch '
    if command.count(marker)!=1: raise ValueError('launch insertion point absent')
    gate=SWITCH_HEADER_NS if arm=='B' else 9223372036854775807
    command=command.replace(marker,' && export OMP_NUM_THREADS=4 GOMP_SPINCOUNT=100 && '
        f'export FA12R3_MAP_B_PATH="{MAP_B}" FA12R3_MAP_SWITCH_HEADER_NS={gate} && ros2 launch ')
    cfg['stack_command'][-1]=command
    cfg['record_window_end_ns']=END_RECORD_NS
    init_ns=1796629149193363904
    cfg['event_window_after_init_ns']=END_RECORD_NS-init_ns
    cfg['single_run_diagnostic']=True
    cfg['experiment_mode']='DIAGNOSTIC'
    cfg['domain_base']=188 if arm=='A' else 189
    cfg['config_label']=f'FA12-R3 Map-{arm} scan-Header gate'
    cfg.pop('prepared_input_certificate',None)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(yaml.safe_dump(cfg,sort_keys=False))
    return cfg

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    for name in ('base','output','r2','r3'): ap.add_argument('--'+name,type=Path,required=True)
    ap.add_argument('--arm',choices=['A','B'],required=True);a=ap.parse_args()
    result=derive(a.base,a.output,a.arm,a.r2,a.r3)
    print(json.dumps({'config':str(a.output),'arm':a.arm,'gate_ns':SWITCH_HEADER_NS,
                      'end_ns':result['record_window_end_ns'],'map_b':str(MAP_B)},indent=2))

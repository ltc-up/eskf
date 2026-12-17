#!/usr/bin/env python3
"""Reuse the qualified common prepared MCAP for the second diagnostic arm."""
import argparse, json
from pathlib import Path
import yaml

def prepare(first_replay, second_config, certificate):
    prep=json.loads((first_replay/'prepared_input_manifest.json').read_text())
    audit=json.loads((first_replay/'input_preflight.json').read_text())
    if audit.get('status')!='PASS': raise ValueError('prepared input preflight did not pass')
    for key in ('record_window_start_ns','record_window_end_ns'):
        if int(audit[key])!=int(prep[key]): raise ValueError(f'prepared window mismatch: {key}')
    if audit['bag_sha256']!=prep['derived_bag_sha256']:
        raise ValueError('prepared bag hash differs from preflight')
    if not prep['selected_topic_payloads_unchanged'] or not prep['initialization_payload_unchanged']:
        raise ValueError('source payload was changed')
    prep['status']='PASS'
    prep['certificate_origin']='FA12-R3 first-arm prepared input preflight; independent of first-arm tracking outcome'
    certificate.write_text(json.dumps(prep,indent=2)+'\n')
    cfg=yaml.safe_load(second_config.read_text())
    cfg['bag_path']=prep['derived_bag']
    cfg['prepared_input_certificate']=str(certificate)
    # _read_bag() validates the derived bag before the runner consumes the
    # certificate. Carry forward the already-qualified record/Header delta;
    # the production delivery-delay limit remains independently enforced.
    delay=abs(int(prep['delivery_delay_ns']))
    production_limit=int(cfg['initialization'].get('max_delivery_delay_ns',20_000_000))
    if delay>production_limit:
        raise ValueError(f'prepared initialization delay {delay} ns exceeds production limit {production_limit} ns')
    cfg['initialization']['max_record_header_delta_ns']=delay
    second_config.write_text(yaml.safe_dump(cfg,sort_keys=False))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('first-replay','second-config','certificate'):
        p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();prepare(a.first_replay,a.second_config,a.certificate)

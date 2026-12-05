#!/bin/sh
# Native RDK CAN only. No frames are sent and automatic bus-off restart is disabled.
set -eu
if [ "$(id -u)" -ne 0 ]; then echo 'Run with sudo.' >&2; exit 1; fi
mode=$(python3 - <<'PY'
import json, subprocess
info=json.loads(subprocess.check_output(['ip','-j','-details','link','show','can0']))[0]
if info.get('linkinfo',{}).get('info_kind') != 'can':
    raise SystemExit('can0 is not a CAN controller')
if 'UP' in info['flags']:
    data=info['linkinfo']['info_data']; timing=data.get('bittiming',{})
    modes=set(data.get('ctrlmode',[]))
    if (info.get('mtu')==16 and timing.get('bitrate')==1000000
        and abs(timing.get('sample_point',0)-.75)<.001 and timing.get('sjw')==4
        and {'ONE-SHOT','BERR-REPORTING'}.issubset(modes)
        and not modes.intersection({'FD','LOOPBACK','LISTEN-ONLY'})
        and data.get('state')=='ERROR-ACTIVE' and not any(data.get('berr_counter',{}).values())):
        print('ready')
    else:
        raise SystemExit('can0 is up with different settings or errors; inspect before changing it.')
else:
    print('configure')
PY
)
if [ "$mode" = 'ready' ]; then exit 0; fi
ip link set can0 type can bitrate 1000000 sample-point 0.75 sjw 4 fd off loopback off listen-only off restart-ms 0 one-shot on berr-reporting on
ip link set can0 txqueuelen 16
ip link set can0 up
ip -details link show can0

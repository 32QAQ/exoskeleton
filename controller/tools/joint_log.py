"""Record GET /api/joints; replay to stdout only. No motor-control API calls."""
import argparse
import json
import math
import time
import urllib.parse
import urllib.request
from pathlib import Path


def bounded(value, low, high):
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError('value must be within %s..%s' % (low, high))
    return value


def endpoint(base):
    url = urllib.parse.urlsplit(base)
    if (url.scheme != 'http' or url.hostname not in ('127.0.0.1', 'localhost')
            or url.username or url.password or url.path not in ('', '/') or url.query or url.fragment):
        raise ValueError('use the local console or SSH tunnel: http://127.0.0.1:18767')
    return base.rstrip('/') + '/api/joints'


def record(base, output, duration=10, hz=5):
    duration, hz = bounded(duration, .1, 3600), bounded(hz, 1, 20)
    url = endpoint(base)
    # Bypass environment HTTP proxies for the loopback-only endpoint.
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    start, count = time.monotonic(), 0
    with Path(output).open('x', encoding='utf-8') as stream:
        while time.monotonic() - start < duration:
            with opener.open(url, timeout=3) as response:
                snapshot = json.load(response)
            if snapshot.get('type') != 'joint_state' or snapshot.get('v') != 1:
                raise ValueError('unexpected joint-state response')
            entry = dict(v=1, type='joint_log_sample', elapsed_s=time.monotonic()-start,
                         received_time_ns=time.time_ns(), snapshot=snapshot)
            stream.write(json.dumps(entry, ensure_ascii=False, allow_nan=False) + '\n')
            stream.flush()
            count += 1
            wait = min(start + count/hz, start + duration) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
    return count


def samples(path):
    with Path(path).open(encoding='utf-8-sig') as stream:
        previous = 0
        for line in stream:
            entry = json.loads(line)
            if entry.get('v') != 1 or entry.get('type') != 'joint_log_sample':
                raise ValueError('invalid joint log entry')
            elapsed = bounded(entry.get('elapsed_s'), previous, 86400)
            if entry.get('snapshot', {}).get('type') != 'joint_state':
                raise ValueError('invalid joint snapshot')
            previous = elapsed
            yield entry


def summary(path):
    result = dict(samples=0, sources=[], raw_ready_samples=0, preview_ready_samples=0,
                  duration_s=0, replay_only=True, sent=False)
    for entry in samples(path):
        snapshot = entry['snapshot']
        result['samples'] += 1
        source = snapshot.get('source')
        if source not in result['sources']:
            result['sources'].append(source)
        result['raw_ready_samples'] += snapshot.get('raw_ready') is True
        result['preview_ready_samples'] += snapshot.get('preview_ready') is True
        result['duration_s'] = entry['elapsed_s']
    return result


def replay(path, speed=1):
    speed = bounded(speed, .1, 20)
    start = time.monotonic()
    for entry in samples(path):
        wait = start + entry['elapsed_s']/speed - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        # Original age/validity/source are historical. Never relabel as live data.
        print(json.dumps(dict(type='joint_log_replay', replay_only=True, sent=False,
                              recorded=entry), ensure_ascii=False, allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    rec = commands.add_parser('record')
    rec.add_argument('output')
    rec.add_argument('--url', default='http://127.0.0.1:18767')
    rec.add_argument('--seconds', type=float, default=10)
    rec.add_argument('--hz', type=float, default=5)
    info = commands.add_parser('summary'); info.add_argument('input')
    play = commands.add_parser('replay'); play.add_argument('input')
    play.add_argument('--speed', type=float, default=1)
    args = parser.parse_args()
    try:
        if args.command == 'record':
            print(json.dumps(dict(samples=record(args.url, args.output, args.seconds, args.hz))))
        elif args.command == 'summary':
            print(json.dumps(summary(args.input), ensure_ascii=False, indent=2))
        else:
            replay(args.input, args.speed)
    except (OSError, ValueError, TypeError) as error:
        parser.exit(1, str(error) + '\n')


if __name__ == '__main__':
    main()

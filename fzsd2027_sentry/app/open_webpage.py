#!/usr/bin/env python3
"""Wait for the local UI before opening a browser, without blocking bring-up."""
import argparse
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request


def open_when_ready(url, timeout=30.):
    # Local readiness must not go through a desktop HTTP proxy.
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with opener.open(url, timeout=min(1., max(.01, deadline-time.monotonic()))) as response:
                if response.status == 200:
                    break
        except (OSError, urllib.error.URLError):
            pass
        time.sleep(.2)
    else:
        print(f'Web page was not ready within {timeout:g}s. Open manually: {url}', file=sys.stderr)
        return 1
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print(f'No desktop session. Open manually: {url}', file=sys.stderr)
        return 1
    executable = shutil.which('xdg-open')
    if not executable:
        print(f'xdg-open is unavailable. Open manually: {url}', file=sys.stderr)
        return 1
    try:
        result = subprocess.run([executable, url], timeout=10., check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        print(f'Browser launch did not finish: {error}. Open manually: {url}', file=sys.stderr)
        return 1
    if result.returncode:
        print(f'Browser launch failed. Open manually: {url}', file=sys.stderr)
    return result.returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('url')
    args = parser.parse_args()
    return open_when_ready(args.url)


if __name__ == '__main__':
    raise SystemExit(main())

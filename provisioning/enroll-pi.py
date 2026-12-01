import json
from pathlib import Path
import subprocess
import time

key = Path('/var/lib/tailscale/urbotbox-enrollment.key')

def enrolled():
    result = subprocess.run(['tailscale', 'status', '--json'], capture_output=True, timeout=15)
    if result.returncode:
        return False
    status = json.loads(result.stdout)
    tailnet = status.get('CurrentTailnet') or {}
    return status.get('BackendState') == 'Running' and tailnet.get('MagicDNSSuffix') == 'tail00e917.ts.net'

if not enrolled():
    subprocess.run(['tailscale', 'login', '--hostname=swope-bot',
                    '--auth-key=file:' + str(key)], check=True, timeout=120,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
for attempt in range(15):
    if enrolled():
        key.unlink(missing_ok=True)
        print('Verified enrollment in urbotbox.com and removed the enrollment key.')
        break
    time.sleep(2)
else:
    raise SystemExit('Waiting for urbotbox.com enrollment.')

#
# Sample Python client for the AI GP controller
#

import os
import time


def _load_dotenv(path):
    """Minimal .env loader (no dependency). Does NOT override existing env vars,
    so `AIGP_FOO=bar python main.py` still wins over the file."""
    if not os.path.exists(path):
        return
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key, value = key.strip(), value.strip()
            os.environ.setdefault(key, value)


# Load .env BEFORE importing config (config reads os.environ at import time).
_load_dotenv(os.path.join(os.path.dirname(__file__), ".env"))

import config
from state_bus import StateBus
from setup import setup_components

# time since sim started ms
system_boot_ms = int(time.time() * 1000)

# Thread-safe shared state across comms / perception / control.
shared_data = StateBus()

# setup components
components = setup_components(
    shared_data, system_boot_ms, config.MAVLINK_BIND_IP, config.MAVLINK_UDP_PORT
)
controller = components['controller']
ts_loop = components['ts_loop']
mavlink_rx = components['mavlink_rx']
vision_rx = components['vision_rx']
perception = components['perception']

try:
    print("Arming drone...", flush=True)
    controller.arm()
    print("Starting gate-following autopilot loop...", flush=True)
    while True:
        controller.update()
except KeyboardInterrupt:
    print("Stopping pilot...", flush=True)
finally:
    # exit
    for component in (ts_loop, mavlink_rx, vision_rx, perception):
        thread = component.get_thread_for_join()
        if thread is not None:
            thread.join(timeout=1.0)

print("Client exited!", flush=True)

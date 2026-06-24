# Running the Pilot on macOS with the Simulator in Parallels

`127.0.0.1` is local to each operating system. If the Python pilot runs on macOS and the simulator runs inside Windows, the simulator must send MAVLink and vision UDP packets to the Mac's reachable IP address, not to Windows `127.0.0.1`.

## Recommended Network Setup

1. In Parallels, set the Windows VM network to **Bridged Network** when possible.
2. Find the Mac IP address reachable from Windows:
   - Bridged Wi-Fi: `ipconfig getifaddr en0`
   - Bridged Ethernet: `ipconfig getifaddr en1`
   - Shared Network usually exposes the Mac to Windows as something like `10.211.55.2`
3. In Windows, confirm it can reach the Mac:
   - `ping <mac-ip>`
4. Allow incoming UDP traffic for Python in the macOS firewall.
5. Configure the simulator/controller endpoint, if the simulator exposes one, to send to:
   - MAVLink: `<mac-ip>:14550`
   - Vision: `<mac-ip>:5600`

If the simulator only sends to Windows `127.0.0.1`, the Mac pilot will not receive packets directly. In that case, run the pilot inside Windows or run a UDP relay in Windows that forwards `127.0.0.1:14550` and `127.0.0.1:5600` to the Mac IP.

## macOS Pilot Command

From this directory:

```sh
pip install -r requirements.txt
AIGP_MAVLINK_BIND_IP=0.0.0.0 AIGP_VISION_BIND_IP=0.0.0.0 python main.py
```

The pilot listens on all Mac interfaces by default. If it stays at `Waiting for heartbeat...`, the simulator is not sending MAVLink packets to the Mac yet.

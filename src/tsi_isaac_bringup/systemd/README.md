# tsi_isaac autostart (systemd)

Brings the full `tsi_isaac` stack up automatically at boot, after the
robot has joined its WiFi network — so `web_node`'s `:8080` bind does
not race an unconfigured network.

## Files

| file | role |
|------|------|
| `tsi-isaac.service` | the systemd unit |
| `wait-for-network.sh` | `ExecStartPre` guard — blocks until a routable IPv4 exists |
| `start-stack.sh` | sets the ROS environment, then `ros2 launch ... full.launch.py` |

## Before installing — edit the host-specific values

These cannot be guessed; the stack will fail silently at boot if
they are wrong.

1. **`start-stack.sh`** — three values near the top:
   - `TSI_WS` — absolute path to the built workspace
   - `TSI_ROS_DOMAIN_ID` — must match the rest of your ROS 2 setup
   - `TSI_RMW` — leave `rmw_cyclonedds_cpp` unless the project moves off Cyclone
2. **`tsi-isaac.service`** — `User=` must be the Linux user that owns
   the workspace and is in the `dialout` / `video` / `i2c` groups.

## Install

```bash
cd <this directory>
sudo mkdir -p /opt/tsi_isaac
sudo cp wait-for-network.sh start-stack.sh /opt/tsi_isaac/
sudo chmod +x /opt/tsi_isaac/wait-for-network.sh /opt/tsi_isaac/start-stack.sh
sudo cp tsi-isaac.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable tsi-isaac.service    # start on every boot
sudo systemctl start  tsi-isaac.service    # start now (to test without rebooting)
```

## Verify

```bash
systemctl status tsi-isaac        # active / failed?
journalctl -u tsi-isaac -b        # full stack log since boot
journalctl -u tsi-isaac -f        # follow live
```

The first real reboot is the test. `wait-for-network.sh` logs every
step, so if the stack does not come up, `journalctl -u tsi-isaac -b`
will show whether it was a network-readiness problem, a missing
workspace, or a launch error.

## Operate

```bash
sudo systemctl restart tsi-isaac  # clean restart
sudo systemctl stop    tsi-isaac  # clean stop (replaces pkill -9 -f tsi_isaac)
sudo systemctl disable tsi-isaac  # stop auto-starting at boot
```

## Notes

- A network *timeout* does not block the robot — the guard exits and
  the stack starts anyway (`web_node` is just unreachable until the
  network appears). It only *waits*, up to 60 s, for a network that
  is merely slow.
- Manual launches (`ros2 launch tsi_isaac_bringup full.launch.py`)
  still work for development — just `sudo systemctl stop tsi-isaac`
  first so two stacks do not run at once.

# Networking

The car's access point, Ethernet port and WiFi client.

## Contents

- [Access Point and Ethernet Setup](#access-point-and-ethernet-setup)
- [Ethernet Addressing](#ethernet-addressing)
  - [Link Monitor](#link-monitor)
- [WiFi Client](#wifi-client)
  - [Networking Authorization](#networking-authorization)

## Access Point and Ethernet Setup

`scripts/setup_networking.sh` configures two things and is **not** invoked by `setup_all.sh`. Run it from the console or over `wlan0` (client WiFi): it reconfigures the AP, so a session over the AP drops, and switching the eth0 mode drops a session over eth0.

```sh
racecar setup networking --psk='your-password'
```

With no `--ssid` or saved car ID, it prompts for this car's ID and sets the SSID to `racecar-neo-<id>`, so multiple cars on the same network don't collide. The ID is persisted and reused on later runs.

What it does:

1. **eth0 addressing** via `setup_eth.sh`; eth0 is put in exactly one IPv4 mode, static by default at `192.168.52.(200 + car number)/24` (`.200` without a number), so the robot is reachable at a known IP on a bare switch and cars on one switch do not collide. The eth0-SSH check in `setup_eth.sh` applies here too: a mode switch asks first when the session arrives over eth0. See [Ethernet addressing](#ethernet-addressing).
2. **ALFA-dongle isolated AP** via NetworkManager; the AP runs on the ALFA MT7612U dongle (pinned to `wlan1` by the udev rule), hosting its own 2.4 GHz WiFi network. Clients can SSH / browse the dashboard / use jupyter, but a NetworkManager dispatcher installs `iptables FORWARD REJECT` rules so AP clients **cannot** route through the Pi to the internet. The Pi's built-in `wlan0` is left in default client mode.

Tunables (persisted to `~/.config/racecar/networking.env` and replayed on every re-run):

| Flag | Default |
|---|---|
| `--ssid=NAME` | `racecar-neo-<id>` (id from the prompt; full override) |
| `--psk=PASS` | `racecar@mit` |
| `--channel=N` | `6` |
| `--ap-addr=CIDR` | `10.42.0.1/24` |
| `--ap-iface=NAME` | `wlan1` (the ALFA dongle) |
| `--id=N` | the car number (`racecar setup car` passes it); asked when no ID or SSID is saved |
| `--eth-static=CIDR` | `192.168.52.(200 + N)/24`, N from 0 to 54 |
| `--eth-mode=MODE` | `static` (or `dynamic`) |

Inspect / clear the saved overrides:

```sh
racecar setup networking --show    # print current persisted values
racecar setup networking --reset   # disable the wlan1 AP + clear the saved car ID
```

`--reset` disables the AP on `wlan1` (downs and deletes the connection) and clears the saved car ID/overrides, leaving eth0 untouched. Run it before capturing a golden image so the clone ships with no active AP and no baked-in SSID; each car then sets its own ID on first `racecar setup networking`.

Verify after running:

```sh
racecar eth status              # exactly one IPv4 address, no conflict
iw dev wlan1 info               # type AP, your SSID, channel 6 (ALFA dongle)
iw dev wlan0 info               # type managed (Pi built-in, client/default)
sudo iptables-nft -L FORWARD -nv   # two REJECT rules for wlan1, above nm-sh-fw-wlan1
```

Use `iptables-nft ... -nv`. NetworkManager installs its shared-mode forward rules through nftables and the dispatcher adds its REJECT rules through `iptables-nft`; without `-v` the listing hides the `in`/`out` columns, so the two REJECT rules (one `in wlan1`, one `out wlan1`) look like they match nothing. `sudo nft list ruleset` shows both tables. From a client joined to the AP, `curl -m 3 https://google.com` must time out.

## Ethernet Addressing

eth0 holds exactly one IPv4 addressing mode. Carrying a static address and a DHCP lease at once made the static drop; the reasoning is in [docs/troubleshooting.md](troubleshooting.md#eth0-addressing).

```sh
racecar eth                 # or: racecar eth status
racecar eth static          # 192.168.52.(200 + car number)/24, no gateway (the default)
racecar eth dynamic         # address and default route from DHCP
racecar eth static --addr=10.0.0.50/24
```

Static carries no gateway, no DNS and no IPv6 default route, so a static car reaches the internet over `wlan0` or not at all; switch to `dynamic` when you need `apt` over the wire.

`status` reports the configured mode, the live addresses, both default routes, and fails when it finds more than one global IPv4 address on eth0. The link-local `fe80::` address and SLAAC addresses do not count.

**Switching modes drops an SSH session arriving over eth0.** The command detects that and asks first; use `wlan0`, the AP, or an HDMI console, or pass `--force`.

### Link Monitor

`racecar eth monitor` records the addresses, both default routes, carrier, operstate and NetworkManager state, logging a line whenever any of them changes plus a heartbeat every 15 minutes.

```sh
racecar eth monitor                     # foreground, Ctrl-C to stop
racecar eth monitor --once              # one sample, for a quick look
```

For a soak measured in days, install the unit instead:

```sh
sudo cp scripts/racecar-eth-monitor.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now racecar-eth-monitor
grep -v '\[OK\]' ~/logs/eth-monitor.log     # every state change, heartbeats hidden
```

A clean run is `START` followed by heartbeats. Any `ADDR_LOST`, `CARRIER` or `OPERSTATE` line is the event worth reading. The unit is a diagnostic; disable it once the soak is done.

## WiFi Client

`wlan0` is the Pi's built-in Broadcom radio and the only client interface. `wlan1` is the ALFA dongle carrying the AP, and nothing in this command touches it.

```sh
racecar wifi                    # or: racecar wifi status
racecar wifi list               # cached scan, one row per SSID
racecar wifi list --rescan      # force a fresh scan (about ten seconds)
racecar wifi connect <ssid>     # prompts for whatever it needs
racecar wifi disconnect
```

`list` groups the scan by SSID and keeps the strongest signal, because a scan returns one row per BSSID: on a car parked in a lab that is 30-plus rows for about a dozen real networks. Hidden networks are collapsed into a count.

`connect` brings up a saved profile as-is, whatever its security type. For a new network it asks for a passphrase, or for an identity and password on an enterprise (802.1X) network, and nothing else. Every enterprise profile gets system CA certificates plus a `domain-suffix-match` derived from the identity's realm, so credentials are never offered to an access point that cannot prove who it is. Use `--ca-cert=` and `--domain-suffix-match=` where that derivation does not fit.

A joined network survives a reboot: `connect` sets both the profile's `connection.autoconnect` and the device's autoconnect flag. `disconnect` drops the link until the next `connect` or reboot; to stop the car rejoining after a reboot, delete the profile with `nmcli connection delete <ssid>`. `racecar wifi status` reports the boot outcome on its `after boot` line. Details: [docs/troubleshooting.md](troubleshooting.md#wifi-persistence).

### Networking Authorization

On a car whose polkit still carries the stock policy, `connect` and `disconnect` fail over SSH with:

```
Error: Connection activation failed: Not authorized to control networking.
```

`setup_user_env.sh` installs `/etc/polkit-1/rules.d/49-racecar-network.rules`, which grants the five NetworkManager actions `racecar wifi` needs to the `sudo` group. Cars imaged before v0.8.1 need one run; it takes effect without a restart:

```sh
bash ~/ros2_ws/src/racecar_neo_ros2_driver/scripts/setup_user_env.sh
```

`racecar wifi connect` checks the permission before it prompts and names this remedy. The trade-off is in [docs/troubleshooting.md](troubleshooting.md#networkmanager-authorization).

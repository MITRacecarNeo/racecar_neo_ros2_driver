# RACECAR Neo shell tool: `racecar <subcommand>`.
# Sourced from ~/.bashrc by setup_user_env.sh.
# Not executed directly: it defines a `racecar` shell function so the build /
# test / source / cd subcommands can mutate the current shell (PWD, env).

# Where the car's data goes, for terminals that are not login shells (login
# shells get it from /etc/profile.d/racecar-data.sh).
if [ -z "${RACECAR_DATA_DIR:-}" ]; then
    if [ -r /run/racecar/data_root ]; then
        RACECAR_DATA_DIR="$(cat /run/racecar/data_root)"
    else
        RACECAR_DATA_DIR="$HOME/data"
    fi
    export RACECAR_DATA_DIR
fi

# One `racecar service status` row for UNIT: active, enabled and the page link
# on PORT (may be empty). A unit with no file in /etc/systemd/system reads "not
# installed"; --active-only leaves out the enabled column.
_racecar_unit_row() {
    local unit="$1" port="$2" mode="${3:-}" state enabled
    if [[ ! -f "/etc/systemd/system/$unit.service" ]]; then
        printf "  %-22s  not installed\n" "$unit"
        return 0
    fi
    state=$(systemctl is-active "$unit" 2>&1 || true)
    if [[ "$mode" == "--active-only" ]]; then
        printf "  %-22s  active=%s\n" "$unit" "$state"
        return 0
    fi
    enabled=$(systemctl is-enabled "$unit" 2>&1 || true)
    printf "  %-22s  active=%-12s enabled=%-10s %s\n" \
        "$unit" "$state" "$enabled" "${port:+http://$(hostname).local:$port}"
}

racecar() {
    local pkg="racecar_neo_ros2_driver"
    local ws="$HOME/ros2_ws"
    local pkg_dir="$ws/src/$pkg"
    local cmd="${1:-help}"
    shift || true

    case "$cmd" in
        build)
            # A source file deleted since the last --symlink-install build
            # leaves a dangling link that setup.py's scripts/*.py glob picks up,
            # and setuptools then refuses to copy it.
            local tree link
            for tree in "$ws/build/$pkg" "$ws/install/$pkg"; do
                [[ -d "$tree" ]] || continue
                while IFS= read -r -d '' link; do
                    rm -- "$link" && echo "  removed dangling symlink: $link"
                done < <(find "$tree" -xtype l -print0)
            done
            ( cd "$ws" && colcon build --packages-select "$pkg" --symlink-install "$@" ) \
                && source "$ws/install/setup.bash"
            ;;

        test)
            ( cd "$ws" \
                && colcon test --packages-select "$pkg" --event-handlers console_direct+ "$@" \
                && colcon test-result --verbose )
            ;;

        source)
            # shellcheck disable=SC1091
            source "$ws/install/setup.bash"
            ;;

        teleop)
            # The wrapper adds ~/logs/<ts>/ and an SHM sweep; args (e.g.
            # `lidar_enable:=false`) forward to ros2 launch.
            bash "$pkg_dir/scripts/launch_teleop.sh" "$@"
            ;;

        cd)
            cd "$pkg_dir" || return 1
            ;;

        lint)
            # ruff, black and mypy read their settings from pyproject.toml.
            local lint_bin="${RACECAR_LINT_BIN:-$HOME/.local/bin}"
            local tool
            local -a failed=()
            for tool in ruff black mypy; do
                if [[ ! -x "$lint_bin/$tool" ]]; then
                    echo "racecar lint: $lint_bin/$tool not found. Run scripts/setup_dev_tools.sh" >&2
                    return 3
                fi
            done
            echo "==> ruff check"
            ( cd "$pkg_dir" && "$lint_bin/ruff" check . ) || failed+=("ruff")
            echo "==> black --check"
            ( cd "$pkg_dir" && "$lint_bin/black" --check . ) || failed+=("black")
            echo "==> mypy"
            ( cd "$pkg_dir" && "$lint_bin/mypy" ) || failed+=("mypy")
            echo
            if [[ ${#failed[@]} -gt 0 ]]; then
                echo "racecar lint: failed: ${failed[*]}" >&2
                return 1
            fi
            echo "racecar lint: ruff, black and mypy passed"
            ;;

        launch)
            local name="$1"
            if [[ -z "$name" ]]; then
                echo "usage: racecar launch <name>   # e.g. racecar launch dotmatrix" >&2
                return 2
            fi
            shift
            ros2 launch "$pkg" "${name}.launch.py" "$@"
            ;;

        udev)
            bash "$pkg_dir/scripts/setup_udev.sh"
            ;;

        watchdog)
            # Run the watchdog in the foreground. Restarts dead nodes via
            # their individual launch files; logs to ~/logs/latest/watchdog.log.
            # When `racecar-watchdog.service` is installed, prefer
            # `racecar service start watchdog`.
            python3 "$pkg_dir/scripts/watchdog.py" "$@"
            ;;

        service)
            local action="${1:-status}"
            shift || true
            # racecar_neo_ros2_driver/units.py: started at boot.
            local -a core_units
            mapfile -t core_units < <(python3 "$pkg_dir/racecar_neo_ros2_driver/units.py" core)
            # From config/apps.yaml. Apps that publish /drive: a second
            # publisher fights the mux, so starting one stops the others.
            local apps_py="$pkg_dir/racecar_neo_ros2_driver/apps.py"
            local -a dash_units app_units
            mapfile -t dash_units < <(python3 "$apps_py" list --where exclusive=true --fields unit)
            # Apps started on demand that do not drive; they run alongside.
            mapfile -t app_units < <(python3 "$apps_py" list --where startable=true \
                                     --where exclusive=false --fields unit)
            case "$action" in
                install)
                    bash "$pkg_dir/scripts/setup_services.sh"
                    bash "$pkg_dir/scripts/setup_dashboards.sh"
                    ;;
                start)
                    if [[ -n "$1" ]]; then
                        local target="racecar-$1" u
                        if [[ " ${dash_units[*]} " == *" $target "* ]]; then
                            for u in "${dash_units[@]}"; do
                                [[ "$u" == "$target" ]] && continue
                                if systemctl is-active --quiet "$u"; then
                                    echo "  stopping $u"
                                    sudo systemctl stop "$u"
                                fi
                            done
                        fi
                        sudo systemctl start "$target"
                    else
                        # Start teleop; BindsTo pulls watchdog with it.
                        sudo systemctl start racecar-teleop
                    fi
                    ;;
                stop)
                    if [[ -n "$1" ]]; then
                        sudo systemctl stop "racecar-$1"
                    else
                        sudo systemctl stop racecar-teleop
                    fi
                    ;;
                restart)
                    # Without sudo: polkit lets the racecar user restart
                    # teleop, the dashboard, the map viewer and the battery
                    # guard, and asks for the password for any other unit.
                    systemctl restart "racecar-${1:-teleop}"
                    ;;
                enable|disable)
                    if [[ -n "$1" ]]; then
                        sudo systemctl "$action" "racecar-$1"
                    else
                        # Bare form is the core stack only. Enabling every
                        # dashboard would put three /drive publishers on the
                        # mux at boot; dashboards are enabled by name.
                        for u in "${core_units[@]}"; do
                            sudo systemctl "$action" "$u"
                        done
                    fi
                    ;;
                logs)
                    local unit="${1:-teleop}"
                    sudo journalctl -u "racecar-$unit" -f
                    ;;
                status|"")
                    # Page ports from config/apps.yaml (apps, then the home page).
                    local u p
                    local -A port_of=()
                    while IFS=$'\t' read -r u p; do
                        [[ -n "$u" ]] && port_of[$u]="$p"
                    done < <(python3 "$apps_py" list --fields unit,port; python3 "$apps_py" home)
                    echo "core:"
                    for u in "${core_units[@]}"; do
                        _racecar_unit_row "$u" "${port_of[$u]:-}"
                    done
                    echo "autonomy (started by racecar map):"
                    _racecar_unit_row racecar-autonomy "" --active-only
                    echo "dashboards:"
                    for u in "${dash_units[@]}" "${app_units[@]}"; do
                        _racecar_unit_row "$u" "${port_of[$u]:-}"
                    done
                    ;;
                -h|--help|help)
                    cat <<'__RC_SVC_HELP__'
usage: racecar service <action> [unit]
actions:
  install         Install and enable the core units. Install the dashboard
                  units stopped.
  start [name]    Start racecar-<name>; default = teleop. Starts the watchdog too.
                  Starting a lab dashboard stops the other /drive publishers first.
  stop [name]     Stop racecar-<name>; default = teleop
  restart [name]  Restart racecar-<name>; default = teleop
  enable [name]   Enable one unit, or with no name the eight core units
  disable [name]  Disable one unit, or with no name the eight core units
  logs [name]     journalctl -u racecar-<name> -f; default = teleop
  status          active/enabled snapshot, core, autonomy, and dashboards (default)
core units: teleop, watchdog, dashboard(8080), jupyter(8888), mapview(8084), profile(8088), files(8089), battery-guard
autonomy: started and stopped by `racecar map` or the map viewer, not at boot
dashboards: webteleop(8081) linefollow(8082) wallfollow(8083) carfollow(8094)
            markerfollow(8096) instructionfollow(8095) modules(8097) camlabel(8085)
webteleop, linefollow, wallfollow, markerfollow, carfollow, instructionfollow and modules publish /drive. Of those,
only one runs at a time; starting one stops the others. camlabel and terminal(8086) run alongside them.
__RC_SVC_HELP__
                    ;;
                *)
                    echo "racecar service: unknown action '$action'" >&2
                    return 2
                    ;;
            esac
            ;;

        setup)
            local phase="${1:-}"
            shift || true
            case "$phase" in
                "")
                    echo "usage: racecar setup <phase>" >&2
                    echo "  phases: all, car, services, networking, realsense, model, dashboards, browser, web" >&2
                    return 2
                    ;;
                all)
                    bash "$pkg_dir/scripts/setup_all.sh" "$@"
                    ;;
                car)
                    # Guided first setup of this car (scripts/car_setup.py).
                    python3 "$pkg_dir/scripts/car_setup.py" "$@"
                    ;;
                services)
                    # The core units (phase 11 of setup_all.sh), e.g. after an upgrade.
                    bash "$pkg_dir/scripts/setup_services.sh" "$@"
                    ;;
                browser)
                    # The Browser app: Xvfb, x11vnc, noVNC, Firefox policy, unit (phase 13 of setup_all.sh).
                    bash "$pkg_dir/scripts/setup_browser.sh" "$@"
                    ;;
                web)
                    # The port-80 web server: every app at /<name>/ (phase 14 of setup_all.sh).
                    bash "$pkg_dir/scripts/setup_web.sh" "$@"
                    ;;
                dashboards)
                    # Installs the lab dashboards' units, stopped and
                    # disabled.
                    bash "$pkg_dir/scripts/setup_dashboards.sh" "$@"
                    ;;
                realsense)
                    # Offline per-machine firmware flash for airgapped fleet units.
                    # Reads the staged .bin from /opt/racecar/firmware (no network);
                    # idempotent, skips a camera already at the target version.
                    bash "$pkg_dir/scripts/flash_realsense_offline.sh" "$@"
                    ;;
                model)
                    # The 3D car model of config/car_model.yaml.
                    python3 "$pkg_dir/scripts/car_model.py" "$@"
                    ;;
                networking)
                    # Persist any --flag values to ~/.config/racecar/networking.env
                    # so subsequent runs (and reboots) keep the same settings.
                    local cfg_dir="$HOME/.config/racecar"
                    local cfg_file="$cfg_dir/networking.env"
                    mkdir -p "$cfg_dir"
                    # Overridable so tests can stub the destructive script.
                    local net_script="${RACECAR_NETWORKING_SCRIPT:-$pkg_dir/scripts/setup_networking.sh}"

                    local -A vals=()
                    if [[ -f "$cfg_file" ]]; then
                        while IFS='=' read -r k v; do
                            [[ -z "$k" || "$k" =~ ^# ]] && continue
                            v="${v%\"}"; v="${v#\"}"
                            vals["$k"]="$v"
                        done < "$cfg_file"
                    fi

                    # Parse every flag before acting, so --show prints new
                    # values and --reset can reject overrides it would discard.
                    local action="apply"   # default: persist + run setup_networking.sh
                    local vals_changed=0
                    while [[ "$1" == --* ]]; do
                        local arg="$1"; shift
                        local key val
                        if [[ "$arg" == *=* ]]; then
                            key="${arg%%=*}"; val="${arg#*=}"
                        else
                            key="$arg"; val="${1:-}"; shift || true
                        fi
                        case "$key" in
                            --ssid)        vals[RACECAR_AP_SSID]="$val";    vals_changed=1 ;;
                            --id)          vals[RACECAR_AP_ID]="$val";      vals_changed=1 ;;
                            --psk)         vals[RACECAR_AP_PSK]="$val";     vals_changed=1 ;;
                            --channel)     vals[RACECAR_AP_CHANNEL]="$val"; vals_changed=1 ;;
                            --ap-addr)     vals[RACECAR_AP_ADDR]="$val";    vals_changed=1 ;;
                            --ap-iface)    vals[RACECAR_AP_IFACE]="$val";   vals_changed=1 ;;
                            --eth-static)  vals[RACECAR_ETH_STATIC]="$val"; vals_changed=1 ;;
                            --eth-mode)    vals[RACECAR_ETH_MODE]="$val";   vals_changed=1 ;;
                            --show)        action="show" ;;
                            --reset)       action="reset" ;;
                            --help|-h)     action="help" ;;
                            *)
                                echo "racecar setup networking: unknown flag '$key'" >&2
                                return 2
                                ;;
                        esac
                    done

                    if [[ "$action" == "help" ]]; then
                        cat <<'__RC_NET_HELP__'
usage: racecar setup networking [--id=N] [--ssid=NAME] [--psk=PASS]
                                [--channel=N] [--ap-addr=CIDR]
                                [--ap-iface=NAME] [--eth-static=CIDR]
                                [--eth-mode=static|dynamic]
                                [--show] [--reset]
Persists any --flag values to ~/.config/racecar/networking.env and then
runs scripts/setup_networking.sh (eth0 addressing + ALFA-dongle isolated AP).
  --ap-iface=NAME  AP interface (default wlan1, the ALFA dongle)
  --eth-mode=      eth0 addressing: static (default) or dynamic. Same setting
                   as `racecar eth`.
  --show   print current persisted overrides and exit
  --reset  disable the wlan1 AP and clear the saved car ID. Use before imaging.
With no --ssid or saved car ID, plain `racecar setup networking` prompts for
this car's ID and sets the SSID to racecar-neo-<id>.
--show after other flags prints the new values.
WARNING: an SSH session over the AP or eth0 can drop. Run this from the
console or over wlan0.
__RC_NET_HELP__
                        return 0
                    fi

                    if [[ "$action" == "reset" ]]; then
                        if [[ $vals_changed -eq 1 ]]; then
                            echo "racecar setup networking: --reset cannot be combined with override flags" >&2
                            return 2
                        fi
                        rm -f "$cfg_file"
                        echo "Cleared $cfg_file."
                        echo "Disabling the wlan1 AP..."
                        RACECAR_AP_RESET=1 bash "$net_script"
                        return $?
                    fi

                    # Prompt for this car's ID (appended to the SSID as
                    # racecar-neo-<id>) when none is known, so multiple cars
                    # don't share an SSID. Skipped when an ID or full SSID is
                    # already set (via --ssid or persisted) or stdin is not a TTY.
                    if [[ "$action" == "apply" && -z "${vals[RACECAR_AP_SSID]:-}" \
                          && -z "${vals[RACECAR_AP_ID]:-}" && -t 0 ]]; then
                        local car_id=""
                        read -r -p "Car number (e.g. 1): " car_id
                        if [[ -n "$car_id" ]]; then
                            vals[RACECAR_AP_ID]="$car_id"; vals_changed=1
                        fi
                    fi

                    # Persist any new --flag values (applies to apply/show paths).
                    if [[ $vals_changed -eq 1 ]]; then
                        : > "$cfg_file"
                        chmod 600 "$cfg_file"
                        echo "# racecar networking overrides; managed by 'racecar setup networking'" >> "$cfg_file"
                        for k in RACECAR_AP_SSID RACECAR_AP_ID RACECAR_AP_PSK RACECAR_AP_CHANNEL RACECAR_AP_ADDR RACECAR_AP_IFACE RACECAR_ETH_STATIC RACECAR_ETH_MODE; do
                            if [[ -n "${vals[$k]:-}" ]]; then
                                printf '%s="%s"\n' "$k" "${vals[$k]}" >> "$cfg_file"
                            fi
                        done
                        echo "Saved overrides to $cfg_file"
                    fi

                    if [[ "$action" == "show" ]]; then
                        if [[ -s "$cfg_file" ]]; then
                            echo "Persisted networking config ($cfg_file):"
                            cat "$cfg_file"
                        else
                            echo "No saved networking overrides. Defaults apply."
                        fi
                        return 0
                    fi

                    bash "$net_script"
                    ;;
                *)
                    echo "racecar setup: unknown phase '$phase'" >&2
                    echo "  phases: all, car, services, networking, realsense, model, dashboards, browser, web" >&2
                    return 2
                    ;;
            esac
            ;;

        eth)
            # eth0 addressing mode, static or DHCP. setup_eth.sh is the only
            # netplan writer. See docs/troubleshooting.md, "eth0 addressing".
            local eth_script="${RACECAR_ETH_SCRIPT:-$pkg_dir/scripts/setup_eth.sh}"
            local action="${1:-status}"
            shift || true
            case "$action" in
                static|dynamic|status)
                    bash "$eth_script" "$action" "$@"
                    ;;
                monitor)
                    # Foreground address/carrier logger; for a multi-day run
                    # use racecar-eth-monitor.service.
                    python3 "$pkg_dir/scripts/eth_monitor.py" "$@"
                    ;;
                -h|--help|help)
                    cat <<'__RC_ETH_HELP__'
usage: racecar eth [action] [flags]
actions:
  status    configured mode, live addresses, routes, conflict checks (default)
  static    one fixed address (default 192.168.52.(200 + car ID)/24), no gateway and no
            IPv6 default route. The default mode.
  dynamic   address and default route from DHCP
  monitor   log eth0 addressing and link state until interrupted. Flags:
            --interval, --heartbeat, --log, --once. For days rather than
            hours, enable scripts/racecar-eth-monitor.service instead.
flags:
  --addr=CIDR  static address to use; persisted for later runs
  --force      skip the confirmation when this SSH session arrives on eth0
eth0 holds one IPv4 addressing mode at a time. Static mode has no gateway. Use
wlan0 for internet.
WARNING: switching modes drops an SSH session arriving over eth0. Run it from
the console or over wlan0 (client WiFi).
__RC_ETH_HELP__
                    ;;
                *)
                    echo "racecar eth: unknown action '$action'" >&2
                    echo "actions: status, static, dynamic, monitor" >&2
                    return 2
                    ;;
            esac
            ;;

        wifi)
            # Client radio only: every nmcli call is pinned to wlan0, and
            # disconnect targets the device rather than a connection name that
            # could match the AP profile on wlan1 an operator is connected over.
            local wifi_iface="${RACECAR_WIFI_IFACE:-wlan0}"
            local wifi_nmcli="${RACECAR_NMCLI:-nmcli}"
            local action="${1:-status}"
            shift || true

            case "$action" in
                -h|--help|help)
                    cat <<'__RC_WIFI_HELP__'
usage: racecar wifi [action] [args]
actions:
  status              link state, SSID, addresses, DNS and whether the
                      link returns after a reboot (default)
  list [--rescan]     visible networks, one row per SSID, strongest first.
                      Reads the cached scan; --rescan forces a fresh one
                      (about ten seconds).
  connect <ssid>      join a network. Brings up a saved profile as-is, or
                      creates one. Prompts for what it needs.
  disconnect          drop the wlan0 link until the next connect
connect flags:
  --identity=USER     account for an enterprise (802.1X) network
  --psk=PASS          passphrase for scripts. Prefer the prompt.
  --ca-cert=PATH      override the CA certificate for an enterprise network
  --domain-suffix-match=DOMAIN
                      override the RADIUS server suffix to require
A joined network rejoins after a reboot.
`racecar wifi status` says which network comes back.
Enterprise networks ask for an identity and password. Server validation is
always on.
Only wlan0 is ever touched; the AP on wlan1 is left alone.
__RC_WIFI_HELP__
                    return 0
                    ;;
            esac

            # A soft-blocked radio otherwise produces an opaque association
            # failure, so name the condition instead.
            if [[ "$($wifi_nmcli radio wifi 2>/dev/null)" == "disabled" ]]; then
                echo "racecar wifi: the WiFi radio is disabled (rfkill)." >&2
                echo "Re-enable it with: nmcli radio wifi on" >&2
                return 3
            fi
            if ! $wifi_nmcli -t -f DEVICE device status 2>/dev/null | grep -qx "$wifi_iface"; then
                echo "racecar wifi: $wifi_iface is not present." >&2
                return 3
            fi

            # Check polkit before prompting, and only for the actions that
            # change state; status and list read fine unauthorized.
            # See docs/troubleshooting.md, "NetworkManager authorization".
            case "$action" in
                connect|disconnect)
                    local net_perm
                    local nm_control="org.freedesktop.NetworkManager.network-control"
                    net_perm=$($wifi_nmcli -t general permissions 2>/dev/null |
                        awk -F: -v a="$nm_control" '$1 == a { print $2; exit }')
                    if [[ -n "$net_perm" && "$net_perm" != "yes" ]]; then
                        echo "racecar wifi: this account may not control networking." >&2
                        echo "Install the rule that grants it, then retry:" >&2
                        echo "  bash $pkg_dir/scripts/setup_user_env.sh" >&2
                        return 5
                    fi
                    ;;
            esac

            case "$action" in
                list)
                    local rescan="no"
                    local arg
                    for arg in "$@"; do
                        case "$arg" in
                            --rescan) rescan="yes" ;;
                            *) echo "racecar wifi list: unknown flag '$arg'" >&2; return 2 ;;
                        esac
                    done
                    local saved_ssids
                    saved_ssids=$($wifi_nmcli -t -f NAME,TYPE con show 2>/dev/null |
                        awk -F: '$2 == "802-11-wireless" { print $1 }')
                    local -a fmt_args=(--saved "$saved_ssids" --iface "$wifi_iface")
                    [[ "$rescan" == "yes" ]] && fmt_args+=(--rescanned)
                    $wifi_nmcli -t -f SSID,SIGNAL,SECURITY,IN-USE device wifi list \
                        ifname "$wifi_iface" --rescan "$rescan" 2>/dev/null |
                        python3 "$pkg_dir/scripts/wifi_scan.py" "${fmt_args[@]}"
                    ;;

                connect)
                    local ssid="$1"
                    shift || true
                    if [[ -z "$ssid" || "$ssid" == --* ]]; then
                        echo "usage: racecar wifi connect <ssid> [--identity=USER]" >&2
                        return 2
                    fi
                    local identity="" psk="" ca_cert="" domain_match=""
                    local arg
                    for arg in "$@"; do
                        case "$arg" in
                            --identity=*)             identity="${arg#*=}" ;;
                            --psk=*)                  psk="${arg#*=}" ;;
                            --ca-cert=*)              ca_cert="${arg#*=}" ;;
                            --domain-suffix-match=*)  domain_match="${arg#*=}" ;;
                            *) echo "racecar wifi connect: unknown flag '$arg'" >&2; return 2 ;;
                        esac
                    done

                    # A saved profile already carries its own security config,
                    # enterprise included, so bring it up untouched.
                    if $wifi_nmcli -t -f NAME con show 2>/dev/null | grep -qx "$ssid"; then
                        echo "Using the saved profile '$ssid'."
                        $wifi_nmcli connection up "$ssid" ifname "$wifi_iface" || return $?
                    else
                        # Read the security type off the scan. An open
                        # network reports an empty SECURITY field, which is not
                        # the same as an absent SSID, so the match carries a
                        # marker rather than being tested for emptiness.
                        local security
                        security=$($wifi_nmcli -t -f SSID,SECURITY device wifi list \
                            ifname "$wifi_iface" 2>/dev/null |
                            awk -F: -v s="$ssid" '$1 == s { print "seen:" $2; exit }')
                        if [[ -z "$security" ]]; then
                            echo "racecar wifi: '$ssid' is not visible on $wifi_iface." >&2
                            echo "Run 'racecar wifi list --rescan' to refresh the scan." >&2
                            return 4
                        fi
                        security="${security#seen:}"

                        if [[ "$security" == *802.1X* ]]; then
                            if [[ -z "$identity" ]]; then
                                read -r -p "Identity for $ssid (e.g. user@school.edu): " identity
                            fi
                            if [[ -z "$identity" ]]; then
                                echo "racecar wifi: an enterprise network needs an identity." >&2
                                return 2
                            fi
                            # The RADIUS server must prove who it is before the
                            # password is offered. Without a suffix to match, any
                            # access point broadcasting this SSID could collect the
                            # credential, so refuse rather than connect blind.
                            if [[ -z "$domain_match" ]]; then
                                domain_match="${identity#*@}"
                            fi
                            if [[ -z "$domain_match" || "$domain_match" == "$identity" ]]; then
                                echo "racecar wifi: cannot derive a server domain from '$identity'." >&2
                                echo "Pass --domain-suffix-match=DOMAIN." >&2
                                return 2
                            fi
                            local eap_pw=""
                            read -r -s -p "Password for $identity: " eap_pw; echo
                            if [[ -z "$eap_pw" ]]; then
                                echo "racecar wifi: no password given." >&2
                                return 2
                            fi
                            local -a add_args=(
                                connection add type wifi
                                con-name "$ssid" ifname "$wifi_iface" ssid "$ssid"
                                wifi-sec.key-mgmt wpa-eap
                                802-1x.eap ttls
                                802-1x.phase2-auth mschapv2
                                802-1x.identity "$identity"
                                802-1x.password "$eap_pw"
                                802-1x.domain-suffix-match "$domain_match"
                                connection.autoconnect yes
                            )
                            if [[ -n "$ca_cert" ]]; then
                                add_args+=(802-1x.ca-cert "$ca_cert")
                            else
                                add_args+=(802-1x.system-ca-certs yes)
                            fi
                            echo "Creating an enterprise profile for '$ssid' (server must match $domain_match)."
                            $wifi_nmcli "${add_args[@]}" >/dev/null || return $?
                            $wifi_nmcli connection up "$ssid" ifname "$wifi_iface" || return $?
                        elif [[ -z "$security" || "$security" == "--" ]]; then
                            $wifi_nmcli device wifi connect "$ssid" ifname "$wifi_iface" || return $?
                        else
                            if [[ -z "$psk" ]]; then
                                read -r -s -p "Passphrase for $ssid: " psk; echo
                            fi
                            if [[ -z "$psk" ]]; then
                                $wifi_nmcli device wifi connect "$ssid" ifname "$wifi_iface" || return $?
                            else
                                $wifi_nmcli device wifi connect "$ssid" password "$psk" \
                                    ifname "$wifi_iface" || return $?
                            fi
                        fi
                    fi

                    # NetworkManager rejoins at boot only when the profile
                    # carries connection.autoconnect and the device is not
                    # still blocked by an earlier `racecar wifi disconnect`.
                    # Neither is guaranteed: the flag nmcli writes depends on
                    # the creation path, and the GNOME network menu clears it
                    # when someone disconnects from the desktop.
                    # See docs/troubleshooting.md, "WiFi persistence".
                    $wifi_nmcli device set "$wifi_iface" autoconnect yes >/dev/null 2>&1 || true
                    $wifi_nmcli connection modify "$ssid" \
                        connection.autoconnect yes >/dev/null 2>&1 || true
                    racecar wifi status
                    ;;

                disconnect)
                    $wifi_nmcli device disconnect "$wifi_iface" || return $?
                    cat <<__RC_WIFI_DISC__
Disconnected $wifi_iface. It stays off until racecar wifi connect.
__RC_WIFI_DISC__
                    ;;

                status)
                    echo "=== wifi client ($wifi_iface) ==="
                    local dev_state
                    dev_state=$($wifi_nmcli -t -f DEVICE,STATE device status 2>/dev/null |
                        awk -F: -v d="$wifi_iface" '$1 == d { print $2 }')
                    echo "  state:      ${dev_state:-unknown}"

                    local cur_ssid
                    cur_ssid=$($wifi_nmcli -t -f ACTIVE,SSID,SIGNAL device wifi list \
                        ifname "$wifi_iface" 2>/dev/null |
                        awk -F: '$1 == "yes" { print $2 " (" $3 "%)"; exit }')
                    [[ -n "$cur_ssid" ]] && echo "  network:    $cur_ssid"

                    # Whether this survives a reboot is two separate flags, and
                    # a car that looks connected can still come back with no
                    # link. Report the answer rather than the flags.
                    local act_con prof_auto dev_auto boot_note
                    act_con=$($wifi_nmcli -g GENERAL.CONNECTION device show "$wifi_iface" 2>/dev/null | head -1)
                    dev_auto=$($wifi_nmcli -g GENERAL.AUTOCONNECT device show "$wifi_iface" 2>/dev/null | head -1)
                    if [[ -n "$act_con" && "$act_con" != "--" ]]; then
                        prof_auto=$($wifi_nmcli -g connection.autoconnect con show "$act_con" 2>/dev/null)
                        if [[ "$prof_auto" != "yes" ]]; then
                            boot_note="will NOT rejoin ('$act_con' autoconnect is off)"
                        elif [[ "$dev_auto" == "no" ]]; then
                            boot_note="will NOT rejoin. Run racecar wifi connect to clear"
                        else
                            boot_note="rejoins '$act_con'"
                        fi
                    elif [[ "$dev_auto" == "no" ]]; then
                        boot_note="disconnected on purpose; will not rejoin on its own"
                    else
                        boot_note="no saved network active"
                    fi
                    echo "  after boot: $boot_note"

                    local ip4 gw dns
                    ip4=$($wifi_nmcli -t -f IP4.ADDRESS device show "$wifi_iface" 2>/dev/null |
                        cut -d: -f2- | paste -sd' ' -)
                    gw=$($wifi_nmcli -t -f IP4.GATEWAY device show "$wifi_iface" 2>/dev/null |
                        cut -d: -f2- | paste -sd' ' -)
                    dns=$($wifi_nmcli -t -f IP4.DNS device show "$wifi_iface" 2>/dev/null |
                        cut -d: -f2- | paste -sd' ' -)
                    echo "  address:    ${ip4:-(none)}"
                    echo "  gateway:    ${gw:-(none)}"
                    echo "  dns:        ${dns:-(none)}"

                    # A campus network handing out 10.42.0.0/24 or the eth0
                    # static subnet makes routing ambiguous and quietly breaks
                    # AP clients.
                    local w_addr ap_addr eth_addr
                    w_addr=$(ip -4 -o addr show "$wifi_iface" scope global 2>/dev/null |
                        awk '{print $4}' | head -1)
                    ap_addr=$(ip -4 -o addr show wlan1 scope global 2>/dev/null |
                        awk '{print $4}' | head -1)
                    eth_addr=$(ip -4 -o addr show eth0 scope global 2>/dev/null |
                        awk '{print $4}' | head -1)
                    if [[ -n "$w_addr" ]]; then
                        python3 - "$w_addr" "${ap_addr:-}" "${eth_addr:-}" <<'__RC_WIFI_COLLIDE__'
import ipaddress
import os
import sys

wifi = sys.argv[1]
warn = '[WARN]'
if sys.stdout.isatty() and 'NO_COLOR' not in os.environ:
    warn = '\033[33m[WARN]\033[0m'
try:
    wnet = ipaddress.ip_interface(wifi).network
except ValueError:
    raise SystemExit(0)

for label, addr in (('the AP on wlan1', sys.argv[2]), ('eth0', sys.argv[3])):
    if not addr:
        continue
    try:
        other = ipaddress.ip_interface(addr).network
    except ValueError:
        continue
    if other.overlaps(wnet):
        print(f'  {warn} {wnet} overlaps {label} ({addr})')
__RC_WIFI_COLLIDE__
                    fi
                    echo
                    echo "  The AP on wlan1 is unaffected."
                    ;;

                *)
                    echo "racecar wifi: unknown action '$action'" >&2
                    echo "actions: status, list, connect, disconnect" >&2
                    return 2
                    ;;
            esac
            ;;

        desktop)
            # The boot target is the only lever, and reboot-scoped on purpose
            # so this cannot drop a live desktop session.
            # See docs/troubleshooting.md, "Desktop toggle scope".
            local action="${1:-status}"
            shift || true
            local sctl="${RACECAR_SYSTEMCTL:-systemctl}"
            local sudo_cmd="${RACECAR_SUDO-sudo}"

            case "$action" in
                enable|disable)
                    local target="multi-user.target"
                    [[ "$action" == "enable" ]] && target="graphical.target"

                    local current
                    current=$($sctl get-default 2>/dev/null)
                    if [[ "$current" == "$target" ]]; then
                        echo "Default boot target is already $target."
                        return 0
                    fi

                    $sudo_cmd $sctl set-default "$target" || return $?
                    echo "Default boot target is now $target."
                    if [[ "$action" == "enable" ]]; then
                        echo "The desktop will start on the next boot."
                    else
                        echo "The car boots headless from the next boot."
                    fi
                    echo "The current session is unchanged."
                    echo "Reboot when ready:  sudo reboot"
                    ;;

                status)
                    local default_target active_target dm_unit dm_state sessions
                    default_target=$($sctl get-default 2>/dev/null)
                    if $sctl is-active graphical.target >/dev/null 2>&1; then
                        active_target="graphical.target"
                    else
                        active_target="multi-user.target"
                    fi

                    echo "=== desktop ==="
                    echo "  default target:   ${default_target:-unknown}"
                    echo "  active target:    $active_target"

                    dm_unit=$($sctl show display-manager.service -p Id --value 2>/dev/null)
                    if [[ -n "$dm_unit" ]]; then
                        dm_state=$($sctl is-active "$dm_unit" 2>&1 || true)
                        echo "  display manager:  $dm_unit ($dm_state)"
                    else
                        echo "  display manager:  none installed"
                    fi

                    sessions=$(loginctl list-sessions --no-legend 2>/dev/null | grep -c . || true)
                    echo "  login sessions:   ${sessions:-0}"
                    echo

                    if [[ "$default_target" == "graphical.target" ]]; then
                        echo "  Desktop is enabled."
                    elif [[ "$default_target" == "multi-user.target" ]]; then
                        echo "  Desktop is disabled."
                    else
                        echo "  Default target is neither graphical nor multi-user."
                    fi

                    if [[ -n "$default_target" && "$default_target" != "$active_target" ]]; then
                        echo "  Pending: $active_target is running now; reboot to apply."
                    fi
                    ;;

                -h|--help|help)
                    cat <<'__RC_DESKTOP_HELP__'
usage: racecar desktop [enable|disable|status]
  status    default boot target, active target, display manager, and whether
            a reboot is pending (default)
  enable    boot to the GNOME desktop; the shipped default
  disable   boot headless
Changes apply on the next boot.
__RC_DESKTOP_HELP__
                    ;;

                *)
                    echo "racecar desktop: unknown action '$action'" >&2
                    echo "actions: status, enable, disable" >&2
                    return 2
                    ;;
            esac
            ;;

        library)
            # Points a .pth in user site-packages at ~/jupyter_ws/<folder>/library/.
            local jws="$HOME/jupyter_ws"
            local site_pkgs
            site_pkgs=$(python3 -c 'import site; print(site.getusersitepackages())' 2>/dev/null)
            local pth_file="$site_pkgs/racecar_student.pth"

            local action=""
            local select_target=""
            if [[ "${1:-}" == "install" ]]; then
                # The pinned library in /opt/racecar-neo and the labs
                # (scripts/student_library.py); flags pass through.
                shift
                python3 "$pkg_dir/scripts/student_library.py" install "$@"
                return
            fi
            while [[ $# -gt 0 ]]; do
                local arg="$1"; shift
                case "$arg" in
                    --select)
                        action="select"
                        select_target="${1:-}"
                        [[ -n "$select_target" ]] && shift
                        ;;
                    --select=*)
                        action="select"
                        select_target="${arg#*=}"
                        ;;
                    --list)    action="list" ;;
                    --reset)   action="reset" ;;
                    --status)  action="status" ;;
                    --help|-h) action="help" ;;
                    *)
                        echo "racecar library: unknown flag '$arg'" >&2
                        return 2
                        ;;
                esac
            done

            if [[ -z "$action" ]]; then
                echo "usage: racecar library [install | --select <folder> | --list | --reset | --status]" >&2
                return 2
            fi

            if [[ "$action" == "help" ]]; then
                cat <<'__RC_LIB_HELP__'
usage: racecar library <action>
Selects the student library that Python imports.

Actions:
  install [--tag T] [--no-labs]
                     Install the pinned library (config/student_library.yaml)
                     read-only in /opt/racecar-neo/library-<tag>/, link it at
                     ~/jupyter_ws/racecar-neo/library, and install the labs from
                     main into ~/jupyter_ws/racecar-neo/labs. A labs folder
                     already there moves to ~/backups first. Needs internet.
  --select <folder>  Point the .pth at ~/jupyter_ws/<folder>/library/.
                     <folder> must contain library/racecar_core.py.
  --list             List all ~/jupyter_ws/ folders that look like valid
                     student libraries (contain library/racecar_core.py).
                     The currently-selected folder is marked with *.
  --reset            Delete the .pth file (no library on sys.path).
  --status           Show the currently-selected library, or report none.

The .pth is written to:
  ~/.local/lib/pythonX.Y/site-packages/racecar_student.pth
__RC_LIB_HELP__
                return 0
            fi

            if [[ -z "$site_pkgs" ]]; then
                echo "racecar library: could not determine user site-packages directory" >&2
                return 1
            fi

            case "$action" in
                list)
                    if [[ ! -d "$jws" ]]; then
                        echo "No ~/jupyter_ws/ directory found."
                        return 0
                    fi
                    local current=""
                    if [[ -f "$pth_file" ]]; then
                        current=$(head -n 1 "$pth_file")
                    fi
                    local found=0
                    echo "Available libraries in $jws:"
                    local d
                    for d in "$jws"/*/; do
                        [[ -d "$d" ]] || continue
                        local libdir="${d}library"
                        if [[ -f "$libdir/racecar_core.py" ]]; then
                            local name
                            name=$(basename "$d")
                            local marker="  "
                            if [[ "$current" == "${libdir%/}" ]]; then
                                marker=" *"
                            fi
                            printf "%s %s\n" "$marker" "$name"
                            found=1
                        fi
                    done
                    if [[ $found -eq 0 ]]; then
                        echo "  none"
                    fi
                    ;;

                select)
                    if [[ -z "$select_target" ]]; then
                        echo "racecar library: --select requires a folder name" >&2
                        echo "  (run 'racecar library --list' to see candidates)" >&2
                        return 2
                    fi
                    local target_dir="$jws/$select_target"
                    local target_lib="$target_dir/library"
                    if [[ ! -d "$target_dir" ]]; then
                        echo "racecar library: '$select_target' is not a folder under $jws" >&2
                        return 2
                    fi
                    if [[ ! -f "$target_lib/racecar_core.py" ]]; then
                        echo "racecar library: '$target_lib/racecar_core.py' not found" >&2
                        echo "  (folder must contain library/racecar_core.py)" >&2
                        return 2
                    fi
                    mkdir -p "$site_pkgs"
                    echo "$target_lib" > "$pth_file"
                    echo "Selected library: $target_lib"
                    echo "  wrote $pth_file"
                    ;;

                reset)
                    if [[ -f "$pth_file" ]]; then
                        rm -f "$pth_file"
                        echo "Reset: removed $pth_file"
                    else
                        echo "Reset: no .pth file to remove ($pth_file)"
                    fi
                    ;;

                status)
                    if [[ -f "$pth_file" ]]; then
                        local current
                        current=$(head -n 1 "$pth_file")
                        echo "Current library: $current"
                        echo "  ($pth_file)"
                        if [[ ! -f "$current/racecar_core.py" ]]; then
                            echo "  WARNING: racecar_core.py not found at this path" >&2
                        fi
                    else
                        echo "No racecar library is currently selected."
                        echo "  Run: racecar library --select <folder>"
                        echo "  (or: racecar library --list)"
                    fi
                    if [[ -f "$pkg_dir/scripts/student_library.py" ]]; then
                        python3 "$pkg_dir/scripts/student_library.py" status
                    fi
                    ;;
            esac
            ;;

        cleanup)
            # Find orphaned/stale racecar processes + FastRTPS SHM segments.
            # Dry-run by default; --force kills and removes.
            local force=0
            for arg in "$@"; do
                case "$arg" in
                    -f|--force) force=1 ;;
                    -n|--dry-run) force=0 ;;
                    -h|--help)
                        cat <<'__RC_CLEANUP_HELP__'
usage: racecar cleanup [--dry-run | --force]
  Lists racecar processes and FastRTPS SHM orphans. Default is --dry-run.
  --force kills processes (uses sudo for root-owned ones) and removes SHM.
__RC_CLEANUP_HELP__
                        return 0
                        ;;
                    *) echo "racecar cleanup: unknown flag '$arg'" >&2; return 2 ;;
                esac
            done

            # ----- Process inventory -----
            local pattern='racecar_neo_ros2_driver|realsense2_camera_node|sllidar_node|ros2 launch racecar|sg dialout.*racecar'
            local matches
            matches=$(ps -eo pid,user,cmd --no-headers | grep -E "$pattern" | grep -v 'grep\|racecar cleanup' || true)

            if [[ -z "$matches" ]]; then
                echo "No racecar processes running."
            else
                echo "=== Racecar processes ==="
                echo "$matches" | awk '{printf "  pid=%-6s user=%-8s cmd=%s\n", $1, $2, substr($0, index($0,$3))}' | head -30
                local user_pids root_pids
                user_pids=$(echo "$matches" | awk -v u="$USER" '$2 == u {print $1}' | tr '\n' ' ')
                root_pids=$(echo "$matches" | awk '$2 == "root" {print $1}' | tr '\n' ' ')
                if [[ $force -eq 1 ]]; then
                    if [[ -n "$user_pids" ]]; then
                        echo "Killing user-owned: $user_pids"
                        # shellcheck disable=SC2086
                        kill -9 $user_pids 2>/dev/null || true
                    fi
                    if [[ -n "$root_pids" ]]; then
                        echo "Killing root-owned (sudo): $root_pids"
                        # shellcheck disable=SC2086
                        sudo kill -9 $root_pids 2>/dev/null || \
                            echo "  sudo failed. Run: sudo kill -9 $root_pids"
                    fi
                else
                    echo "(dry-run; pass --force to kill)"
                fi
            fi

            # ----- FastRTPS SHM orphans -----
            local shm_orphans=()
            local shm_locks=()
            for f in /dev/shm/fastrtps_port*; do
                [ -e "$f" ] || continue
                case "$f" in *_el) continue ;; esac
                # Orphan = zero-byte data segment.
                if [ ! -s "$f" ]; then
                    shm_orphans+=("$f")
                fi
            done
            for el in /dev/shm/fastrtps_port*_el; do
                [ -e "$el" ] || continue
                local data="${el%_el}"
                # Orphan = lock segment whose data peer is gone.
                if [ ! -e "$data" ]; then
                    shm_locks+=("$el")
                fi
            done

            echo
            if [[ ${#shm_orphans[@]} -eq 0 && ${#shm_locks[@]} -eq 0 ]]; then
                echo "No FastRTPS SHM orphans in /dev/shm."
            else
                echo "=== FastRTPS SHM orphans ==="
                for f in "${shm_orphans[@]}"; do
                    echo "  zero-byte: $f"
                done
                for el in "${shm_locks[@]}"; do
                    echo "  stale lock: $el"
                done
                if [[ $force -eq 1 ]]; then
                    for f in "${shm_orphans[@]}"; do
                        local base
                        base=$(basename "$f")
                        rm -f "$f" "/dev/shm/${base}_el" "/dev/shm/sem.${base}_mutex"
                    done
                    for el in "${shm_locks[@]}"; do
                        local base
                        base=$(basename "${el%_el}")
                        rm -f "$el" "/dev/shm/sem.${base}_mutex"
                    done
                    echo "Removed."
                else
                    echo "(dry-run; pass --force to remove)"
                fi
            fi
            ;;

        log)
            # ROS 2 bag recording and analysis. Thin wrapper: the work and its
            # tests live in scripts/racecar_log.py.
            python3 "${RACECAR_LOG_SCRIPT:-$pkg_dir/scripts/racecar_log.py}" "$@"
            ;;

        calibrate)
            # Guided calibration; see scripts/calibration/calibrate.py.
            python3 "${RACECAR_CALIBRATE_SCRIPT:-$pkg_dir/scripts/calibration/calibrate.py}" "$@"
            ;;

        disk|data)
            # The NVMe data drive and the data root; see scripts/racecar_disk.py
            # and racecar_neo_ros2_driver/data_root.py.
            if [[ "$cmd" == "data" ]]; then
                python3 "${RACECAR_DISK_SCRIPT:-$pkg_dir/scripts/racecar_disk.py}" data "$@"
            else
                python3 "${RACECAR_DISK_SCRIPT:-$pkg_dir/scripts/racecar_disk.py}" "$@"
            fi
            ;;

        profile)
            # This car's settings outside the driver folder; see
            # scripts/racecar_profile.py and racecar_neo_ros2_driver/car_profile.py.
            python3 "${RACECAR_PROFILE_SCRIPT:-$pkg_dir/scripts/racecar_profile.py}" "$@"
            ;;

        map)
            # SLAM mapping and localization through racecar-autonomy.service;
            # see scripts/racecar_map.py and scripts/map_control.py.
            python3 "${RACECAR_MAP_SCRIPT:-$pkg_dir/scripts/racecar_map.py}" "$@"
            ;;

        nav)
            # Nav2 goals on the loaded map; see scripts/racecar_nav.py.
            python3 "${RACECAR_NAV_SCRIPT:-$pkg_dir/scripts/racecar_nav.py}" "$@"
            ;;

        simlink)
            # The simulator link; see scripts/racecar_simlink.py.
            python3 "${RACECAR_SIMLINK_SCRIPT:-$pkg_dir/scripts/racecar_simlink.py}" "$@"
            ;;
        health)
            # Hardware checks over time with a saved report; see scripts/health.py.
            python3 "${RACECAR_HEALTH_SCRIPT:-$pkg_dir/scripts/health.py}" "$@"
            ;;

        check)
            # Parked checks before mapping and driving; see scripts/racecar_check.py.
            python3 "$pkg_dir/scripts/racecar_check.py" "$@"
            ;;

        handbook)
            # The handbook pages as static HTML; see scripts/handbook.py.
            python3 "$pkg_dir/scripts/handbook.py" "$@"
            ;;

        status)
            # Whole-car diagnostic. Read-only: it observes topics and reads
            # sysfs, and never commands the hardware. Exits non-zero when a
            # check fails (--strict: unless every check passed), so it is
            # usable from a script.
            python3 "${RACECAR_DIAGNOSE_SCRIPT:-$pkg_dir/scripts/diagnose.py}" "$@"
            ;;

        help|-h|--help|"")
            cat <<'__RC_HELP__'
racecar: RACECAR Neo developer tool

Usage:
    racecar <command> [args]

Commands:
    build               Build racecar_neo_ros2_driver (--symlink-install) and source overlay.
                        Removes dangling symlinks in its build/ and install/ first.
    test                Run the package test suite with verbose results.
    source              Source the workspace overlay into the current shell.
    cd                  Change directory to the racecar_neo_ros2_driver package root.
    teleop              Launch the full teleop stack.
                        Forwards args, e.g. `racecar teleop edgetpu_enable:=false`.
    launch <name>       Shortcut for `ros2 launch racecar_neo_ros2_driver <name>.launch.py`.
                        Examples: racecar launch dotmatrix
                                  racecar launch realsense
                                  racecar launch edgetpu
    lint                Run ruff, black --check and mypy on the package
                        (settings in pyproject.toml); non-zero if any fail.
    udev                Re-install the udev rules (refreshes /dev/neo-pit-pcb etc.).
    watchdog            Run the node watchdog. Logs to ~/logs/latest/watchdog.log.
    eth [action]        eth0 addressing mode; static or DHCP, never both.
                          status    configured mode, live addresses, routes,
                                    and conflict checks (default)
                          static    fixed 192.168.52.(200 + car ID)/24, no gateway and no
                                    IPv6 default route. The default mode.
                          dynamic   address + default route from DHCP
                          monitor   log addressing + link state until interrupted
                        Flags: --addr=CIDR  --force
                        Switching modes drops an SSH session on eth0. Run it
                        from the console or over wlan0.
    wifi [action]       WiFi client on wlan0 (the AP on wlan1 is never touched).
                          status              link, addresses, DNS (default)
                          list [--rescan]     visible networks, one row per SSID
                          connect <ssid>      join; prompts for what it needs
                          disconnect          drop the wlan0 link
                        Enterprise networks ask only for an identity and
                        password. Server validation is always on.
    desktop [action]    GNOME desktop toggle; enabled by default.
                          status    default + active boot target, display
                                    manager, pending reboot (default)
                          enable    boot to the desktop
                          disable   boot headless
                        Applies on the next boot; never ends a running session.
    setup <phase>       Run a setup script. Phases:
                          all          setup_all.sh;
                                         --from N resumes at phase N, --skip N,M
                          car          guided first setup after setup_all and its reboot:
                                         identity, drive, access point, firmware, ESC,
                                         calibration, health, car record (status, done STEP)
                          services     setup_services.sh: install and enable the core units
                          networking   eth0 addressing + ALFA-dongle isolated AP.
                                         Prompts for this car's ID (SSID
                                         racecar-neo-<id>) when none is set.
                                         Flags persist to ~/.config/racecar/networking.env:
                                           --ssid=NAME   --psk=PASS   --channel=N
                                           --ap-addr=CIDR (default 10.42.0.1/24)
                                           --ap-iface=NAME (default wlan1, the ALFA dongle)
                                           --id=N (car number: SSID racecar-neo-N, eth0 .200+N)
                                           --eth-static=CIDR (default 192.168.52.(200 + N)/24)
                                           --eth-mode=static|dynamic
                                           --show
                                           --reset (disable the wlan1 AP + clear saved ID)
                          dashboards   install the lab dashboards' units
                                         (stopped, disabled).
                                         Skip with RACECAR_DASHBOARDS=0.
                          realsense    flash the D435i firmware from
                                         /opt/racecar/firmware. Flags:
                                           --check (report only)  --force
                                           --version X.Y.Z.W  --serial SN  --fw-dir DIR
                          model [FILE or URL]   install the 3D car model
                                         for Car Profile
    service <action>    systemd service control. Actions:
                          install              enable core units; install dashboard units
                          start [name]         default: teleop (watchdog follows)
                          stop [name]          default: teleop
                          restart [name]       default: teleop
                          enable|disable [name] one unit, or the core units
                          logs [name]          journalctl -f for racecar-<name>
                          status               active/enabled summary (default)
                        Core units: teleop, watchdog, dashboard, jupyter, mapview,
                          profile, files, battery-guard
                        Apps: camlabel, terminal (port 8086)
                        Dashboards: webteleop, linefollow, wallfollow, carfollow,
                        markerfollow, instructionfollow, modules, camlabel
                        Starting a driving dashboard stops the other /drive publishers.
                        Bare enable/disable covers the core units only.
    library <action>    Manage racecar_student.pth in user site-packages.
                          --select <folder>   point at ~/jupyter_ws/<folder>/library
                          --list              show valid folders in ~/jupyter_ws
                          --reset             delete the .pth file
                          --status            show current selection
    cleanup             List orphaned racecar processes + FastRTPS SHM segments.
                        Defaults to a dry-run. Pass --force to kill/remove
                        (uses sudo for root-owned PIDs).
    status [flags]      Whole-car diagnostic: devices, sensors, actuators,
                        system, services and network in one pass. Read-only.
                        Exits non-zero when a check fails; WARN still exits 0.
                          --quick             skip the ROS sampling phase
                          --json              machine-readable output
                          --strict            also exit non-zero on WARN/SKIP
                          --section a,b       devices, sensors, actuators,
                                              system, services, network
                          --window SEC        ROS sample window (default 5.0)
    health [step]       Hardware checks over time; each run saves a report to
                        health/ under the data root. Exits 1 when a check fails.
                          all       power, link, then nvme (default)
                          power     the Pi's 5 V input sampled for 30 s,
                                    throttling, the PMIC alarm, the ARM
                                    clock, the battery (teleop running)
                          link      the Teensy UART link for 30 s: frame
                                    rate, lost frames, gaps, CRC failures,
                                    reconnects, resets (teleop running)
                          nvme      the data drive: mount, data root, a
                                    256 MB write and read, free space,
                                    SMART, kernel log errors
                          shake     hold the car and shake it on each axis,
                                    then tap the deck, one timed step at a
                                    time (teleop running)
                          poke      press and wiggle each connector in
                                    config/health.yaml, one at a time
                                    (teleop running)
                        Shake and poke watch the 5 V input, throttling, the
                        PIT link, USB, the drive, data writes, and the sensor
                        rates, and name the step a fault happened in.
                        --seconds N sets the power and link time.
    check [names] [--all]
                        Parked checks with the car still: calibration, IMU
                        at rest, odometry still, lidar, rates, teleop,
                        battery. --all adds racecar health power, link and
                        nvme. Exits 1 when a check fails.
    handbook build [DIR]
                        Write the handbook (docs/handbook/) as static HTML,
                        by default to handbook/ under the data root.
    calibrate [steps]   Calibrate the sensors on the car via a guided session.
                        Sensors to calibrate include:
                          imu         LSM9DS1 accel bias and scale, gyro bias
                          mag         LSM9DS1 magnetometer
                          realsense   RealSense accel bias and scale, gyro bias
                          lidar       lidar yaw from the direction of travel.
                                      The car drives itself while RB is held.
                          odom        gyro yaw scale (circles) and encoder
                                      speed scale (straight drive), both
                                      against the lidar
                          steering    steering trim (straight at steering 0)
                                      and curvature per command, against the
                                      lidar. The car drives itself while RB
                                      is held.
                          dynamics    steering angles, servo time, speeds
                                      and stop distances for the simulator.
                                      The car drives itself while RB is held.
                                      No check.
                        No arguments: all but dynamics.
                        `racecar calibrate status` lists what is calibrated
                        on this car, when, and the stored values.
                        `racecar calibrate check [steps]` verifies each
                        calibration against the live sensors.
                        `racecar calibrate stock [steps]` uses the stock
                        values.
                        `racecar calibrate save [file]` writes every value
                        to one file.
                        `racecar calibrate load file [steps]` loads values
                        from a file.
                        To prepare a car: calibrate. Restart teleop. Run the
                        check.
    data [path]         Where the car's data goes (the data root): the NVMe at
                        /mnt/nvme/data when set up, else ~/data. Programs read
                        it from $RACECAR_DATA_DIR. `path` prints it alone.
    disk [action]       The NVMe data drive. Actions:
                          status    model, serial, size, mount, fstab, health
                          setup     set up a blank drive, or move one from
                                    /data, at /mnt/nvme; copy ~/data onto it
                          format    erase a drive with data on it (asks for
                                    its serial)
                          check     unmount, e2fsck, mount again
    profile [action]    This car's settings, in ~/.config/racecar.
                          (none)        path, car name, files and dates
                          path          the profile folder
                          migrate       move config/*.local.yaml and dashboard
                                        tuning out of the driver folder
                          export FILE   write the profile to FILE (.tar.gz)
                          import FILE   read a profile written by export
    map <action>        Build, save, and load maps (SLAM on top of teleop).
                        Teleop must be running; drive with the gamepad as
                        usual. Maps are in maps/ under the data root.
                          start NAME          start mapping; speed held at the
                                              firmware minimum while mapping
                                                --from SAVED    extend SAVED
                                                --pose x,y,yaw  with --from: the
                                                                car's pose on SAVED
                                                --force         replace NAME (the
                                                                old one is kept)
                          save                save the map; waits for the files
                          stop                stop (a mapping run is autosaved)
                          resume              start the last run again
                          load NAME           localize on NAME; starts from the
                                              car's last pose on it
                                                --pose x,y,yaw  start pose
                                                --global        search the map
                                                --localizer amcl|slam_toolbox
                          recover NAME        keep an autosave as the saved map
                          status              mode, map, localized, pose
                          list                maps; unsaved ones marked
                          info NAME           size, dates, poses, frames
                          foxglove on|off     foxglove_bridge (port 8765) at the
                                              next start or load
                        Poses are in the map frame: meters, meters, radians.
    nav <action>        Drive to a pose on the loaded map with Nav2 (goal, cancel, status).
    simlink <action>    Connect a simulator to the car (on, off, status).
    log <action>        Record and analyze ROS 2 bags. Actions:
                          start [name]        record; bag is <timestamp>_<name>
                                                --topics A B    default: all
                                                --groups A B    groups from racecar log groups
                                                --exclude REGEX
                                                --dir PATH      default: bags/ under the data root
                                                --name NAME     full bag name
                                                --storage mcap|sqlite3
                                                --compression none|lz4
                                                --split-size 500mb, --split-time 5m
                                                --stop-size 2gb, --stop-after 10m
                                                --notes TEXT, --surface TEXT
                                                --force         record anyway when
                                                                the rate outruns the disk
                          stop                stop recording
                          status [--json]     size, rate, elapsed, files, topics
                          list [--json]       recorded bags, newest first
                          groups [--json]     topic groups
                          preset save NAME T  save topics as a preset; preset delete NAME
                          note NAME [TEXT]    set notes; --surface TEXT
                          delete NAME         delete one bag; --yes skips the prompt
                          space [--json]      free space and the largest bags
                          trim NAME           new bag of a time range
                                                --from SEC --to SEC
                                                --topics A B    these topics only
                                                --as NAME       name for the new bag
                          split NAME --at S,S new bags cut at these seconds
                          csv NAME [PLOT]     a plot's values as CSV; no PLOT lists them
                                                --from SEC --to SEC, --out FILE
                          export NAME --to D  data package (.zip) in folder D
                          analyze [bag]       duration, size, per-topic counts and
                                              rates; defaults to the newest bag
                          config              show or set persisted defaults
                        One recording at a time. Recording stops under 2 GB free.
                        Recording every topic can outrun an SD card.
    help                Show this message.

Extra args are forwarded:
    racecar build --cmake-args -DCMAKE_BUILD_TYPE=Release
    racecar launch dotmatrix dotmatrix_config:=/tmp/custom.yaml
__RC_HELP__
            ;;

        *)
            echo "racecar: unknown command '$cmd'. Try 'racecar help'." >&2
            return 2
            ;;
    esac
}

# Bash completion for `racecar`.
_racecar_complete() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    local prev="${COMP_WORDS[COMP_CWORD-1]}"
    local sub="${COMP_WORDS[1]:-}"

    if [[ $COMP_CWORD -eq 1 ]]; then
        COMPREPLY=( $(compgen -W "build test source cd teleop launch lint udev watchdog service setup eth wifi desktop library log calibrate profile disk data cleanup map status health handbook check nav simlink help" -- "$cur") )
        return
    fi

    case "$sub" in
        calibrate)
            COMPREPLY=( $(compgen -W "status check imu mag realsense lidar camera odom steering dynamics --help" -- "$cur") )
            ;;
        launch)
            local launch_dir="$HOME/ros2_ws/src/racecar_neo_ros2_driver/launch"
            if [[ -d "$launch_dir" ]]; then
                local names
                names=$(cd "$launch_dir" && ls *.launch.py 2>/dev/null | sed 's/\.launch\.py$//')
                COMPREPLY=( $(compgen -W "$names" -- "$cur") )
            fi
            ;;
        cleanup)
            COMPREPLY=( $(compgen -W "--dry-run --force --help" -- "$cur") )
            ;;
        library)
            if [[ "$cur" == --select=* || "$prev" == "--select" ]]; then
                local jws="$HOME/jupyter_ws"
                local candidates=""
                if [[ -d "$jws" ]]; then
                    local d
                    for d in "$jws"/*/; do
                        [[ -d "$d" ]] || continue
                        if [[ -f "${d}library/racecar_core.py" ]]; then
                            candidates+="$(basename "$d") "
                        fi
                    done
                fi
                if [[ "$cur" == --select=* ]]; then
                    local prefix="${cur#--select=}"
                    COMPREPLY=( $(compgen -W "$candidates" -- "$prefix") )
                else
                    COMPREPLY=( $(compgen -W "$candidates" -- "$cur") )
                fi
            elif [[ "${COMP_WORDS[2]}" == "install" && $COMP_CWORD -gt 2 ]]; then
                COMPREPLY=( $(compgen -W "--tag --no-labs --help" -- "$cur") )
            else
                COMPREPLY=( $(compgen -W "install --select --select= --list --reset --status --help" -- "$cur") )
            fi
            ;;
        desktop)
            COMPREPLY=( $(compgen -W "status enable disable help" -- "$cur") )
            ;;
        status)
            COMPREPLY=( $(compgen -W "--quick --json --strict --section --window --help" -- "$cur") )
            ;;
        disk)
            COMPREPLY=( $(compgen -W "status setup format check" -- "$cur") )
            ;;
        simlink)
            COMPREPLY=( $(compgen -W "on off status --help" -- "$cur") )
            ;;
        health)
            COMPREPLY=( $(compgen -W "all power link nvme shake poke --seconds --help" -- "$cur") )
            ;;
        handbook)
            COMPREPLY=( $(compgen -W "build --help" -- "$cur") )
            ;;
        check)
            COMPREPLY=( $(compgen -W "calibration imu odometry lidar rates teleop battery power link nvme --all --seconds --help" -- "$cur") )
            ;;
        data)
            COMPREPLY=( $(compgen -W "path" -- "$cur") )
            ;;
        profile)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "path migrate export import" -- "$cur") )
            else
                COMPREPLY=( $(compgen -f -- "$cur") )
            fi
            ;;
        map)
            local maps_dir="${RACECAR_MAP_ROOT:-$HOME/data/maps}"
            local maps=""
            if [[ -d "$maps_dir" ]]; then
                maps=$(cd "$maps_dir" && ls -d */ 2>/dev/null | sed 's#/$##' | grep -vx replaced)
            fi
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "start save stop resume load recover status list info foxglove" -- "$cur") )
            elif [[ "$prev" == "--from" ]]; then
                COMPREPLY=( $(compgen -W "$maps" -- "$cur") )
            elif [[ "$prev" == "--localizer" ]]; then
                COMPREPLY=( $(compgen -W "amcl slam_toolbox" -- "$cur") )
            else
                case "${COMP_WORDS[2]}" in
                    start)
                        COMPREPLY=( $(compgen -W "--from --pose --force" -- "$cur") )
                        ;;
                    load)
                        if [[ $COMP_CWORD -eq 3 ]]; then
                            COMPREPLY=( $(compgen -W "$maps" -- "$cur") )
                        else
                            COMPREPLY=( $(compgen -W "--pose --global --localizer" -- "$cur") )
                        fi
                        ;;
                    recover|info)
                        COMPREPLY=( $(compgen -W "$maps" -- "$cur") )
                        ;;
                    foxglove)
                        COMPREPLY=( $(compgen -W "on off" -- "$cur") )
                        ;;
                esac
            fi
            ;;
        log)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "start stop status list groups preset note delete space trim split csv export analyze config help" -- "$cur") )
            else
                case "${COMP_WORDS[2]}" in
                    start)
                        COMPREPLY=( $(compgen -W "--topics --groups --exclude --dir --name --storage --compression --split-size --split-time --stop-size --stop-after --notes --surface --force --help" -- "$cur") )
                        ;;
                    groups|space)
                        COMPREPLY=( $(compgen -W "--json --help" -- "$cur") )
                        ;;
                    note)
                        COMPREPLY=( $(compgen -W "--surface --dir --help" -- "$cur") )
                        ;;
                    trim)
                        COMPREPLY=( $(compgen -W "--from --to --topics --as --dir --help" -- "$cur") )
                        ;;
                    split)
                        COMPREPLY=( $(compgen -W "--at --dir --help" -- "$cur") )
                        ;;
                    csv)
                        COMPREPLY=( $(compgen -W "--from --to --out --dir --help" -- "$cur") )
                        ;;
                    export)
                        COMPREPLY=( $(compgen -W "--to --dir --help" -- "$cur") )
                        ;;
                    delete)
                        COMPREPLY=( $(compgen -W "--yes --dir --help" -- "$cur") )
                        ;;
                    stop)
                        COMPREPLY=( $(compgen -W "--timeout --help" -- "$cur") )
                        ;;
                    status|analyze)
                        COMPREPLY=( $(compgen -W "--json --help" -- "$cur") )
                        ;;
                    config)
                        COMPREPLY=( $(compgen -W "--topics --dir --storage --compression --reset --help" -- "$cur") )
                        ;;
                    list)
                        COMPREPLY=( $(compgen -W "--dir --json --help" -- "$cur") )
                        ;;
                esac
            fi
            ;;
        wifi)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "status list connect disconnect help" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "connect" && $COMP_CWORD -eq 3 ]]; then
                # Saved client profiles only; the AP profile is bound to wlan1
                # and must never be offered here.
                local ssids
                ssids=$(nmcli -t -f NAME,TYPE con show 2>/dev/null |
                    awk -F: '$2 == "802-11-wireless" { print $1 }')
                COMPREPLY=( $(compgen -W "$ssids" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "connect" ]]; then
                COMPREPLY=( $(compgen -W "--identity= --psk= --ca-cert= --domain-suffix-match=" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "list" ]]; then
                COMPREPLY=( $(compgen -W "--rescan" -- "$cur") )
            fi
            ;;
        eth)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "status static dynamic monitor help" -- "$cur") )
            else
                COMPREPLY=( $(compgen -W "--addr= --force --help" -- "$cur") )
            fi
            ;;
        setup)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "all car services networking realsense model dashboards browser web" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "networking" ]]; then
                COMPREPLY=( $(compgen -W "--ssid= --id= --psk= --channel= --ap-addr= --ap-iface= --eth-static= --eth-mode= --show --reset --help" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "dashboards" ]]; then
                COMPREPLY=( $(compgen -W "--help" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "realsense" ]]; then
                COMPREPLY=( $(compgen -W "--check --force --version --serial --fw-dir --help" -- "$cur") )
            fi
            ;;
        service)
            if [[ $COMP_CWORD -eq 2 ]]; then
                COMPREPLY=( $(compgen -W "install start stop restart enable disable logs status help" -- "$cur") )
            elif [[ $COMP_CWORD -eq 3 ]]; then
                local action="${COMP_WORDS[2]}"
                case "$action" in
                    start|stop|restart|logs|enable|disable)
                        COMPREPLY=( $(compgen -W "teleop watchdog dashboard jupyter mapview profile files battery-guard autonomy terminal browser camlabel capture review simlink webteleop instructionfollow linefollow wallfollow markerfollow carfollow planner modules" -- "$cur") )
                        ;;
                esac
            fi
            ;;
    esac
}
complete -F _racecar_complete racecar

#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# LuCI/netifd adapter for RD05's fixed-interface vendor cfg80211 driver.
# mac80211 is the UCI/UI schema here; the packet path remains rtl8192cd.
# Supports AP mode (hostapd) and Client/STA mode (wpa_supplicant), 1 iface/radio.
. /lib/netifd/netifd-wireless.sh
init_wireless_driver "$@"
RD05_AP_LOCK=/var/run/rd05-wlan-apply.lock.d

rd05_ap_lock() {
	local waited=0
	# mkdir is atomic and available in the base system. Do not remove another
	# operation's lock on timeout, or reclaim a possibly still active lock.
	while ! mkdir "$RD05_AP_LOCK" 2>/dev/null; do
		[ "$waited" -lt 20 ] || {
			echo 'RD05 WLAN operation lock unavailable; retry or reboot after an interrupted operation' >&2
			return 1
		}
		sleep 1
		waited=$((waited + 1))
	done
	trap 'rmdir "$RD05_AP_LOCK"' EXIT
	trap 'exit 1' HUP INT TERM
}

drv_mac80211_cleanup() {
	:
}

drv_mac80211_init_device_config() {
	config_add_string phy country
	config_add_int txpower
}

drv_mac80211_init_iface_config() {
	config_add_string ifname bssid
	config_add_boolean hidden isolate wds
	config_add_int ieee80211w
}

drv_mac80211_init_vlan_config() {
	:
}

drv_mac80211_init_station_config() {
	:
}

rd05_valid_text() {
	# OpenWrt disables BusyBox FEATURE_TR_CLASSES by default. In that build
	# '[:cntrl:]' deletes literal letters, rejecting perfectly valid SSIDs.
	# Octal byte ranges work without optional character-class support and
	# still reject embedded newlines/CR and other config injection.
	[ -n "$1" ] && [ "$1" = "$(printf '%s' "$1" | LC_ALL=C tr -d '\000-\037\177')" ]
}

rd05_wpa_escape() {
	printf '%s' "$1" | sed 's/\\/\\\\/g; s/"/\\"/g'
}

rd05_stop_wpa_band() {
	local band="$1" pidfile ctrl pid n
	pidfile="/var/run/mw5-wifi/wpa_supplicant-$band.pid"
	ctrl="/var/run/mw5-wifi/wpa-ctrl-$band"
	pid="$(cat "$pidfile" 2>/dev/null || true)"
	if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
		kill "$pid" 2>/dev/null || true
		n=0
		while kill -0 "$pid" 2>/dev/null && [ "$n" -lt 4 ]; do
			sleep 1
			n=$((n + 1))
		done
		kill -0 "$pid" 2>/dev/null && kill -9 "$pid" 2>/dev/null || true
	fi
	rm -f "$pidfile"
	rm -rf "$ctrl"
}

rd05_read_vif() {
	json_get_var network_bridge bridge
	json_select config
	json_get_vars mode ssid encryption key ifname bssid hidden isolate wds ieee80211w
	json_select ..
	mode="${mode:-ap}"
	hidden="${hidden:-0}"; isolate="${isolate:-0}"
	[ "${wds:-0}" = 0 ] || { rd05_error=UNSUPPORTED_MODE; return 1; }
	case "$mode" in
		ap)
			case "$encryption" in
				none|'') rd05_enc=open ;;
				psk|psk+aes|psk+ccmp|psk+tkip|psk+tkip+ccmp|psk+tkip+aes) rd05_enc=psk ;;
				psk-mixed|psk-mixed+aes|psk-mixed+ccmp|psk-mixed+tkip|psk-mixed+tkip+ccmp|psk-mixed+tkip+aes) rd05_enc=mixed ;;
				psk2|psk2+aes|psk2+ccmp|psk2+tkip+ccmp|psk2+tkip+aes) rd05_enc=psk2 ;;
				*) rd05_error=UNSUPPORTED_ENCRYPTION; return 1 ;;
			esac
			if [ "${ieee80211w:-0}" != 0 ]; then
				mkdir -p /tmp/mw5-webui
				echo "WARN: $rd05_band ignoring unsupported AP ieee80211w=$ieee80211w" >>/tmp/mw5-webui/netifd-wlan.log
			fi
			case "$hidden:$isolate" in 0:0|0:1|1:0|1:1) ;; *) rd05_error=INVALID_BOOLEAN; return 1 ;; esac
			# netifd supplies the actual bridge associated with the wifi-iface network.
			case "$network_bridge" in ''|*[!a-zA-Z0-9_.:-]*) rd05_error=BRIDGE_NETWORK_REQUIRED; return 1 ;; esac
			;;
		sta)
			case "$encryption" in
				none|'') rd05_enc=open ;;
				psk|psk+aes|psk+ccmp|psk+tkip|psk+tkip+ccmp|psk+tkip+aes) rd05_enc=psk ;;
				psk-mixed|psk-mixed+aes|psk-mixed+ccmp|psk-mixed+tkip|psk-mixed+tkip+ccmp|psk-mixed+tkip+aes) rd05_enc=mixed ;;
				psk2|psk2+aes|psk2+ccmp|psk2+tkip+ccmp|psk2+tkip+aes) rd05_enc=psk2 ;;
				sae|sae+ccmp|sae+aes) rd05_enc=sae ;;
				sae-mixed|sae-mixed+ccmp|sae-mixed+aes) rd05_enc=sae-mixed ;;
				owe|owe+ccmp|owe+aes) rd05_enc=owe ;;
				*) rd05_error=UNSUPPORTED_ENCRYPTION; return 1 ;;
			esac
			if [ -n "$bssid" ]; then
				case "$bssid" in
					[0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F]) ;;
					*) rd05_error=INVALID_BSSID; return 1 ;;
				esac
			fi
			;;
		*)
			rd05_error=UNSUPPORTED_MODE; return 1
			;;
	esac
	[ -z "$ifname" ] || [ "$ifname" = "$rd05_ifname" ] || {
		rd05_error=FIXED_ROOT_INTERFACE; return 1
	}
	rd05_valid_text "$ssid" && [ "${#ssid}" -le 32 ] || {
		rd05_error=INVALID_SSID; return 1
	}
	if [ "$rd05_enc" != open ] && [ "$rd05_enc" != owe ]; then
		rd05_valid_text "$key" && [ "${#key}" -ge 8 ] && [ "${#key}" -le 64 ] || {
			rd05_error=INVALID_WPA2_PASSPHRASE; return 1
		}
	fi
	return 0
}

rd05_validate_vif() {
	rd05_count=$((rd05_count + 1))
	rd05_read_vif || return 1
}

rd05_write_wpa_conf() {
	local conf="$1" ctrl="$2" esc_ssid esc_key
	esc_ssid="$(rd05_wpa_escape "$ssid")"
	{
		echo "ctrl_interface=$ctrl"
		echo "ap_scan=1"
		[ -n "$rd05_country" ] && [ "$rd05_country" != "00" ] && echo "country=$rd05_country"
		echo "network={"
		echo "	ssid=\"$esc_ssid\""
		echo "	scan_ssid=1"
		[ -n "$bssid" ] && echo "	bssid=$bssid"
		case "$rd05_enc" in
			open)
				echo "	key_mgmt=NONE"
				;;
			owe)
				echo "	key_mgmt=OWE"
				echo "	ieee80211w=2"
				;;
			psk)
				echo "	key_mgmt=WPA-PSK"
				echo "	proto=WPA"
				;;
			mixed)
				echo "	key_mgmt=WPA-PSK"
				echo "	proto=WPA RSN"
				;;
			psk2)
				echo "	key_mgmt=WPA-PSK"
				echo "	proto=RSN"
				;;
			sae)
				echo "	key_mgmt=SAE"
				echo "	proto=RSN"
				echo "	ieee80211w=2"
				;;
			sae-mixed)
				echo "	key_mgmt=WPA-PSK SAE"
				echo "	proto=RSN"
				echo "	ieee80211w=1"
				;;
		esac
		if [ "$rd05_enc" != open ] && [ "$rd05_enc" != owe ]; then
			if [ "${#key}" -eq 64 ] && [ -z "$(printf '%s' "$key" | tr -d '0-9a-fA-F')" ]; then
				echo "	psk=$key"
			else
				esc_key="$(rd05_wpa_escape "$key")"
				echo "	psk=\"$esc_key\""
			fi
		fi
		echo "}"
	} >"$conf"
}

rd05_start_sta_vif() {
	local name="$1" pid
	if [ ! -x /usr/sbin/wpa_supplicant ]; then
		rd05_error=WPA_SUPPLICANT_MISSING
		return 1
	fi
	if ! (
		umask 077
		rd05_ap_lock || exit 1
		MW5_WIFI_LIBRARY=1 . /usr/sbin/mw5-wifi
		set_defaults
		load_radio_tuning
		REGDOMAIN="$rd05_country"
		stop_hostapd_band "$rd05_band"
		rd05_stop_wpa_band "$rd05_band"
		probe_driver || exit 1
		wait_radio "$rd05_ifname" || exit 1
		iw reg set "$REGDOMAIN" >>"$LOG_FILE" 2>&1 || true
		ip link set dev "$rd05_ifname" nomaster 2>/dev/null || true
		ip link set dev "$rd05_ifname" down 2>/dev/null || true
		iw dev "$rd05_ifname" set type managed >>"$LOG_FILE" 2>&1 || true
		ip link set dev "$rd05_ifname" up || exit 1
		local wconf wpid wctrl wlog
		wconf="$RUN_DIR/wpa_supplicant-$rd05_band.conf"
		wpid="$RUN_DIR/wpa_supplicant-$rd05_band.pid"
		wctrl="$RUN_DIR/wpa-ctrl-$rd05_band"
		wlog="/tmp/mw5-webui/wpa-$rd05_band.log"
		rm -rf "$wctrl" "$wconf" "$wpid"
		mkdir -p "$RUN_DIR" "$wctrl" /tmp/mw5-webui
		rd05_write_wpa_conf "$wconf" "$wctrl"
		wpa_supplicant -B -s -P "$wpid" -D nl80211 -i "$rd05_ifname" -c "$wconf" >>"$wlog" 2>&1 || exit 1
		sleep 1
		pid="$(cat "$wpid" 2>/dev/null || true)"
		[ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || exit 1
		echo "PASS: $rd05_band STA started on $rd05_ifname SSID=$ssid enc=$rd05_enc pid=$pid"
	) >>/tmp/mw5-webui/netifd-wlan.log 2>&1; then
		rd05_error=WPA_SUPPLICANT_START_FAILED
		return 1
	fi
	pid="$(cat "/var/run/mw5-wifi/wpa_supplicant-$rd05_band.pid" 2>/dev/null)"
	case "$pid" in ''|*[!0-9]*) rd05_error=WPA_SUPPLICANT_PID_MISSING; return 1 ;; esac
	if ! wireless_add_vif "$name" "$rd05_ifname" ||
	   ! wireless_add_process "$pid" /usr/sbin/wpa_supplicant 1; then
		rd05_error=NETIFD_NOTIFY_FAILED
		return 1
	fi
}

rd05_start_vif() {
	local name="$1" pid
	rd05_read_vif || return 1
	if [ "$mode" = sta ]; then
		rd05_start_sta_vif "$name"
		return $?
	fi
	# Do not source the AP front-end into netifd's JSON/global namespace.
	if ! (
		umask 077
		rd05_ap_lock || exit 1
		MW5_WIFI_LIBRARY=1 . /usr/sbin/mw5-wifi
		set_defaults
		load_radio_tuning
		REGDOMAIN="$rd05_country"; BRIDGE="$network_bridge"
		MW5_WIFI_NETIFD=1
		MW5_NETIFD_HIDDEN="$hidden"; MW5_NETIFD_ISOLATE="$isolate"
		rd05_stop_wpa_band "$rd05_band"
		stop_hostapd_band "$rd05_band"
		: mw5_rtknet_reseed netifd-pre-driver
		probe_driver || exit 1
		: mw5_rtknet_reseed netifd-post-driver
		iw reg set "$REGDOMAIN" >>"$LOG_FILE" 2>&1 || exit 1
		rm -f "$RUN_DIR/hostapd-$rd05_band.conf"
		start_radio "$rd05_band" "$rd05_ifname" 1 "$ssid" "$rd05_channel" "$rd05_width" "$rd05_enc" "$key" || exit 1
		: mw5_rtknet_reseed netifd-post-ap
	) >>/tmp/mw5-webui/netifd-wlan.log 2>&1; then
		rd05_error=HOSTAPD_START_FAILED
		return 1
	fi
	pid="$(cat "/var/run/mw5-wifi/hostapd-$rd05_band.pid" 2>/dev/null)"
	case "$pid" in ''|*[!0-9]*) rd05_error=HOSTAPD_PID_MISSING; return 1 ;; esac
	if ! wireless_add_vif "$name" "$rd05_ifname" ||
	   ! wireless_add_process "$pid" /usr/sbin/hostapd 1; then
		rd05_error=NETIFD_NOTIFY_FAILED
		return 1
	fi
}

drv_mac80211_setup() {
	local phy country htmode channel band txpower
	local rd05_band rd05_ifname rd05_width rd05_channel rd05_country
	local rd05_error= rd05_count=0
	local mode ssid encryption key ifname bssid hidden isolate wds ieee80211w rd05_enc
	json_select config
	json_get_vars phy country htmode channel band txpower
	json_select ..
	case "$phy:$band" in
		phy0:5g) rd05_band=5g; rd05_ifname=wlan0 ;;
		phy1:2g) rd05_band=2g; rd05_ifname=wlan1 ;;
		*) wireless_setup_failed INVALID_RADIO; return 1 ;;
	esac
	mkdir -p /tmp/mw5-webui
	case "$rd05_band:$htmode" in
		2g:HT20|5g:HT20|5g:VHT20) rd05_width=20 ;;
		2g:HT40|5g:HT40|5g:VHT40) rd05_width=40 ;;
		5g:VHT80) rd05_width=80 ;;
		2g:*)
			echo "WARN: 2g unsupported/empty htmode='${htmode:-}' -> fallback 20 MHz" >>/tmp/mw5-webui/netifd-wlan.log
			rd05_width=20 ;;
		5g:*)
			echo "WARN: 5g unsupported/empty htmode='${htmode:-}' -> fallback 80 MHz" >>/tmp/mw5-webui/netifd-wlan.log
			rd05_width=80 ;;
	esac
	case "$channel" in
		''|0|auto|*[!0-9]*)
			if [ "$rd05_band" = 5g ]; then rd05_channel=40; else rd05_channel=6; fi
			echo "WARN: $rd05_band channel='${channel:-}' unsupported (no ACS) -> fallback channel=$rd05_channel" >>/tmp/mw5-webui/netifd-wlan.log
			;;
		*)
			[ "${#channel}" -le 3 ] || { wireless_setup_failed INVALID_CHANNEL; return 1; }
			rd05_channel="$channel"
			;;
	esac
	case "${country:-00}" in
		00|[A-Z][A-Z]) rd05_country="${country:-00}" ;;
		*)
			echo "WARN: $rd05_band invalid country='${country:-}' -> fallback 00" >>/tmp/mw5-webui/netifd-wlan.log
			rd05_country=00 ;;
	esac
	if [ -n "$txpower" ]; then
		echo "WARN: $rd05_band ignoring LuCI txpower=$txpower (driver default used)" >>/tmp/mw5-webui/netifd-wlan.log
	fi
	for_each_interface '' rd05_validate_vif
	[ "$rd05_count" = 1 ] || rd05_error=ONE_IFACE_PER_RADIO_REQUIRED
	if [ -n "$rd05_error" ]; then wireless_setup_failed "$rd05_error"; return 1; fi
	mkdir -p /tmp/mw5-webui
	for_each_interface '' rd05_start_vif
	if [ -n "$rd05_error" ]; then
		# This is still SETUP. PROCESS_KILL_ALL is only permitted by netifd
		# in its TEARDOWN handler; stop our own daemon without that notification.
		rd05_stop_radio "$phy" "$rd05_band"
		wireless_setup_failed "$rd05_error"
		return 1
	fi
	wireless_set_data phy="$phy" band="$rd05_band"
	wireless_set_up
}

rd05_stop_radio() {
	local phy="$1" band="$2"
	case "$phy:$band" in phy0:5g|phy1:2g) ;; *) return 1 ;; esac
	if ! (
		rd05_ap_lock || exit 1
		MW5_WIFI_LIBRARY=1 . /usr/sbin/mw5-wifi
		rd05_stop_wpa_band "$band"
		stop_hostapd_band "$band"
		case "$band" in 5g) ip link set wlan0 down ;; 2g) ip link set wlan1 down ;; esac
	) >/dev/null 2>&1; then
		return 1
	fi
}

drv_mac80211_teardown() {
	local phy band
	json_select config
	json_get_vars phy band
	json_select ..
	rd05_stop_radio "$phy" "$band" || return 1
	wireless_process_kill_all
}

add_driver mac80211

#!/usr/bin/env bash
set -euo pipefail

IFACE="${CAN_IFACE:-can0}"
NODE_ID="${PHOTOMETER_NODE_ID:-0x50}"
TEMP_NODE_ID="${PHOTOMETER_TEMP_NODE_ID:-0x51}"
CONDUCTOR_ID="${CONDUCTOR_ID:-0x10}"
CAPTURE_SEC="${CAN_CAPTURE_SEC:-0.45}"
STATUS_CAPTURE_SEC="${CAN_STATUS_CAPTURE_SEC:-0.80}"
RESET_RECOVERY_SEC="${CAN_RESET_RECOVERY_SEC:-1.20}"
BITRATE="${CAN_BITRATE:-1000000}"
SAMPLE_POINT="${CAN_SAMPLE_POINT:-0.750}"

PRIO_HIGH=0
PRIO_NORMAL=1
MSG_COMMAND=0
MSG_ACK=1
MSG_NACK=2
MSG_DATA_DONE_LOG=3

CMD_SRV_GET_DEVICE_INFO=0xF001
CMD_SRV_REBOOT=0xF002
CMD_SRV_FLASH_COMMIT=0xF003
CMD_SRV_GET_UID=0xF004
CMD_SRV_SET_NODE_ID=0xF005
CMD_SRV_FACTORY_RESET=0xF006
CMD_SRV_GET_STATUS=0xF007
CMD_PHOTOMETER_SCAN=0x0401
CMD_PHOTOMETER_GET_WAVELENGTH=0x0403
CMD_UNKNOWN=0xFFFF

ERR_UNKNOWN_CMD=0x0001
ERR_INVALID_DEVICE_ID=0x0002
ERR_INVALID_KEY=0x0004
ERR_INVALID_PARAM=0x0006

DEFAULT_PHOTOMETER_NODE_ID=0x50
PHOTOMETER_ID=0
DEVICE_TYPE_PHOTOMETER=0x04
FW_MAJOR=0x01
FW_MINOR=0x00
CHANNEL_COUNT=8

LAST_CAPTURE=""
PASS_COUNT=0
FAIL_COUNT=0

usage() {
    cat <<EOF
Usage:
  $0 setup
  $0 info
  $0 uid
  $0 status
  $0 smoke
  $0 transport-negative
  $0 service-config
  $0 routing-smoke
  $0 all-safe
  $0 reset-tests
  $0 send <can_id_hex> <data_hex>

Environment:
  CAN_IFACE=can0
  PHOTOMETER_NODE_ID=0x50
  PHOTOMETER_TEMP_NODE_ID=0x51
  CONDUCTOR_ID=0x10
  CAN_BITRATE=1000000
  CAN_SAMPLE_POINT=0.750
  CAN_CAPTURE_SEC=0.45
  CAN_STATUS_CAPTURE_SEC=0.80
  CAN_RESET_RECOVERY_SEC=1.20
  ALLOW_RESET_TESTS=1        required for reset-tests
EOF
}

as_dec() {
    printf "%d" "$(($1))"
}

hex_id() {
    printf "%08X" "$1"
}

hex_u8() {
    printf "%02X" "$(($1 & 0xFF))"
}

node_dec() {
    as_dec "$NODE_ID"
}

temp_node_dec() {
    as_dec "$TEMP_NODE_ID"
}

conductor_dec() {
    as_dec "$CONDUCTOR_ID"
}

build_id() {
    local priority="$1"
    local msg_type="$2"
    local dst="$3"
    local src="$4"

    hex_id "$(( ((priority & 0x7) << 26) | \
                 ((msg_type & 0x3) << 24) | \
                 ((dst & 0xFF) << 16) | \
                 ((src & 0xFF) << 8) ))"
}

command_id() {
    local dst="$1"

    build_id "$PRIO_HIGH" "$MSG_COMMAND" "$dst" "$(conductor_dec)"
}

ack_id() {
    local src="$1"

    build_id "$PRIO_NORMAL" "$MSG_ACK" "$(conductor_dec)" "$src"
}

nack_id() {
    local src="$1"

    build_id "$PRIO_NORMAL" "$MSG_NACK" "$(conductor_dec)" "$src"
}

data_done_id() {
    local src="$1"

    build_id "$PRIO_NORMAL" "$MSG_DATA_DONE_LOG" "$(conductor_dec)" "$src"
}

le16_bytes() {
    local value="$1"

    printf "%02X %02X" "$((value & 0xFF))" "$(((value >> 8) & 0xFF))"
}

cmd_payload() {
    local cmd="$1"
    local device="$2"
    local data="${3:-0000000000}"

    data="${data// /}"
    data="${data^^}"
    printf "%02X%02X%02X%s" "$((cmd & 0xFF))" "$(((cmd >> 8) & 0xFF))" "$((device & 0xFF))" "$data"
}

byte_regex() {
    local bytes="$1"

    bytes="${bytes// /[[:space:]]+}"
    printf "%s" "$bytes"
}

require_tool() {
    command -v "$1" >/dev/null 2>&1 || {
        echo "Missing required tool: $1" >&2
        exit 1
    }
}

cleanup_last_capture() {
    if [[ -n "$LAST_CAPTURE" ]]; then
        rm -f "$LAST_CAPTURE"
        LAST_CAPTURE=""
    fi
}

setup_can() {
    sudo ip link set "$IFACE" down 2>/dev/null || true
    sudo ip link set "$IFACE" type can bitrate "$BITRATE" sample-point "$SAMPLE_POINT" restart-ms 100 loopback off
    sudo ip link set "$IFACE" up
    ip -details -statistics link show "$IFACE"
}

run_capture() {
    local can_id="$1"
    local payload="$2"
    local capture_sec="${3:-$CAPTURE_SEC}"
    local candump_pid
    local send_rc=0

    cleanup_last_capture
    LAST_CAPTURE="$(mktemp)"

    echo "TX ${can_id}#${payload}"
    stdbuf -oL candump -x -t a "$IFACE" >"$LAST_CAPTURE" &
    candump_pid="$!"
    sleep 0.08

    if ! cansend "$IFACE" "${can_id}#${payload}"; then
        send_rc=1
    fi

    sleep "$capture_sec"
    kill "$candump_pid" 2>/dev/null || true
    wait "$candump_pid" 2>/dev/null || true

    cat "$LAST_CAPTURE"
    return "$send_rc"
}

expect_frame_prefix() {
    local can_id="$1"
    local byte_prefix="$2"
    local description="$3"
    local regex

    regex="$(byte_regex "$byte_prefix")"
    if grep -Eq "\\b${can_id}\\b.*\\[8\\][[:space:]]+${regex}" "$LAST_CAPTURE"; then
        return 0
    fi

    echo "Missing ${description}: ${can_id} [8] ${byte_prefix}" >&2
    return 1
}

expect_ack() {
    local src="$1"
    local cmd="$2"

    expect_frame_prefix "$(ack_id "$src")" "$(le16_bytes "$cmd")" "ACK"
}

expect_nack() {
    local src="$1"
    local cmd="$2"
    local err="$3"

    expect_frame_prefix "$(nack_id "$src")" "$(le16_bytes "$cmd") $(le16_bytes "$err")" "NACK"
}

expect_done() {
    local src="$1"
    local cmd="$2"
    local device="$3"

    expect_frame_prefix "$(data_done_id "$src")" "01 $(le16_bytes "$cmd") $(hex_u8 "$device")" "DONE"
}

expect_data_prefix() {
    local src="$1"
    local byte_prefix="$2"
    local description="$3"

    expect_frame_prefix "$(data_done_id "$src")" "$byte_prefix" "$description"
}

expect_data_count() {
    local src="$1"
    local expected="$2"
    local count

    count="$(grep -Ec "\\b$(data_done_id "$src")\\b.*\\[8\\][[:space:]]+02[[:space:]]" "$LAST_CAPTURE" || true)"
    if [[ "$count" == "$expected" ]]; then
        return 0
    fi

    echo "Expected ${expected} DATA frames from node $(hex_u8 "$src"), got ${count}" >&2
    return 1
}

expect_no_response_from() {
    local src="$1"
    local ack
    local nack
    local data

    ack="$(ack_id "$src")"
    nack="$(nack_id "$src")"
    data="$(data_done_id "$src")"

    if grep -Eq "\\b(${ack}|${nack}|${data})\\b" "$LAST_CAPTURE"; then
        echo "Unexpected response from node $(hex_u8 "$src")" >&2
        return 1
    fi

    return 0
}

probe_info_for_node() {
    local node="$1"
    local payload

    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_GET_DEVICE_INFO" || return 1
    expect_data_count "$node" 3 || return 1
    expect_data_prefix "$node" "02 00 $(hex_u8 "$DEVICE_TYPE_PHOTOMETER") $(hex_u8 "$FW_MAJOR") $(hex_u8 "$FW_MINOR") $(hex_u8 "$CHANNEL_COUNT")" "device info header" || return 1
    expect_data_prefix "$node" "02 82" "device info last DATA sequence" || return 1
    expect_done "$node" "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID" || return 1
}

test_info_direct() {
    probe_info_for_node "$(node_dec)"
}

test_info_broadcast() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    run_capture "$(command_id 0)" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_GET_DEVICE_INFO" || return 1
    expect_data_count "$node" 3 || return 1
    expect_done "$node" "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID" || return 1
}

test_uid() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_UID" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_GET_UID" || return 1
    expect_data_count "$node" 2 || return 1
    expect_data_prefix "$node" "02 00" "UID DATA seq0" || return 1
    expect_data_prefix "$node" "02 81" "UID DATA last sequence" || return 1
    expect_done "$node" "$CMD_SRV_GET_UID" "$PHOTOMETER_ID" || return 1
}

test_status() {
    local node
    local payload
    local i
    local seq
    local metric

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_STATUS" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$node")" "$payload" "$STATUS_CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_GET_STATUS" || return 1
    expect_data_count "$node" 18 || return 1

    for ((i = 0; i < 18; i += 1)); do
        seq="$i"
        if (( i == 17 )); then
            seq=$((0x80 | i))
        fi

        metric=$((i + 1))
        expect_data_prefix "$node" "$(printf "02 %02X %02X %02X" "$seq" "$((metric & 0xFF))" "$(((metric >> 8) & 0xFF))")" "GET_STATUS metric ${metric}" || return 1
    done

    expect_done "$node" "$CMD_SRV_GET_STATUS" "$PHOTOMETER_ID" || return 1
}

test_unknown_command() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_UNKNOWN" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_UNKNOWN" || return 1
    expect_nack "$node" "$CMD_UNKNOWN" "$ERR_UNKNOWN_CMD" || return 1
}

test_foreign_destination() {
    local node
    local foreign
    local payload

    node="$(node_dec)"
    foreign=$((node == 0x40 ? 0x41 : 0x40))
    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$foreign")" "$payload" "$CAPTURE_SEC" || return 1

    expect_no_response_from "$node"
}

test_wrong_message_type() {
    local node
    local payload
    local can_id

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    can_id="$(build_id "$PRIO_HIGH" "$MSG_ACK" "$node" "$(conductor_dec)")"
    run_capture "$can_id" "$payload" "$CAPTURE_SEC" || return 1

    expect_no_response_from "$node"
}

test_wrong_dlc() {
    local node
    local payload

    node="$(node_dec)"
    payload="01F00000000000"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_no_response_from "$node"
}

test_standard_id() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    run_capture "120" "$payload" "$CAPTURE_SEC" || return 1

    expect_no_response_from "$node"
}

test_broadcast_get_uid_dropped() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_GET_UID" "$PHOTOMETER_ID")"
    run_capture "$(command_id 0)" "$payload" "$CAPTURE_SEC" || return 1

    expect_no_response_from "$node"
}

test_flash_commit() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_FLASH_COMMIT" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_FLASH_COMMIT" || return 1
    expect_done "$node" "$CMD_SRV_FLASH_COMMIT" "$PHOTOMETER_ID" || return 1

    probe_info_for_node "$node"
}

test_set_node_id_roundtrip() {
    local old_node
    local temp_node
    local payload

    old_node="$(node_dec)"
    temp_node="$(temp_node_dec)"

    if (( old_node == temp_node )); then
        echo "PHOTOMETER_TEMP_NODE_ID must differ from PHOTOMETER_NODE_ID" >&2
        return 1
    fi

    payload="$(cmd_payload "$CMD_SRV_SET_NODE_ID" "$temp_node")"
    run_capture "$(command_id "$old_node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$old_node" "$CMD_SRV_SET_NODE_ID" || return 1
    expect_done "$temp_node" "$CMD_SRV_SET_NODE_ID" "$temp_node" || return 1

    payload="$(cmd_payload "$CMD_SRV_GET_DEVICE_INFO" "$PHOTOMETER_ID")"
    run_capture "$(command_id "$old_node")" "$payload" "$CAPTURE_SEC" || return 1
    expect_no_response_from "$temp_node" || return 1

    probe_info_for_node "$temp_node" || return 1

    payload="$(cmd_payload "$CMD_SRV_SET_NODE_ID" "$old_node")"
    run_capture "$(command_id "$temp_node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$temp_node" "$CMD_SRV_SET_NODE_ID" || return 1
    expect_done "$old_node" "$CMD_SRV_SET_NODE_ID" "$old_node" || return 1

    probe_info_for_node "$old_node" || return 1
}

test_invalid_node_id() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_SET_NODE_ID" "$(conductor_dec)")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_SET_NODE_ID" || return 1
    expect_nack "$node" "$CMD_SRV_SET_NODE_ID" "$ERR_INVALID_PARAM" || return 1
}

test_reboot_wrong_key() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_REBOOT" "$PHOTOMETER_ID" "0000000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_REBOOT" || return 1
    expect_nack "$node" "$CMD_SRV_REBOOT" "$ERR_INVALID_KEY" || return 1
}

test_factory_reset_wrong_key() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_FACTORY_RESET" "$PHOTOMETER_ID" "0000000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_FACTORY_RESET" || return 1
    expect_nack "$node" "$CMD_SRV_FACTORY_RESET" "$ERR_INVALID_KEY" || return 1
}

test_invalid_wavelength_channel() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_PHOTOMETER_SCAN" 8 "0000000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_PHOTOMETER_SCAN" || return 1
    expect_nack "$node" "$CMD_PHOTOMETER_SCAN" "$ERR_INVALID_DEVICE_ID" || return 1
}

test_scan_rejects_reserved_payload() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_PHOTOMETER_SCAN" 0 "0100000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_PHOTOMETER_SCAN" || return 1
    expect_nack "$node" "$CMD_PHOTOMETER_SCAN" "$ERR_INVALID_PARAM" || return 1
}

test_get_wavelength_channel_zero() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_PHOTOMETER_GET_WAVELENGTH" 0 "0000000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_PHOTOMETER_GET_WAVELENGTH" || return 1
    expect_data_count "$node" 1 || return 1
    expect_data_prefix "$node" "02 80 00 54 01 00 00 00" "GET_WAVELENGTH channel 0 DATA" || return 1
    expect_done "$node" "$CMD_PHOTOMETER_GET_WAVELENGTH" 0 || return 1
}

require_reset_tests_enabled() {
    if [[ "${ALLOW_RESET_TESTS:-0}" == "1" ]]; then
        return 0
    fi

    echo "reset-tests requires ALLOW_RESET_TESTS=1" >&2
    return 1
}

test_reboot_valid_key() {
    local node
    local payload

    node="$(node_dec)"
    payload="$(cmd_payload "$CMD_SRV_REBOOT" "$PHOTOMETER_ID" "AA55000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_REBOOT" || return 1
    expect_done "$node" "$CMD_SRV_REBOOT" "$PHOTOMETER_ID" || return 1

    sleep "$RESET_RECOVERY_SEC"
    probe_info_for_node "$node"
}

test_factory_reset_valid_key() {
    local node
    local default_node
    local payload

    node="$(node_dec)"
    default_node="$(as_dec "$DEFAULT_PHOTOMETER_NODE_ID")"
    payload="$(cmd_payload "$CMD_SRV_FACTORY_RESET" "$PHOTOMETER_ID" "ADDE000000")"
    run_capture "$(command_id "$node")" "$payload" "$CAPTURE_SEC" || return 1

    expect_ack "$node" "$CMD_SRV_FACTORY_RESET" || return 1
    expect_done "$node" "$CMD_SRV_FACTORY_RESET" "$PHOTOMETER_ID" || return 1

    sleep "$RESET_RECOVERY_SEC"
    probe_info_for_node "$default_node"
}

run_test() {
    local name="$1"
    local fn="$2"

    echo
    echo "== ${name} =="

    if "$fn"; then
        echo "PASS: ${name}"
        PASS_COUNT=$((PASS_COUNT + 1))
    else
        echo "FAIL: ${name}" >&2
        FAIL_COUNT=$((FAIL_COUNT + 1))
    fi

    cleanup_last_capture
}

run_smoke() {
    run_test "F001 GET_DEVICE_INFO direct" test_info_direct
    run_test "F001 GET_DEVICE_INFO broadcast" test_info_broadcast
    run_test "F004 GET_UID" test_uid
    run_test "F007 GET_STATUS" test_status
    run_test "Unknown command ACK/NACK" test_unknown_command
    run_test "Broadcast F004 drop" test_broadcast_get_uid_dropped
}

run_transport_negative() {
    run_test "Foreign destination drop" test_foreign_destination
    run_test "Wrong message type drop" test_wrong_message_type
    run_test "Wrong DLC drop" test_wrong_dlc
    run_test "Standard ID drop/filter" test_standard_id
}

run_service_config() {
    run_test "F003 FLASH_COMMIT" test_flash_commit
    run_test "F005 SET_NODE_ID roundtrip" test_set_node_id_roundtrip
    run_test "F005 invalid NodeID" test_invalid_node_id
    run_test "F002 REBOOT wrong key" test_reboot_wrong_key
    run_test "F006 FACTORY_RESET wrong key" test_factory_reset_wrong_key
}

run_routing_smoke() {
    run_test "Invalid wavelength channel" test_invalid_wavelength_channel
    run_test "SCAN rejects reserved payload" test_scan_rejects_reserved_payload
    run_test "GET_WAVELENGTH channel 0" test_get_wavelength_channel_zero
}

run_all_safe() {
    run_smoke
    run_transport_negative
    run_service_config
    run_routing_smoke
}

run_reset_tests() {
    require_reset_tests_enabled || return 1
    run_test "F002 REBOOT valid key" test_reboot_valid_key
    run_test "F006 FACTORY_RESET valid key" test_factory_reset_valid_key
}

print_summary() {
    echo
    echo "Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed"

    if (( FAIL_COUNT > 0 )); then
        return 1
    fi

    return 0
}

main() {
    require_tool cansend
    require_tool candump

    case "${1:-}" in
        setup)
            setup_can
            ;;
        info)
            run_test "F001 GET_DEVICE_INFO direct" test_info_direct
            print_summary
            ;;
        uid)
            run_test "F004 GET_UID" test_uid
            print_summary
            ;;
        status)
            run_test "F007 GET_STATUS" test_status
            print_summary
            ;;
        smoke)
            run_smoke
            print_summary
            ;;
        transport-negative)
            run_transport_negative
            print_summary
            ;;
        service-config)
            run_service_config
            print_summary
            ;;
        routing-smoke)
            run_routing_smoke
            print_summary
            ;;
        all-safe)
            run_all_safe
            print_summary
            ;;
        reset-tests)
            run_reset_tests
            print_summary
            ;;
        send)
            if [[ $# -ne 3 ]]; then
                usage
                exit 1
            fi
            run_capture "$2" "$3" "$CAPTURE_SEC"
            cleanup_last_capture
            ;;
        *)
            usage
            exit 1
            ;;
    esac
}

trap cleanup_last_capture EXIT
main "$@"

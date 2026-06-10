import struct
import time
import serial
import shlex
import sys

# =========================
# App constants
# =========================

KNOWN_NODES = [1, 2, 3, 4]
BROADCAST_QUERY_GAP_SEC = 0.1
AM_BROADCAST_ADDR = 0xFFFF

AM_MY_PACKET = 0x93
BASE_STATION_ADDR = 5

# mote raw frame 기준 group = 0x00
AM_GROUP_DEFAULT = 0x00

MSG_CMD_REQ = 1
MSG_CMD_RESP = 2

CMD_GET_LED = 1
CMD_SET_LED = 2
CMD_GET_VOLTAGE = 3
CMD_GET_TEMP = 4
CMD_GET_CHANNEL = 5
CMD_GET_TX_POWER = 6
CMD_GET_LOCALTIME = 7
CMD_GET_GLOBALTIME = 8
CMD_GET_FTSP_VALID = 9
CMD_GET_FTSP_ROOT = 10
CMD_GET_EVENTS = 11
CMD_CLEAR_EVENTS = 12
CMD_NODE_HELLO = 13
CMD_GET_NEXT_ALIVE = 14
CMD_EVENT_FORWARD = 15

STATUS_OK = 0
STATUS_ERROR = 1
STATUS_BUSY = 2
STATUS_UNKNOWN_CMD = 3
STATUS_DONE = 4
STATUS_EMPTY = 5

CMD_NAME_TO_ID = {
    "get-led": CMD_GET_LED,
    "set-led": CMD_SET_LED,
    "get-voltage": CMD_GET_VOLTAGE,
    "get-temp": CMD_GET_TEMP,
    "get-channel": CMD_GET_CHANNEL,
    "get-tx-power": CMD_GET_TX_POWER,
    "get-localtime": CMD_GET_LOCALTIME,
    "get-globaltime": CMD_GET_GLOBALTIME,
    "get-ftsp-valid": CMD_GET_FTSP_VALID,
    "get-ftsp-root": CMD_GET_FTSP_ROOT,
    "get-events": CMD_GET_EVENTS,
    "clear-events": CMD_CLEAR_EVENTS,
    "get-next-alive": CMD_GET_NEXT_ALIVE,
}

CMD_ID_TO_NAME = {
    CMD_GET_LED: "get-led",
    CMD_SET_LED: "set-led",
    CMD_GET_VOLTAGE: "get-voltage",
    CMD_GET_TEMP: "get-temp",
    CMD_GET_CHANNEL: "get-channel",
    CMD_GET_TX_POWER: "get-tx-power",
    CMD_GET_LOCALTIME: "get-localtime",
    CMD_GET_GLOBALTIME: "get-globaltime",
    CMD_GET_FTSP_VALID: "get-ftsp-valid",
    CMD_GET_FTSP_ROOT: "get-ftsp-root",
    CMD_GET_EVENTS: "get-events",
    CMD_CLEAR_EVENTS: "clear-events",
    CMD_GET_NEXT_ALIVE: "get-next-alive",
    CMD_EVENT_FORWARD: "event-forward",
}

STATUS_NAME = {
    STATUS_OK: "OK",
    STATUS_ERROR: "ERROR",
    STATUS_BUSY: "BUSY",
    STATUS_UNKNOWN_CMD: "UNKNOWN_CMD",
    STATUS_DONE: "DONE",
    STATUS_EMPTY: "EMPTY",
}


# =========================
# TinyOS serial constants
# =========================

HDLC_FLAG = 0x7E
HDLC_ESCAPE = 0x7D
HDLC_ESCAPE_MASK = 0x20

SERIAL_PROTO_PACKET_NOACK = 0x45
SERIAL_DISPATCH_AM = 0x00

# my_packet_t:
# nx_uint8_t  msg_type
# nx_uint8_t  cmd
# nx_uint16_t seq_num
# nx_uint16_t src
# nx_uint16_t target
# nx_uint16_t value
# nx_uint8_t  status
# nx_uint32_t time_value
# nx_uint8_t  event_index
# nx_uint8_t  event_count
# nx_uint16_t event_owner
# nx_uint16_t event_id
# nx_uint16_t event_value

APP_PAYLOAD_FMT = ">BBHHHHBIBBHHH"
APP_PAYLOAD_SIZE = struct.calcsize(APP_PAYLOAD_FMT)

# TinyOS Serial AM header:
# dispatch 1B
# dest     2B
# src      2B
# length   1B
# group    1B
# type     1B

SERIAL_AM_HEADER_FMT = ">BHHBBB"
SERIAL_AM_HEADER_SIZE = struct.calcsize(SERIAL_AM_HEADER_FMT)


# =========================
# CRC / HDLC
# =========================

def crc_byte(crc: int, b: int) -> int:
    crc = ((crc >> 8) & 0xFF) | ((crc << 8) & 0xFFFF)
    crc ^= b
    crc ^= (crc & 0xFF) >> 4
    crc ^= (crc << 12) & 0xFFFF
    crc ^= ((crc & 0xFF) << 5) & 0xFFFF
    return crc & 0xFFFF


def crc16(data: bytes) -> int:
    crc = 0

    for b in data:
        crc = crc_byte(crc, b)

    return crc & 0xFFFF


def hdlc_escape(data: bytes) -> bytes:
    out = bytearray()

    for b in data:
        if b == HDLC_FLAG or b == HDLC_ESCAPE:
            out.append(HDLC_ESCAPE)
            out.append(b ^ HDLC_ESCAPE_MASK)
        else:
            out.append(b)

    return bytes(out)


def hdlc_unescape(data: bytes) -> bytes:
    out = bytearray()
    escaping = False

    for b in data:
        if escaping:
            out.append(b ^ HDLC_ESCAPE_MASK)
            escaping = False
        elif b == HDLC_ESCAPE:
            escaping = True
        else:
            out.append(b)

    return bytes(out)


def make_frame(serial_am_packet: bytes) -> bytes:
    body = bytes([SERIAL_PROTO_PACKET_NOACK]) + serial_am_packet
    crc = crc16(body)

    # TinyOS serial footer CRC: little-endian
    body += struct.pack("<H", crc)

    return (
        bytes([HDLC_FLAG])
        + hdlc_escape(body)
        + bytes([HDLC_FLAG])
    )


def read_frame(ser: serial.Serial, timeout: float, debug: bool = False):
    deadline = time.time() + timeout
    in_frame = False
    raw = bytearray()

    while time.time() < deadline:
        b = ser.read(1)

        if not b:
            continue

        x = b[0]

        if x == HDLC_FLAG:
            if not in_frame:
                in_frame = True
                raw.clear()
                continue

            if len(raw) == 0:
                continue

            decoded = hdlc_unescape(bytes(raw))

            if debug:
                print(f"[RX decoded] {decoded.hex(' ')}")

            if len(decoded) < 3:
                raw.clear()
                continue

            body = decoded[:-2]
            recv_crc = struct.unpack("<H", decoded[-2:])[0]
            calc_crc = crc16(body)

            if recv_crc != calc_crc:
                if debug:
                    print(
                        f"[CRC error] "
                        f"recv=0x{recv_crc:04x}, "
                        f"calc=0x{calc_crc:04x}"
                    )

                raw.clear()
                continue

            return body

        else:
            if in_frame:
                raw.append(x)

    return None


# =========================
# Packet encode / decode
# =========================

def build_payload(
    msg_type,
    cmd,
    seq_num,
    src,
    target,
    value,
    status,
    time_value=0,
    event_index=0,
    event_count=0,
    event_owner=0,
    event_id=0,
    event_value=0,
):
    return struct.pack(
        APP_PAYLOAD_FMT,
        msg_type & 0xFF,
        cmd & 0xFF,
        seq_num & 0xFFFF,
        src & 0xFFFF,
        target & 0xFFFF,
        value & 0xFFFF,
        status & 0xFF,
        time_value & 0xFFFFFFFF,
        event_index & 0xFF,
        event_count & 0xFF,
        event_owner & 0xFFFF,
        event_id & 0xFFFF,
        event_value & 0xFFFF,
    )


def parse_payload(payload: bytes):
    if len(payload) != APP_PAYLOAD_SIZE:
        raise ValueError(
            f"invalid app payload size: {len(payload)}"
        )

    (
        msg_type,
        cmd,
        seq_num,
        src,
        target,
        value,
        status,
        time_value,
        event_index,
        event_count,
        event_owner,
        event_id,
        event_value,
    ) = struct.unpack(APP_PAYLOAD_FMT, payload)

    return {
        "msg_type": msg_type,
        "cmd": cmd,
        "seq_num": seq_num,
        "src": src,
        "target": target,
        "value": value,
        "status": status,
        "time_value": time_value,
        "event_index": event_index,
        "event_count": event_count,
        "event_owner": event_owner,
        "event_id": event_id,
        "event_value": event_value,
    }


def build_serial_am_packet(payload: bytes, group: int):
    header = struct.pack(
        SERIAL_AM_HEADER_FMT,
        SERIAL_DISPATCH_AM,
        BASE_STATION_ADDR,
        BASE_STATION_ADDR,
        len(payload),
        group & 0xFF,
        AM_MY_PACKET,
    )

    return header + payload


def parse_serial_am_packet(packet: bytes):
    if len(packet) < SERIAL_AM_HEADER_SIZE:
        return None

    dispatch, dest, src, length, group, am_type = struct.unpack(
        SERIAL_AM_HEADER_FMT,
        packet[:SERIAL_AM_HEADER_SIZE],
    )

    payload_start = SERIAL_AM_HEADER_SIZE
    payload_end = payload_start + length
    payload = packet[payload_start:payload_end]

    return {
        "dispatch": dispatch,
        "dest": dest,
        "src": src,
        "length": length,
        "group": group,
        "am_type": am_type,
        "payload": payload,
    }


def send_cmd(
    ser,
    group,
    seq_num,
    target,
    cmd,
    value,
    debug=False,
):
    payload = build_payload(
        msg_type=MSG_CMD_REQ,
        cmd=cmd,
        seq_num=seq_num,
        src=BASE_STATION_ADDR,
        target=target,
        value=value,
        status=0,
        time_value=0,
    )

    serial_am = build_serial_am_packet(payload, group)
    frame = make_frame(serial_am)

    if debug:
        print(f"[TX serial_am] {serial_am.hex(' ')}")
        print(f"[TX frame]     {frame.hex(' ')}")

    ser.write(frame)
    ser.flush()


def recv_one(ser, timeout, debug=False):
    body = read_frame(
        ser,
        timeout,
        debug=debug,
    )

    if body is None:
        return None

    protocol = body[0]
    data = body[1:]

    if debug:
        print(f"[RX protocol] 0x{protocol:02x}")
        print(f"[RX packet]   {data.hex(' ')}")

    if protocol != SERIAL_PROTO_PACKET_NOACK:
        return {
            "protocol": protocol,
            "serial_am": None,
            "app": None,
        }

    serial_am = parse_serial_am_packet(data)

    if serial_am is None:
        return {
            "protocol": protocol,
            "serial_am": None,
            "app": None,
        }

    app = None

    if (
        serial_am["dispatch"] == SERIAL_DISPATCH_AM
        and serial_am["am_type"] == AM_MY_PACKET
        and serial_am["length"] == APP_PAYLOAD_SIZE
        and len(serial_am["payload"]) == APP_PAYLOAD_SIZE
    ):
        app = parse_payload(serial_am["payload"])

    return {
        "protocol": protocol,
        "serial_am": serial_am,
        "app": app,
    }


def wait_response(
    ser,
    seq_num,
    timeout,
    debug=False,
):
    """
    Wait until the first response with matching seq_num arrives.

    For broadcast query commands, multiple SensorNodes may respond almost
    simultaneously. This function intentionally returns only the first
    successfully received response.
    """
    deadline = time.time() + timeout

    while time.time() < deadline:
        remain = max(0.1, deadline - time.time())

        pkt = recv_one(
            ser,
            remain,
            debug=debug,
        )

        if pkt is None:
            continue

        app = pkt.get("app")

        if app is None:
            if debug:
                print("[RX ignored] non app packet")

            continue

        if app["msg_type"] != MSG_CMD_RESP:
            if debug:
                print("[RX ignored] not response")

            continue

        if app["seq_num"] != seq_num:
            if debug:
                print(
                    f"[RX ignored] seq mismatch: "
                    f"got {app['seq_num']}, "
                    f"want {seq_num}"
                )

            continue

        return pkt

    return None

def collect_broadcast_responses(
    ser,
    seq_num,
    timeout,
    expected_nodes=None,
    debug=False,
):
    """
    Send one broadcast request and collect responses from multiple nodes.
    Responses with the same seq_num are deduplicated by source node.
    """
    if expected_nodes is None:
        expected_nodes = KNOWN_NODES

    deadline = time.time() + timeout
    responses_by_src = {}

    while time.time() < deadline:
        remain = max(0.05, deadline - time.time())

        pkt = recv_one(
            ser=ser,
            timeout=remain,
            debug=debug,
        )

        if pkt is None:
            continue

        app = pkt.get("app")

        if app is None:
            continue

        if app["msg_type"] != MSG_CMD_RESP:
            continue

        if app["seq_num"] != seq_num:
            if debug:
                print(
                    f"[RX ignored] seq mismatch: "
                    f"got {app['seq_num']}, want {seq_num}"
                )
            continue

        src = app["src"]

        # Duplicate response from the same node is ignored.
        if src in responses_by_src:
            continue

        responses_by_src[src] = pkt

        print_app_packet(pkt)
        print()

        # Finish early if all expected nodes responded.
        if all(node_id in responses_by_src for node_id in expected_nodes):
            break

    return responses_by_src

# =========================
# Event collection
# =========================

def collect_event_responses(
    ser,
    seq_num,
    timeout,
    expected_nodes=None,
    debug=False,
):
    """
    Collect GET_EVENTS responses after one broadcast request.

    Each SensorNode may return multiple event packets.
    Results are grouped by the node currently storing each event.
    """
    if expected_nodes is None:
        expected_nodes = KNOWN_NODES

    deadline = time.time() + timeout

    results_by_holder = {
        node_id: {
            "src": node_id,
            "got_any": False,
            "status": None,
            "expected_count": None,
            "events": [],
        }
        for node_id in expected_nodes
    }

    while time.time() < deadline:
        remain = max(0.05, deadline - time.time())

        pkt = recv_one(
            ser=ser,
            timeout=remain,
            debug=debug,
        )

        if pkt is None:
            continue

        app = pkt.get("app")

        if app is None:
            continue

        if app["msg_type"] != MSG_CMD_RESP:
            continue

        if app["cmd"] != CMD_GET_EVENTS:
            continue

        if app["seq_num"] != seq_num:
            continue

        holder = app["src"]

        if holder not in results_by_holder:
            results_by_holder[holder] = {
                "src": holder,
                "got_any": False,
                "status": None,
                "expected_count": None,
                "events": [],
            }

        result = results_by_holder[holder]

        result["got_any"] = True
        result["status"] = app["status"]

        if app["status"] == STATUS_EMPTY:
            result["expected_count"] = 0
            continue

        if app["status"] != STATUS_OK:
            continue

        result["expected_count"] = app["event_count"]

        duplicate = any(
            old["event_index"] == app["event_index"]
            and old["event_owner"] == app["event_owner"]
            and old["event_id"] == app["event_id"]
            for old in result["events"]
        )

        if not duplicate:
            result["events"].append(app)

        # Stop early when every expected node has completed its response.
        all_done = True

        for node_id in expected_nodes:
            node_result = results_by_holder[node_id]

            if not node_result["got_any"]:
                all_done = False
                break

            if node_result["status"] == STATUS_EMPTY:
                continue

            if node_result["status"] != STATUS_OK:
                continue

            if len(node_result["events"]) < node_result["expected_count"]:
                all_done = False
                break

        if all_done:
            break

    return results_by_holder

def print_events_by_owner(results_by_holder: dict):
    """
    Print events grouped by original owner node, not by the node currently
    storing the event. Delegated events appear under their original owner.
    """
    events_by_owner = {}
    holders_no_response = []
    holders_error = []

    for holder_id, result in results_by_holder.items():
        status = result.get("status")

        if not result.get("got_any"):
            holders_no_response.append(holder_id)
            continue

        if status not in (STATUS_OK, STATUS_EMPTY):
            holders_error.append(
                (holder_id, status)
            )
            continue

        for ev in result.get("events", []):
            item = dict(ev)
            item["holder"] = holder_id

            owner = item.get(
                "event_owner",
                0,
            )

            events_by_owner.setdefault(
                owner,
                [],
            ).append(item)

    if not events_by_owner:
        print("  <empty>")

        if holders_no_response:
            print(
                f"  no response from holders: "
                f"{holders_no_response}"
            )

        if holders_error:
            err_text = ", ".join(
                f"node {h}="
                f"{STATUS_NAME.get(s, f'status-{s}')}"
                for h, s in holders_error
            )

            print(f"  errors: {err_text}")

        print()
        return

    for owner in sorted(events_by_owner):
        events = events_by_owner[owner]

        events.sort(
            key=lambda ev: (
                ev.get("time_value", 0),
                ev.get("event_id", 0),
                ev.get("holder", 0),
            )
        )

        print(f"node {owner} events:")

        for idx, ev in enumerate(
            events,
            start=1,
        ):
            holder = ev.get(
                "holder",
                0,
            )

            if holder == owner:
                delegated = ""
            else:
                delegated = f" stored_at={holder}"

            print(
                f"  [{idx}/{len(events)}] "
                f"id={ev['event_id']} "
                f"value={ev['event_value']} "
                f"global_time={ev['time_value']} ms"
                f"{delegated}"
            )

        print()

    if holders_no_response:
        print(
            f"Note: no response from holders: "
            f"{holders_no_response}"
        )

    if holders_error:
        err_text = ", ".join(
            f"node {h}="
            f"{STATUS_NAME.get(s, f'status-{s}')}"
            for h, s in holders_error
        )

        print(
            f"Note: errors while reading holders: "
            f"{err_text}"
        )

    print()


# =========================
# Command execution
# =========================

def run_one_command(
    ser,
    group: int,
    seq_num: int,
    target: int,
    app_cmd: int,
    value: int,
    timeout: float,
    debug: bool,
):
    if debug:
        cmd_name = CMD_ID_TO_NAME.get(
            app_cmd,
            f"cmd-{app_cmd}",
        )

        print(
            f"TX: cmd={cmd_name}, "
            f"target={target}, "
            f"value={value}, "
            f"seq={seq_num}, "
            f"group=0x{group:02x}"
        )

    send_cmd(
        ser=ser,
        group=group,
        seq_num=seq_num,
        target=target,
        cmd=app_cmd,
        value=value,
        debug=debug,
    )

    resp = wait_response(
        ser=ser,
        seq_num=seq_num,
        timeout=timeout,
        debug=debug,
    )

    if resp is None:
        print(f"node {target}: Timeout")
        return False

    print_app_packet(resp)
    print()

    return True

def run_broadcast_command(
    ser,
    group: int,
    seq_num: int,
    app_cmd: int,
    value: int,
    timeout: float,
    debug: bool,
):
    """
    Send one real radio broadcast and wait for responses from all known nodes.
    """
    if debug:
        cmd_name = CMD_ID_TO_NAME.get(app_cmd, f"cmd-{app_cmd}")

        print(
            f"TX BROADCAST: cmd={cmd_name}, "
            f"target={AM_BROADCAST_ADDR}, "
            f"value={value}, "
            f"seq={seq_num}, "
            f"group=0x{group:02x}"
        )

    send_cmd(
        ser=ser,
        group=group,
        seq_num=seq_num,
        target=AM_BROADCAST_ADDR,
        cmd=app_cmd,
        value=value,
        debug=debug,
    )

    responses = collect_broadcast_responses(
        ser=ser,
        seq_num=seq_num,
        timeout=timeout,
        expected_nodes=KNOWN_NODES,
        debug=debug,
    )

    missing_nodes = [
        node_id
        for node_id in KNOWN_NODES
        if node_id not in responses
    ]

    if missing_nodes:
        print(f"Missing responses: {missing_nodes}")
    else:
        print("Received responses from all nodes.")

    print()

    return len(missing_nodes) == 0

# =========================
# Value conversion / Display
# =========================

def led_mask_to_binary(mask: int) -> str:
    return format(
        mask & 0x07,
        "03b",
    )


def convert_temperature_c(raw: int) -> float:
    """
    Sensirion SHT11 temperature conversion.

    TelosB / SHT11 14-bit formula:
      T(C) = -39.60 + 0.01 * raw
    """
    return -39.60 + 0.01 * raw


def convert_voltage_v(raw: int) -> float:
    """
    TelosB VoltageC raw ADC conversion.

    Default assumption:
      V = raw * 3.0 / 4096
    """
    return raw * 3.0 / 4096.0


def print_app_packet(pkt):
    app = pkt["app"]

    if app is None:
        print("RX: non-app packet")
        return

    cmd_name = CMD_ID_TO_NAME.get(
        app["cmd"],
        f"cmd-{app['cmd']}",
    )

    status_name = STATUS_NAME.get(
        app["status"],
        f"status-{app['status']}",
    )

    if app["msg_type"] == MSG_CMD_RESP:
        print(
            f"RX: {cmd_name} response "
            f"from node {app['src']} | "
            f"status={status_name}"
        )
    else:
        print(
            f"RX: {cmd_name} request "
            f"from node {app['src']} | "
            f"status={status_name}"
        )

    if app["status"] != STATUS_OK:
        print(
            f"  seq={app['seq_num']} "
            f"target={app['target']} "
            f"value={app['value']}"
        )

        return

    if app["cmd"] in (
        CMD_GET_LED,
        CMD_SET_LED,
    ):
        v = app["value"] & 0x07

        print(f"  LED value : {v}")
        print(f"  LED bits  : {led_mask_to_binary(v)}")

        print(
            "  LED state : "
            f"red={'ON' if v & 4 else 'OFF'}, "
            f"green={'ON' if v & 2 else 'OFF'}, "
            f"blue={'ON' if v & 1 else 'OFF'}"
        )

    elif app["cmd"] == CMD_GET_VOLTAGE:
        raw = app["value"]
        voltage_v = convert_voltage_v(raw)

        print(f"  Voltage   : {voltage_v:.3f} V")
        print(f"  Raw       : {raw}")

    elif app["cmd"] == CMD_GET_TEMP:
        raw = app["value"]
        temp_c = convert_temperature_c(raw)

        print(f"  Temp      : {temp_c:.2f} °C")
        print(f"  Raw       : {raw}")

    elif app["cmd"] == CMD_GET_CHANNEL:
        print(f"  Channel   : {app['value']}")

    elif app["cmd"] == CMD_GET_TX_POWER:
        print(f"  TX Power  : {app['value']}")

    elif app["cmd"] == CMD_GET_LOCALTIME:
        print(
            f"  LocalTime : "
            f"{app['time_value']} ms"
        )

    elif app["cmd"] == CMD_GET_GLOBALTIME:
        print(
            f"  GlobalTime: "
            f"{app['time_value']} ms"
        )

    elif app["cmd"] == CMD_GET_FTSP_VALID:
        if (
            app["value"] == 1
            and app["status"] == STATUS_OK
        ):
            print("  FTSP      : valid")

            print(
                f"  GlobalTime: "
                f"{app['time_value']} ms"
            )
        else:
            print(
                "  FTSP      : "
                "not valid yet"
            )

            print(
                f"  LocalTime : "
                f"{app['time_value']} ms"
            )

    elif app["cmd"] == CMD_GET_FTSP_ROOT:
        print(
            f"  FTSP Root : "
            f"{app['value']}"
        )

    elif app["cmd"] == CMD_GET_NEXT_ALIVE:
        if app["value"] == 0:
            print("  NextAlive : none")
        else:
            print(
                f"  NextAlive : "
                f"{app['value']}"
            )

    else:
        print(f"  Value     : {app['value']}")


# =========================
# Help
# =========================

def print_help():
    print("""
commands:
  set-led <node> <0-7>
  get-led <node>
  get-voltage <node>
  get-temp <node>
  get-channel <node>
  get-tx-power <node>
  get-localtime <node>
  get-globaltime <node>
  get-ftsp-valid <node>
  get-ftsp-root <node>
  get-next-alive <node>

  get-events
  clear-events

  help
  quit
""")


# =========================
# Interactive shell
# =========================

def main():
    if len(sys.argv) < 2:
        print(
            "usage: "
            "python cmd.py COM3 [baud]"
        )

        sys.exit(1)

    port = sys.argv[1]

    if len(sys.argv) >= 3:
        baud = int(sys.argv[2])
    else:
        baud = 115200

    group = AM_GROUP_DEFAULT
    seq_num = 1
    debug = False
    timeout = 5.0

    print(f"Opening {port} @ {baud}...")

    ser = serial.Serial(
        port=port,
        baudrate=baud,
        timeout=0.05,
    )

    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("TinyOS command shell")
    print("type 'help' for commands")
    print()

    try:
        while True:
            try:
                line = input("tinyos> ").strip()

            except EOFError:
                break

            if not line:
                continue

            try:
                args = shlex.split(line)

            except ValueError as e:
                print(f"parse error: {e}")
                continue

            cmdline = args[0].lower()

            # =========================
            # get-events
            # =========================

            if cmdline == "get-events":
                this_seq = seq_num
                seq_num = (seq_num + 1) & 0xFFFF

                if seq_num == 0:
                    seq_num = 1

                ser.reset_input_buffer()

                if debug:
                    print(
                        f"TX BROADCAST: get-events, "
                        f"target={AM_BROADCAST_ADDR}, "
                        f"seq={this_seq}"
                    )

                # Send one real broadcast request.
                send_cmd(
                    ser=ser,
                    group=group,
                    seq_num=this_seq,
                    target=AM_BROADCAST_ADDR,
                    cmd=CMD_GET_EVENTS,
                    value=0,
                    debug=debug,
                )

                # Collect event packets returned by all SensorNodes.
                results_by_holder = collect_event_responses(
                    ser=ser,
                    seq_num=this_seq,
                    timeout=3.0,
                    expected_nodes=KNOWN_NODES,
                    debug=debug,
                )

                print_events_by_owner(results_by_holder)

                missing_nodes = [
                    node_id
                    for node_id in KNOWN_NODES
                    if not results_by_holder[node_id]["got_any"]
                ]

                if missing_nodes:
                    print(f"Missing responses: {missing_nodes}")
                else:
                    print("Received responses from all nodes.")

                print()
                continue

            # =========================
            # clear-events
            # =========================

            if cmdline == "clear-events":
                this_seq = seq_num
                seq_num = (seq_num + 1) & 0xFFFF

                if seq_num == 0:
                    seq_num = 1

                ser.reset_input_buffer()

                run_broadcast_command(
                    ser=ser,
                    group=group,
                    seq_num=this_seq,
                    app_cmd=CMD_CLEAR_EVENTS,
                    value=0,
                    timeout=1.5,
                    debug=debug,
                )

                continue

            # =========================
            # shell commands
            # =========================

            if cmdline in (
                "quit",
                "exit",
                "q",
            ):
                break

            if cmdline == "help":
                print_help()
                continue
        
            # =========================
            # app commands
            # =========================

            if cmdline not in CMD_NAME_TO_ID:
                print(
                    "unknown command. "
                    "type 'help'"
                )

                continue

            if cmdline == "set-led":
                if len(args) != 3:
                    print(
                        "usage: "
                        "set-led <node> <0-7>"
                    )

                    continue

                target = int(
                    args[1],
                    0,
                )

                value = int(
                    args[2],
                    0,
                )

                if value < 0 or value > 7:
                    print(
                        "LED value must be "
                        "0~7"
                    )

                    continue

            else:
                if len(args) != 2:
                    print(
                        f"usage: "
                        f"{cmdline} <node>"
                    )

                    continue

                target = int(
                    args[1],
                    0,
                )

                value = 0

            app_cmd = CMD_NAME_TO_ID[cmdline]

            # 모든 명령은 입력된 target으로 한 번만 전송한다.
            #
            # target == 65535이면 실제 radio broadcast가 전송된다.
            #
            # broadcast query에서는 여러 SensorNode가 거의 동시에
            # 응답할 수 있다. 

            this_seq = seq_num
            seq_num = (
                seq_num + 1
            ) & 0xFFFF

            if seq_num == 0:
                seq_num = 1

            ser.reset_input_buffer()

            if target == AM_BROADCAST_ADDR:
                ok = run_broadcast_command(
                    ser=ser,
                    group=group,
                    seq_num=this_seq,
                    app_cmd=app_cmd,
                    value=value,
                    timeout=1.5,
                    debug=debug,
                )
            else:
                ok = run_one_command(
                    ser=ser,
                    group=group,
                    seq_num=this_seq,
                    target=target,
                    app_cmd=app_cmd,
                    value=value,
                    timeout=timeout,
                    debug=debug,
                )

            if not ok:
                continue

    finally:
        ser.close()


if __name__ == "__main__":
    main()


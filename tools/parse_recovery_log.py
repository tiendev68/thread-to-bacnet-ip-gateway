#!/usr/bin/env python3
"""
parse_recovery_log.py — offline log parser for section 5.2.4 (stability & recovery).

All the timestamps this needs are already printed by the firmware: ESP-IDF
prefixes every ESP_LOGx line with "I (<ms since boot>) tag: message". Instead
of stopwatching each trial by hand, capture the serial log once and let this
script pair up the marker lines and compute the deltas automatically.

Capture a log (Windows PowerShell example):
    idf.py -p COM7 monitor | Tee-Object -FilePath capture.log
(or on Linux/Mac: idf.py -p /dev/ttyUSB0 monitor | tee capture.log)

Then run one of:
    python tools/parse_recovery_log.py kb1 enddevice_capture.log
    python tools/parse_recovery_log.py kb2 gateway_capture.log
    python tools/parse_recovery_log.py kb3 gateway_capture.log
    python tools/parse_recovery_log.py kb4 gateway_capture.log
    python tools/parse_recovery_log.py --list

Each scenario expects its markers to occur in order, once per trial, with no
interleaving from a different trial in between (matches how these tests are
actually run: one full cycle, then repeat). If a trial's markers are found
out of order (e.g. a retry produced an extra "ETH link down"), the parser
discards the incomplete trial and starts a fresh one at the next occurrence
of the scenario's first marker — this is logged as a warning, not silently
dropped.
"""
import argparse
import re
import statistics
import sys

ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")
TS_RE = re.compile(r"\((\d+)\)")

# Each scenario: ordered markers (label, regex), the set of labels whose
# timestamp is forced to 0 (used for kb4's virtual T0 = reset instant, which
# has no ESP_LOG ms prefix of its own), and the delta columns to report
# (matching the tables in the thesis draft, section 5.2.4).
SCENARIOS = {
    "kb1": dict(
        # Khong dung "end_device started" lam T1: sau moi lan rut/cam nguon,
        # H2 dung USB goc (native USB Serial/JTAG) nen ca thiet bi USB bien
        # mat khoi may — Windows enumerate lai + idf_monitor mo lai cong mat
        # ~4-5s, thuong lau hon ca luc board join xong, nen dong log som nhat
        # (T1) gan nhu luon bi mat truoc khi monitor kip ket noi lai. Timestamp
        # ESP-IDF in ra da tinh tu luc boot (reset ve 0 moi lan cap dien) nen
        # dung truc tiep gia tri tuyet doi cua T2/T3 lam so lieu, khong can T1.
        desc="Thread re-join sau mat dien end-device (do tren log end_device)",
        markers=[
            ("T2", r"Thread attached to gateway network"),
            ("T3", r"POST /s/temp"),
        ],
        virtual_zero=set(),
        deltas=[("T2 (join, s)", "T2", "_ZERO", 1000.0),
                ("T3 (first data, s)", "T3", "_ZERO", 1000.0)],
    ),
    "kb2": dict(
        desc="Failover Ethernet -> Wi-Fi (do tren log gateway)",
        markers=[
            ("T1", r"ETH link down"),
            ("T2", r"no IP after"),
            ("T3", r"Wi-Fi IP:"),
            ("T4", r"BACnet/IP up on UDP"),
        ],
        virtual_zero=set(),
        deltas=[("T2-T1 (ms)", "T2", "T1", 1.0),
                ("T3-T2 (ms)", "T3", "T2", 1.0),
                ("T4-T3 (ms)", "T4", "T3", 1.0),
                ("Tong T4-T1 (ms)", "T4", "T1", 1.0)],
    ),
    "kb3": dict(
        desc="Phuc hoi Wi-Fi -> Ethernet (do tren log gateway)",
        markers=[
            ("T1", r"ETH link up"),
            ("T2", r"ETH IP:"),
            ("T3", r"Active netif"),
            ("T4", r"BACnet/IP up on UDP"),
        ],
        virtual_zero=set(),
        deltas=[("T2-T1 (ms)", "T2", "T1", 1.0),
                ("Tong T4-T1 (ms)", "T4", "T1", 1.0)],
    ),
    "kb4": dict(
        # Thu tu marker khop dung trinh tu boot that: CoAP server up chay
        # ngay sau khi Thread stack init xong (~2s), con BACnet/IP up chi
        # chay sau khi netif co IP (~3.5-5.5s, phu thuoc Ethernet/Wi-Fi len).
        desc="Thoi gian khoi dong gateway (do tren log gateway)",
        markers=[
            ("T0", r"rst:0x"),
            ("T1", r"W5500.*started"),
            ("T2", r"CoAP server up"),
            ("T3", r"BACnet/IP up on UDP"),
        ],
        virtual_zero={"T0"},
        deltas=[("T1-T0 (ms)", "T1", "T0", 1.0),
                ("T2-T0 (ms)", "T2", "T0", 1.0),
                ("T3-T0 (ms)", "T3", "T0", 1.0)],
    ),
}


def extract_ts_ms(line: str):
    m = TS_RE.search(line)
    return float(m.group(1)) if m else None


def find_trials(lines, markers, virtual_zero):
    """Sequential state machine: walk lines in order, expecting markers[i]
    right after markers[i-1]. Returns list of completed trials (dict label->ms)."""
    trials = []
    trial = {"_ZERO": 0.0}
    next_idx = 0
    first_label, first_pattern = markers[0]

    for lineno, raw in enumerate(lines, 1):
        line = ANSI_RE.sub("", raw)
        label, pattern = markers[next_idx]

        if re.search(pattern, line):
            ts = 0.0 if label in virtual_zero else extract_ts_ms(line)
            if ts is None:
                print(f"warning: line {lineno} matched '{pattern}' but has no "
                      f"'(<ms>)' timestamp — skipping match", file=sys.stderr)
                continue
            trial[label] = ts
            next_idx += 1
            if next_idx == len(markers):
                trials.append(trial)
                trial, next_idx = {"_ZERO": 0.0}, 0
        elif next_idx > 0 and re.search(first_pattern, line):
            print(f"warning: line {lineno} — new trial started before previous "
                  f"one finished (missing marker '{markers[next_idx][0]}'), "
                  f"discarding incomplete trial", file=sys.stderr)
            ts = 0.0 if first_label in virtual_zero else extract_ts_ms(line)
            trial = {"_ZERO": 0.0, first_label: ts} if ts is not None else {"_ZERO": 0.0}
            next_idx = 1 if ts is not None else 0

    if trial.keys() - {"_ZERO"}:
        print(f"warning: log ended mid-trial (have {list(trial.keys())}), "
              f"discarding", file=sys.stderr)
    return trials


def print_report(name, cfg, trials):
    print(f"\n=== {name}: {cfg['desc']} ===")
    if not trials:
        print("  no complete trials found — check the marker text matches your log")
        return
    print(f"  {len(trials)} complete trial(s)\n")

    col_values = {label: [] for label, *_ in cfg["deltas"]}
    header = "  # | " + " | ".join(label for label, *_ in cfg["deltas"])
    print(header)
    print("  " + "-" * (len(header) - 2))
    for i, trial in enumerate(trials, 1):
        row = [f"{i:2d}"]
        for label, a, b, divisor in cfg["deltas"]:
            delta = (trial[a] - trial[b]) / divisor
            col_values[label].append(delta)
            row.append(f"{delta:.1f}")
        print("  " + " | ".join(row))

    print()
    for label, *_ in cfg["deltas"]:
        vals = col_values[label]
        mean = statistics.mean(vals)
        mx = max(vals)
        sd = statistics.pstdev(vals) if len(vals) > 1 else 0.0
        print(f"  {label}: mean={mean:.1f}  max={mx:.1f}  std={sd:.1f}  (n={len(vals)})")


def read_log_lines(path):
    with open(path, "rb") as f:
        head = f.read(2)
    # PowerShell's Tee-Object writes UTF-16LE (BOM FF FE) by default on
    # Windows — auto-detect instead of requiring "-Encoding utf8" every time.
    encoding = "utf-16" if head in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig"
    with open(path, "r", encoding=encoding, errors="ignore") as f:
        return f.readlines()


DETACH_RE = re.compile(r"Thread detached")
ATTACH_RE = re.compile(r"Thread attached to gateway network")
SENSOR_TEMP_RE = re.compile(r"sensor s/temp")
SENSOR_MOTION_RE = re.compile(r"sensor s/motion")


def run_stability(enddevice_log, gateway_log, run_minutes):
    """Kich ban 5 (5.2.4) — on dinh dai han. Doc rieng log end_device (dem
    detach/attach) va log gateway (dem goi sensor nhan duoc), khong can
    chung mot dong ho vi 2 board reset doc lap."""
    ed_lines = [ANSI_RE.sub("", l) for l in read_log_lines(enddevice_log)]
    gw_lines = [ANSI_RE.sub("", l) for l in read_log_lines(gateway_log)]

    # --- end_device: cap detach -> attach ke tiep, tinh thoi luong ---
    detach_durations = []
    open_detach_ts = None
    first_ts = last_ts = None
    for lineno, line in enumerate(ed_lines, 1):
        ts = extract_ts_ms(line)
        if ts is not None:
            if first_ts is None:
                first_ts = ts
            last_ts = ts
        if DETACH_RE.search(line):
            if ts is None:
                print(f"warning: line {lineno} matched detach but no timestamp — skipped",
                      file=sys.stderr)
                continue
            if open_detach_ts is not None:
                print(f"warning: line {lineno} — detach seen while already detached "
                      f"(missing attach in between?), keeping earliest", file=sys.stderr)
                continue
            open_detach_ts = ts
        elif ATTACH_RE.search(line):
            if ts is None:
                continue
            if open_detach_ts is not None:
                detach_durations.append(ts - open_detach_ts)
                open_detach_ts = None
            # else: initial attach at boot, not a recovery — ignore

    still_detached = open_detach_ts is not None

    sensor_rx = sum(1 for l in gw_lines if SENSOR_TEMP_RE.search(l))
    motion_rx = sum(1 for l in gw_lines if SENSOR_MOTION_RE.search(l))

    total_ms = run_minutes * 60 * 1000.0
    down_ms = sum(detach_durations)
    uptime_pct = max(0.0, (total_ms - down_ms) / total_ms * 100.0) if total_ms > 0 else 0.0
    expected_pkts = int(run_minutes * 60 / 5)  # chu ky CoAP timer 5s

    print(f"\n=== Kich ban 5: On dinh dai han ({run_minutes} phut) ===")
    print(f"  Thoi gian chay              : {run_minutes} phut")
    print(f"  Tong goi sensor du kien     : {expected_pkts}")
    print(f"  So lan Thread detach        : {len(detach_durations) + (1 if still_detached else 0)}")
    if detach_durations:
        print(f"  Thoi gian detach dai nhat   : {max(detach_durations)/1000.0:.1f} s")
        print(f"  Thoi gian detach trung binh : {statistics.mean(detach_durations)/1000.0:.1f} s")
    else:
        print(f"  Thoi gian detach dai nhat   : 0.0 s (khong detach lan nao)")
    if still_detached:
        print(f"  CANH BAO: log end_device ket thuc luc VAN CON DANG DETACHED "
              f"(tu {last_ts - open_detach_ts:.0f} ms truoc dong cuoi) — chua tinh "
              f"vao 'thoi gian detach dai nhat' vi khong biet luc nao attach lai")
    print(f"  Tong goi sensor nhan tai GW : {sensor_rx} (/s/temp) + {motion_rx} (/s/motion)")
    print(f"  Ti le uptime Thread         : {uptime_pct:.2f}%  "
          f"(gia dinh chay dung {run_minutes} phut, tinh tren log end_device)")
    if expected_pkts and sensor_rx:
        loss_pct = max(0.0, (expected_pkts - sensor_rx) / expected_pkts * 100.0)
        print(f"  Uoc luong that lac goi /s/temp: {loss_pct:.1f}% "
              f"({expected_pkts - sensor_rx}/{expected_pkts} goi)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="?",
                     choices=sorted(SCENARIOS) + ["stability"], help="kb1..kb4 | stability")
    ap.add_argument("logfile", nargs="?", help="captured serial monitor log (text file)")
    ap.add_argument("gateway_logfile", nargs="?",
                     help="(stability only) gateway log — logfile arg above is the end_device log")
    ap.add_argument("--minutes", type=float, default=30.0,
                     help="(stability only) intended run duration in minutes (default 30)")
    ap.add_argument("--list", action="store_true", help="list available scenarios and exit")
    args = ap.parse_args()

    if args.list or not args.scenario or not args.logfile:
        print("Available scenarios:")
        for key, cfg in SCENARIOS.items():
            print(f"  {key}: {cfg['desc']}")
        print("  stability: Kich ban 5 (5.2.4) — on dinh dai han "
              "(can 2 file: enddevice_log gateway_log)")
        if not args.list:
            ap.print_usage()
            sys.exit(1)
        return

    if args.scenario == "stability":
        if not args.gateway_logfile:
            print("stability can 2 file log: parse_recovery_log.py stability "
                  "<enddevice_log> <gateway_log> [--minutes 30]", file=sys.stderr)
            sys.exit(1)
        run_stability(args.logfile, args.gateway_logfile, args.minutes)
        return

    cfg = SCENARIOS[args.scenario]
    lines = read_log_lines(args.logfile)
    trials = find_trials(lines, cfg["markers"], cfg["virtual_zero"])
    print_report(args.scenario, cfg, trials)


if __name__ == "__main__":
    main()
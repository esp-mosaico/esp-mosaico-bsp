#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0
"""Host-driven extreme random power-loss test runner for mosaico_nand_storage using uhubctl."""

import argparse
import csv
import json
import os
import random
import re
import subprocess
import sys
import time
from datetime import datetime
from typing import Any, Dict, List, Optional, Tuple

import serial

BALLAST_SLOTS = 32
ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
DTREE_PATH_RE = re.compile(r"^dtree/(g|r)_\d+(/((a|c)\.bin|leaf(/b\.bin)?))?$")
ALLOWED_DIR_NAMES = (
    {
        "canary_small.bin",
        "canary_large.bin",
        "d0",
        "d1",
        "d1/sub",
        "stage",
        "mut",
        "logs",
        "churn",
        "ballast",
        "dtree",
        "bgw",
        "d1/sub/canary_deep.bin",
        "stage/wal.tmp",
        "logs/wal.log",
    }
    | {f"d0/atom_{i}.bin" for i in range(4)}
    | {f"d1/sub/atom_{i}.bin" for i in range(4, 8)}
    | {f"stage/atom_{i}.tmp" for i in range(8)}
    | {f"ballast/b_{i:02d}.bin" for i in range(BALLAST_SLOTS)}
    | {f"stage/ballast_{i:02d}.tmp" for i in range(BALLAST_SLOTS)}
    | {f"mut/mut_{i}.bin" for i in range(4)}
    | {f"churn/c_{i}.bin" for i in range(4)}
    | {f"bgw/w_{i}.bin" for i in range(4)}
    | {f"bgw/w_{i}.tmp" for i in range(4)}
)
STRATEGIES = (
    "short",
    "medium",
    "mid_atom",
    "mid_ballast",
    "mid_wal",
    "mid_dtree",
    "mid_churn",
    "reclaim",
    "mount_cut",
)


def parse_int(val: str) -> int:
    return int(val, 0)


def is_allowed_dir_entry(path: str) -> bool:
    if path in ALLOWED_DIR_NAMES:
        return True
    return bool(DTREE_PATH_RE.match(path))


def parse_plr_line(line: str) -> Optional[Tuple[str, Dict[str, str]]]:
    idx = line.find("PLR_")
    if idx < 0:
        return None
    parts = line[idx:].strip().split()
    if not parts:
        return None
    tag = parts[0]
    kv: Dict[str, str] = {}
    for tok in parts[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            kv[k] = v
    return tag, kv


class BootDownloadModeError(RuntimeError):
    """Raised when ROM bootloader enters UART download mode on USB power-on."""


class PowerLossRunner:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.rng = random.Random(args.seed)
        self.ser: Optional[serial.Serial] = None
        self.rx_buf = bytearray()
        self.log_dir = args.log_dir
        os.makedirs(self.log_dir, exist_ok=True)
        self.serial_log = open(os.path.join(self.log_dir, "serial.log"), "w", encoding="utf-8", buffering=1)
        self.oracle_path = os.path.join(self.log_dir, "oracle.json")
        self.csv_path = os.path.join(self.log_dir, "cycles.csv")
        self.summary_path = os.path.join(self.log_dir, "summary.json")

        self.oracle: Dict[str, Any] = {
            "baseline_total": None,
            "baseline_bad_blocks": None,
            "canaries": {},
            "atom": {str(i): {"committed": None, "inflight": None} for i in range(8)},
            "ballast": {str(i): {"committed": None, "inflight": None} for i in range(BALLAST_SLOTS)},
            "mut": {str(i): {"committed": None, "inflight": None} for i in range(4)},
            "wal": {"first_seq": 0, "last_seq": 0, "valid_bytes": 0, "chain_crc": 0, "inflight": None},
            "total_begins": 0,
            "total_commits": 0,
            "workload_begins": 0,
            "workload_commits": 0,
            "total_reclaims": 0,
            "total_concurrent_reads": 0,
            "total_meta_ops": 0,
            "total_bg_writes": 0,
            "total_stalls": 0,
            "total_mount_cuts": 0,
            "total_wal_rotations": 0,
            "total_wal_torn": 0,
        }
        if args.skip_init and os.path.exists(self.oracle_path):
            with open(self.oracle_path, "r", encoding="utf-8") as f:
                self.oracle = json.load(f)

        self.cycle_rows: List[Dict[str, Any]] = []
        self.health_rows: List[Dict[str, Any]] = []
        self.boot_download_retries = 0
        self.last_power_on_ts = 0.0
        self.in_init = False

    def log_host(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{ts}] [HOST] {msg}"
        print(line, flush=True)
        self.serial_log.write(line + "\n")

    def save_oracle(self) -> None:
        tmp = self.oracle_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.oracle, f, indent=2, sort_keys=True)
        os.replace(tmp, self.oracle_path)

    def run_uhubctl(self, action: Optional[str] = None) -> str:
        cmd = ["uhubctl", "-l", self.args.hub, "-p", str(self.args.hub_port)]
        if action:
            cmd.extend(["-a", action])
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if res.returncode != 0:
            raise RuntimeError(f"uhubctl failed ({res.returncode}): {res.stdout} {res.stderr}")
        return res.stdout

    def close_serial(self) -> None:
        if self.ser is not None:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.rx_buf.clear()

    def open_serial(self) -> None:
        self.close_serial()
        # Open with default modem lines to avoid DTR/RTS auto-reset edge on CP2102N.
        self.ser = serial.Serial(self.args.port, self.args.baud, timeout=0.05)

    def get_usb_devnum(self) -> Optional[int]:
        devnum_path = f"/sys/bus/usb/devices/{self.args.hub}.{self.args.hub_port}/devnum"
        if not os.path.exists(devnum_path):
            return None
        try:
            with open(devnum_path, "r", encoding="utf-8") as f:
                return int(f.read().strip())
        except OSError:
            return None

    def _consume_power_cut_line(self, line: str) -> Tuple[int, int, int, int, int, int]:
        parsed = parse_plr_line(line)
        if not parsed:
            if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                raise RuntimeError(f"Runtime failure during power-off window: {line}")
            return 0, 0, 0, 0, 0, 0
        tag, kv = parsed
        if tag == "PLR_WORKLOAD_ERROR":
            raise RuntimeError(f"Workload runtime error during power-off window: {line}")
        self.apply_event(tag, kv)
        if tag == "PLR_BEGIN":
            return 1, 0, 0, 0, 0, 0
        if tag == "PLR_COMMIT":
            return 0, 1, 0, 0, 0, 0
        if tag == "PLR_READER_STATS":
            return (
                0,
                0,
                parse_int(kv["reads"]),
                parse_int(kv.get("meta_ops", "0")),
                parse_int(kv.get("bg_writes", "0")),
                parse_int(kv.get("stalls", "0")),
            )
        return 0, 0, 0, 0, 0, 0

    def power_off_and_on(self) -> Tuple[float, int, int, int, int, int, int]:
        off_duration = self.rng.uniform(self.args.off_min, self.args.off_max)
        old_devnum = self.get_usb_devnum()
        extra_begins = 0
        extra_commits = 0
        last_reads = 0
        last_meta = 0
        last_bgw = 0
        last_stalls = 0
        self.log_host(f"Powering OFF hub {self.args.hub} port {self.args.hub_port} (devnum={old_devnum})")

        if self.ser is not None:
            # Keep serial open while uhubctl runs so UART events emitted before VBUS drops are not missed.
            proc = subprocess.Popen(
                ["uhubctl", "-l", self.args.hub, "-p", str(self.args.hub_port), "-a", "off"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            serial_alive = True
            while proc.poll() is None:
                if not serial_alive:
                    time.sleep(0.01)
                    continue
                try:
                    line = self.read_line(0.01)
                except (serial.SerialException, OSError):
                    serial_alive = False
                    continue
                if line is not None:
                    b, c, r, m, w, s = self._consume_power_cut_line(line)
                    extra_begins += b
                    extra_commits += c
                    if r > last_reads:
                        last_reads = r
                    if m > last_meta:
                        last_meta = m
                    if w > last_bgw:
                        last_bgw = w
                    if s > last_stalls:
                        last_stalls = s

            off_out, off_err = proc.communicate(timeout=30)
            if proc.returncode != 0:
                raise RuntimeError(f"uhubctl off failed ({proc.returncode}): {off_out} {off_err}")
            if "0000 off" not in off_out:
                raise RuntimeError(f"Unexpected uhubctl off status: {off_out.strip()}")

            drain_end = time.monotonic() + 0.05
            while serial_alive and time.monotonic() < drain_end:
                try:
                    line = self.read_line(0.01)
                except (serial.SerialException, OSError):
                    break
                if line is None:
                    break
                b, c, r, m, w, s = self._consume_power_cut_line(line)
                extra_begins += b
                extra_commits += c
                if r > last_reads:
                    last_reads = r
                if m > last_meta:
                    last_meta = m
                if w > last_bgw:
                    last_bgw = w
                if s > last_stalls:
                    last_stalls = s
            self.close_serial()
        else:
            off_out = self.run_uhubctl("off")
            if "0000 off" not in off_out:
                raise RuntimeError(f"Unexpected uhubctl off status: {off_out.strip()}")

        time.sleep(off_duration)
        self.log_host(f"Powering ON after {off_duration:.3f}s off")
        self.last_power_on_ts = time.monotonic()
        self.run_uhubctl("on")

        deadline = time.monotonic() + 90.0
        new_devnum: Optional[int] = None
        while time.monotonic() < deadline:
            new_devnum = self.get_usb_devnum()
            if (
                new_devnum is not None
                and new_devnum != old_devnum
                and os.path.exists(self.args.port)
                and os.access(self.args.port, os.R_OK | os.W_OK)
            ):
                break
            time.sleep(0.05)
        else:
            raise RuntimeError(
                f"Fake power-off: USB devnum did not change ({old_devnum} -> {new_devnum}) or {self.args.port} inaccessible"
            )

        self.log_host(f"USB re-enumerated: devnum {old_devnum} -> {new_devnum}")
        time.sleep(0.35)
        self.open_serial()
        return off_duration, extra_begins, extra_commits, last_reads, last_meta, last_bgw, last_stalls

    def read_line(self, timeout_s: float) -> Optional[str]:
        if self.ser is None:
            raise RuntimeError("Serial port is closed")
        deadline = time.monotonic() + timeout_s
        while True:
            nl = self.rx_buf.find(b"\n")
            if nl >= 0:
                raw = bytes(self.rx_buf[:nl])
                del self.rx_buf[: nl + 1]
                text = ANSI_RE.sub("", raw.decode("utf-8", errors="replace")).rstrip("\r\n")
                ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                self.serial_log.write(f"[{ts}] {text}\n")
                return text
            rem = deadline - time.monotonic()
            if rem <= 0:
                return None
            self.ser.timeout = min(0.05, rem)
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if chunk:
                self.rx_buf.extend(chunk)

    def send_cmd(self, text: str) -> None:
        if self.ser is None:
            raise RuntimeError("Serial port is closed")
        self.ser.write((text + "\n").encode("ascii"))
        self.ser.flush()
        self.log_host(f">>> {text}")

    def wait_for_unity_menu(self, timeout_s: float = 15.0) -> None:
        deadline = time.monotonic() + timeout_s
        last_nudge = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_nudge >= 1.5:
                self.ser.write(b"\n")
                self.ser.flush()
                last_nudge = now
            line = self.read_line(0.2)
            if line is None:
                continue
            if "waiting for download" in line or "DOWNLOAD(" in line:
                raise BootDownloadModeError(line)
            if "Press ENTER to see the list of tests" in line or "Enter test for running." in line:
                return
        raise TimeoutError("Timed out waiting for Unity menu")

    def ensure_unity_menu(self, max_retries: int = 3) -> None:
        for attempt in range(max_retries + 1):
            try:
                self.wait_for_unity_menu()
                return
            except BootDownloadModeError as exc:
                if attempt >= max_retries:
                    raise RuntimeError(f"Entered ROM download mode {max_retries + 1} times consecutively: {exc}") from exc
                self.boot_download_retries += 1
                self.log_host(
                    f"ROM download mode glitch detected ({exc}); power-cycling to retry ({attempt + 1}/{max_retries})"
                )
                self.close_serial()
                _ = self.power_off_and_on()

    def apply_event(self, tag: str, kv: Dict[str, str]) -> None:
        if tag == "PLR_CANARY_INIT":
            self.oracle["canaries"][kv["name"]] = {
                "size": parse_int(kv["size"]),
                "crc": parse_int(kv["crc"]),
            }
            self.save_oracle()
        elif tag == "PLR_INIT_OK":
            self.oracle["baseline_total"] = parse_int(kv["total"])
            self.save_oracle()
        elif tag == "PLR_BEGIN":
            op = kv["op"]
            if op in ("ATOM", "BALLAST"):
                bucket = "atom" if op == "ATOM" else "ballast"
                self.oracle[bucket][kv["slot"]]["inflight"] = {
                    "op": op,
                    "gen": parse_int(kv["gen"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                }
            elif op in ("WAL", "WAL_ROT"):
                self.oracle["wal"]["inflight"] = {
                    "op": op,
                    "seq": parse_int(kv["seq"]),
                    "offset": parse_int(kv["offset"]),
                    "len": parse_int(kv["len"]),
                    "crc": parse_int(kv["crc"]),
                }
            else:
                self.oracle["mut"][kv["slot"]]["inflight"] = {
                    "op": op,
                    "gen": parse_int(kv["gen"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                }
            self.oracle["total_begins"] += 1
            if not self.in_init:
                self.oracle["workload_begins"] += 1
            self.save_oracle()
        elif tag == "PLR_COMMIT":
            op = kv["op"]
            if op in ("ATOM", "BALLAST"):
                bucket = "atom" if op == "ATOM" else "ballast"
                slot = kv["slot"]
                self.oracle[bucket][slot]["committed"] = {
                    "gen": parse_int(kv["gen"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                }
                self.oracle[bucket][slot]["inflight"] = None
            elif op == "WAL":
                seq = parse_int(kv["seq"])
                offset = parse_int(kv["offset"])
                length = parse_int(kv["len"])
                crc = parse_int(kv["crc"])
                w = self.oracle["wal"]
                if w["first_seq"] == 0:
                    w["first_seq"] = seq
                w["last_seq"] = seq
                w["valid_bytes"] = offset + length
                w["chain_crc"] = (w["chain_crc"] * 31 + crc) & 0xFFFFFFFF
                w["inflight"] = None
            elif op == "WAL_ROT":
                seq = parse_int(kv["seq"])
                length = parse_int(kv["len"])
                crc = parse_int(kv["crc"])
                w = self.oracle["wal"]
                w["first_seq"] = seq
                w["last_seq"] = seq
                w["valid_bytes"] = length
                w["chain_crc"] = crc
                w["inflight"] = None
                self.oracle["total_wal_rotations"] += 1
            elif op == "MUT":
                slot = kv["slot"]
                self.oracle["mut"][slot]["committed"] = {
                    "present": True,
                    "gen": parse_int(kv["gen"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                }
                self.oracle["mut"][slot]["inflight"] = None
            elif op == "MUT_DEL":
                slot = kv["slot"]
                self.oracle["mut"][slot]["committed"] = {"present": False}
                self.oracle["mut"][slot]["inflight"] = None
            self.oracle["total_commits"] += 1
            if not self.in_init:
                self.oracle["workload_commits"] += 1
            self.save_oracle()
        elif tag == "PLR_PHASE" and kv.get("phase") == "RECLAIM_DONE":
            self.oracle["total_reclaims"] += 1
            self.save_oracle()

    def run_init(self) -> None:
        self.log_host("Running [plr_init] to format and initialize extreme test dataset (16 MiB ballast + files)")
        self.in_init = True
        try:
            self.ensure_unity_menu()
            self.send_cmd("[plr_init]")
            deadline = time.monotonic() + 240.0
            init_ok = False
            while time.monotonic() < deadline:
                line = self.read_line(1.0)
                if line is None:
                    continue
                parsed = parse_plr_line(line)
                if parsed:
                    self.apply_event(*parsed)
                    if parsed[0] == "PLR_INIT_OK":
                        init_ok = True
                if "Tests 0 Failures 0 Ignored" in line:
                    if not init_ok:
                        raise RuntimeError("Unity finished [plr_init] without PLR_INIT_OK")
                    self.log_host(f"Init complete: baseline_total={self.oracle['baseline_total']}")
                    return
                if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                    raise RuntimeError(f"Init test failed: {line}")
            raise TimeoutError("Timed out waiting for [plr_init]")
        finally:
            self.in_init = False

    def collect_verify_snapshot(self, timeout_s: float = 150.0) -> Dict[str, Any]:
        snap: Dict[str, Any] = {
            "boot": None,
            "mount": None,
            "canaries": {},
            "dirs": [],
            "atom": {},
            "ballast": {},
            "mut": {},
            "wal": None,
            "info": None,
            "done": None,
        }
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            line = self.read_line(1.0)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if not parsed:
                if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                    raise RuntimeError(f"Device reported test failure during verify: {line}")
                continue
            tag, kv = parsed
            if tag == "PLR_BOOT":
                snap["boot"] = {k: parse_int(v) for k, v in kv.items()}
            elif tag == "PLR_MOUNT":
                snap["mount"] = {k: parse_int(v) for k, v in kv.items()}
            elif tag == "PLR_VERIFY_FAIL":
                raise RuntimeError(f"Device verify failed: {line}")
            elif tag == "PLR_CANARY":
                snap["canaries"][kv["name"]] = {
                    "ok": parse_int(kv["ok"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                }
            elif tag == "PLR_DIR":
                snap["dirs"].append(kv.get("path") or kv["name"])
            elif tag == "PLR_STATE":
                op = kv["op"]
                slot = kv["slot"]
                st = {
                    "present": parse_int(kv["present"]),
                    "corrupt": parse_int(kv["corrupt"]),
                    "gen": parse_int(kv["gen"]),
                    "size": parse_int(kv["size"]),
                    "crc": parse_int(kv["crc"]),
                    "err": parse_int(kv["err"]),
                }
                if op == "ATOM":
                    snap["atom"][slot] = st
                elif op == "BALLAST":
                    snap["ballast"][slot] = st
                else:
                    snap["mut"][slot] = st
            elif tag == "PLR_WAL_STATE":
                snap["wal"] = {k: parse_int(v) for k, v in kv.items()}
            elif tag == "PLR_INFO":
                snap["info"] = {k: parse_int(v) for k, v in kv.items()}
            elif tag == "PLR_VERIFY_DONE":
                snap["done"] = {k: parse_int(v) for k, v in kv.items()}
                return snap
        raise TimeoutError("Timed out waiting for PLR_VERIFY_DONE")

    def _validate_atomic_slots(
        self, label: str, count: int, snap_map: Dict[str, Any], oracle_map: Dict[str, Any], update_oracle: bool
    ) -> Tuple[int, int]:
        kept_old = 0
        committed_new = 0
        for i in range(count):
            slot = str(i)
            obs = snap_map.get(slot)
            if not obs:
                raise AssertionError(f"Missing {label} slot {slot} in snapshot")
            if obs["corrupt"] != 0:
                raise AssertionError(f"{label} slot {slot} corrupted! obs={obs}")
            if obs["present"] != 1:
                raise AssertionError(f"{label} slot {slot} missing! obs={obs}")

            oentry = oracle_map[slot]
            comm = oentry["committed"]
            inf = oentry["inflight"]
            obs_tuple = (obs["gen"], obs["size"], obs["crc"])
            comm_tuple = (comm["gen"], comm["size"], comm["crc"]) if comm else None

            if inf is None:
                if obs_tuple != comm_tuple:
                    raise AssertionError(
                        f"{label} slot {slot} unexpected change without inflight: obs={obs_tuple} exp={comm_tuple}"
                    )
            else:
                inf_tuple = (inf["gen"], inf["size"], inf["crc"])
                if obs_tuple == inf_tuple:
                    committed_new += 1
                    if update_oracle:
                        oentry["committed"] = {"gen": inf["gen"], "size": inf["size"], "crc": inf["crc"]}
                elif obs_tuple == comm_tuple:
                    kept_old += 1
                else:
                    raise AssertionError(
                        f"{label} slot {slot} torn/unknown state: obs={obs_tuple} old={comm_tuple} new={inf_tuple}"
                    )
                if update_oracle:
                    oentry["inflight"] = None
        return kept_old, committed_new

    def _validate_wal(self, snap: Dict[str, Any], update_oracle: bool) -> Tuple[int, int, int]:
        wal_obs = snap["wal"]
        if not wal_obs or wal_obs["present"] != 1:
            raise AssertionError(f"WAL missing or unreadable: {wal_obs}")

        w = self.oracle["wal"]
        inf = w["inflight"]
        obs_tuple = (wal_obs["first_seq"], wal_obs["last_seq"], wal_obs["valid_bytes"], wal_obs["chain_crc"])
        comm_tuple = (w["first_seq"], w["last_seq"], w["valid_bytes"], w["chain_crc"])

        kept_old = 0
        committed_new = 0
        wal_torn = 0

        if inf is None:
            if wal_obs["torn_tail"] != 0 or wal_obs["file_bytes"] != wal_obs["valid_bytes"]:
                raise AssertionError(f"WAL torn without inflight write: obs={wal_obs} exp={w}")
            if obs_tuple != comm_tuple:
                raise AssertionError(f"WAL mismatch without inflight: obs={obs_tuple} exp={comm_tuple}")
        elif inf["op"] == "WAL":
            exp_new_crc = (w["chain_crc"] * 31 + inf["crc"]) & 0xFFFFFFFF
            exp_new_bytes = inf["offset"] + inf["len"]
            new_tuple = (w["first_seq"], inf["seq"], exp_new_bytes, exp_new_crc)
            if wal_obs["torn_tail"] == 0 and wal_obs["file_bytes"] == wal_obs["valid_bytes"] and obs_tuple == new_tuple:
                committed_new += 1
                if update_oracle:
                    w["last_seq"] = inf["seq"]
                    w["valid_bytes"] = exp_new_bytes
                    w["chain_crc"] = exp_new_crc
            elif obs_tuple == comm_tuple:
                if wal_obs["torn_tail"] == 0 and wal_obs["file_bytes"] == wal_obs["valid_bytes"]:
                    kept_old += 1
                elif wal_obs["torn_tail"] == 1 and wal_obs["file_bytes"] >= wal_obs["valid_bytes"]:
                    wal_torn += 1
                else:
                    raise AssertionError(f"WAL unexpected file_bytes: obs={wal_obs} exp={w}")
            else:
                raise AssertionError(f"WAL prefix/history mismatch during append: obs={wal_obs} old={comm_tuple} new={new_tuple}")
        elif inf["op"] == "WAL_ROT":
            if wal_obs["torn_tail"] != 0 or wal_obs["file_bytes"] != wal_obs["valid_bytes"]:
                raise AssertionError(f"WAL torn during atomic rotation: obs={wal_obs} old={comm_tuple} inf={inf}")
            rot_tuple = (inf["seq"], inf["seq"], inf["len"], inf["crc"])
            if obs_tuple == rot_tuple:
                committed_new += 1
                if update_oracle:
                    w["first_seq"] = inf["seq"]
                    w["last_seq"] = inf["seq"]
                    w["valid_bytes"] = inf["len"]
                    w["chain_crc"] = inf["crc"]
            elif obs_tuple == comm_tuple:
                kept_old += 1
            else:
                raise AssertionError(f"WAL unknown state during rotation: obs={obs_tuple} old={comm_tuple} new={rot_tuple}")
        else:
            raise AssertionError(f"Unknown WAL inflight op: {inf}")

        if update_oracle and inf is not None:
            w["inflight"] = None

        return kept_old, committed_new, wal_torn

    def validate_snapshot(self, snap: Dict[str, Any], update_oracle: bool = True, expect_cold_boot: bool = False) -> Dict[str, Any]:
        boot = snap["boot"]
        if expect_cold_boot:
            max_uptime_ms = int((time.monotonic() - self.last_power_on_ts) * 1000) + 5000 if self.last_power_on_ts > 0 else 20000
            if not boot or boot["reset_reason"] != 1 or boot["uptime_ms"] > max_uptime_ms:
                raise AssertionError(f"Expected cold power-on boot (max_uptime={max_uptime_ms}ms), got: {boot}")

        mnt = snap["mount"]
        if not mnt or mnt["err"] != 0 or mnt["storage_err"] != 0 or mnt["recov"] != 0:
            raise AssertionError(f"Mount check failed: {mnt}")

        done = snap["done"]
        if not done or done["storage_err"] != 0 or done["recov"] != 0:
            raise AssertionError(f"Storage error state after verify: {done}")

        info = snap["info"]
        base_total = self.oracle["baseline_total"]
        if not info or info["err"] != 0 or info["total"] != base_total or info["used"] > info["total"]:
            raise AssertionError(f"Volume info mismatch: {info} expected_total={base_total}")

        for cname, cexp in self.oracle["canaries"].items():
            cobs = snap["canaries"].get(cname)
            if not cobs or cobs["ok"] != 1 or cobs["size"] != cexp["size"] or cobs["crc"] != cexp["crc"]:
                raise AssertionError(f"Canary mismatch {cname}: obs={cobs} exp={cexp}")

        unexpected_dirs = [d for d in snap["dirs"] if not is_allowed_dir_entry(d)]
        if unexpected_dirs:
            raise AssertionError(f"Unexpected directory entries: {unexpected_dirs}")
        tmp_orphans = [d for d in snap["dirs"] if d.startswith("stage/") and d.endswith(".tmp")]
        churn_orphans = [d for d in snap["dirs"] if d.startswith("churn/")]
        dtree_orphans = [d for d in snap["dirs"] if d.startswith("dtree/")]
        bgw_orphans = [d for d in snap["dirs"] if d.startswith("bgw/")]

        kept_old = 0
        committed_new = 0
        mut_corrupt = 0

        a_old, a_new = self._validate_atomic_slots("ATOM", 8, snap["atom"], self.oracle["atom"], update_oracle)
        kept_old += a_old
        committed_new += a_new

        b_old, b_new = self._validate_atomic_slots("BALLAST", BALLAST_SLOTS, snap["ballast"], self.oracle["ballast"], update_oracle)
        kept_old += b_old
        committed_new += b_new

        for i in range(4):
            slot = str(i)
            obs = snap["mut"].get(slot)
            if not obs:
                raise AssertionError(f"Missing MUT slot {slot} in snapshot")
            oentry = self.oracle["mut"][slot]
            comm = oentry["committed"]
            inf = oentry["inflight"]

            if inf is None:
                if obs["corrupt"] != 0:
                    raise AssertionError(f"MUT slot {slot} corrupted without inflight write! obs={obs}")
                if comm and comm.get("present"):
                    if obs["present"] != 1 or (obs["gen"], obs["size"], obs["crc"]) != (comm["gen"], comm["size"], comm["crc"]):
                        raise AssertionError(f"MUT slot {slot} mismatch without inflight: obs={obs} exp={comm}")
                else:
                    if obs["present"] != 0:
                        raise AssertionError(f"MUT slot {slot} unexpectedly present: obs={obs} exp={comm}")
            else:
                if inf["op"] == "MUT_DEL":
                    if obs["corrupt"] != 0:
                        raise AssertionError(f"MUT slot {slot} corrupted during unlink! obs={obs}")
                    if obs["present"] == 0:
                        committed_new += 1
                        if update_oracle:
                            oentry["committed"] = {"present": False}
                    elif comm and comm.get("present") and (obs["gen"], obs["size"], obs["crc"]) == (comm["gen"], comm["size"], comm["crc"]):
                        kept_old += 1
                    else:
                        raise AssertionError(f"MUT slot {slot} invalid state after MUT_DEL: obs={obs} old={comm}")
                else:
                    inf_tuple = (inf["gen"], inf["size"], inf["crc"])
                    comm_tuple = (comm["gen"], comm["size"], comm["crc"]) if comm and comm.get("present") else None
                    if obs["corrupt"] == 1:
                        mut_corrupt += 1
                        if update_oracle:
                            # GO/RECOVER command on device unlinks corrupt non-atomic MUT files.
                            oentry["committed"] = {"present": False}
                    elif obs["present"] == 0:
                        mut_corrupt += 1
                        if update_oracle:
                            oentry["committed"] = {"present": False}
                    elif (obs["gen"], obs["size"], obs["crc"]) == inf_tuple:
                        committed_new += 1
                        if update_oracle:
                            oentry["committed"] = {"present": True, "gen": inf["gen"], "size": inf["size"], "crc": inf["crc"]}
                    elif comm_tuple and (obs["gen"], obs["size"], obs["crc"]) == comm_tuple:
                        kept_old += 1
                    else:
                        raise AssertionError(f"MUT slot {slot} unknown state: obs={obs} old={comm} new={inf}")
                if update_oracle:
                    oentry["inflight"] = None

        wal_old, wal_new, wal_torn = self._validate_wal(snap, update_oracle=update_oracle)
        kept_old += wal_old
        committed_new += wal_new

        if update_oracle:
            self.oracle["total_wal_torn"] += wal_torn
            self.save_oracle()

        return {
            "reset_reason": boot["reset_reason"] if boot else -1,
            "uptime_ms": boot["uptime_ms"] if boot else -1,
            "total": info["total"],
            "used": info["used"],
            "kept_old": kept_old,
            "committed_new": committed_new,
            "mut_corrupt": mut_corrupt,
            "wal_torn": wal_torn,
            "tmp_orphans": len(tmp_orphans),
            "churn_orphans": len(churn_orphans),
            "dtree_orphans": len(dtree_orphans),
            "bgw_orphans": len(bgw_orphans),
        }

    def run_verify_health(self, label: str) -> Dict[str, Any]:
        self.log_host(f"Running [plr_verify] full 16 MiB health check ({label})")
        self.ensure_unity_menu()
        self.send_cmd("[plr_verify]")
        snap = self.collect_verify_snapshot(timeout_s=150.0)
        res = self.validate_snapshot(snap, update_oracle=False)

        reclaim_info = None
        health_info = None
        deadline = time.monotonic() + 300.0
        while time.monotonic() < deadline:
            line = self.read_line(1.0)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if parsed:
                tag, kv = parsed
                if tag == "PLR_RECLAIM_VERIFY_OK":
                    reclaim_info = {k: parse_int(v) for k, v in kv.items()}
                elif tag == "PLR_HEALTH":
                    health_info = {k: parse_int(v) for k, v in kv.items()}
            if "Tests 0 Failures 0 Ignored" in line:
                if not reclaim_info or not health_info:
                    raise RuntimeError("Unity finished [plr_verify] without reclaim/health lines")
                if self.oracle["baseline_bad_blocks"] is None:
                    self.oracle["baseline_bad_blocks"] = health_info["bad_blocks"]
                    self.save_oracle()
                row = {
                    "label": label,
                    "bad_blocks": health_info["bad_blocks"],
                    "uncorrectable_pages": health_info["uncorrectable_pages"],
                    "reclaim_ms": reclaim_info["reclaim_ms"],
                    "total": reclaim_info["total"],
                    "used": reclaim_info["used"],
                    "kept_old": res["kept_old"],
                    "committed_new": res["committed_new"],
                }
                self.health_rows.append(row)
                self.log_host(
                    f"Health ({label}): bad_blocks={row['bad_blocks']} "
                    f"uncorrectable_pages={row['uncorrectable_pages']} "
                    f"reclaim_ms={row['reclaim_ms']} used={row['used']}/{row['total']}"
                )
                return row
            if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                raise RuntimeError(f"Health verify failed: {line}")
        raise TimeoutError("Timed out waiting for [plr_verify]")

    def wait_go_ok(self, timeout_s: float = 30.0) -> Dict[str, int]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            line = self.read_line(0.5)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if parsed:
                tag, kv = parsed
                if tag == "PLR_VERIFY_FAIL":
                    raise RuntimeError(f"Post-verify GO check failed: {line}")
                if tag == "PLR_GO_OK":
                    res = {k: parse_int(v) for k, v in kv.items()}
                    if res["err"] != 0 or res["total"] != self.oracle["baseline_total"] or res["used"] > res["total"]:
                        raise AssertionError(f"Post-verify GO info mismatch: {res}")
                    return res
            if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                raise RuntimeError(f"Device failed after GO: {line}")
        raise TimeoutError("Timed out waiting for PLR_GO_OK")

    def wait_recover_ok(self, timeout_s: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_s
        saw_ok = False
        while time.monotonic() < deadline:
            line = self.read_line(0.5)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if parsed:
                tag, _ = parsed
                if tag == "PLR_VERIFY_FAIL":
                    raise RuntimeError(f"Post-verify RECOVER failed: {line}")
                if tag == "PLR_RECOVER_OK":
                    saw_ok = True
            if "Tests 0 Failures 0 Ignored" in line:
                if not saw_ok:
                    raise RuntimeError("Unity finished RECOVER without PLR_RECOVER_OK")
                return
            if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                raise RuntimeError(f"Device failed after RECOVER: {line}")
        raise TimeoutError("Timed out waiting for PLR_RECOVER_OK")

    def inject_mount_cut(self) -> None:
        self.ensure_unity_menu()
        self.send_cmd("[plr_run]")
        cut_delay = self.rng.uniform(0.06, 0.45)
        end_ts = time.monotonic() + cut_delay
        while time.monotonic() < end_ts:
            rem = max(0.005, end_ts - time.monotonic())
            line = self.read_line(min(0.02, rem))
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if parsed and parsed[0] == "PLR_VERIFY_FAIL":
                raise RuntimeError(f"Verify failure before mount double power-cut: {line}")
            if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                raise RuntimeError(f"Device failure before mount double power-cut: {line}")
        self.log_host(f"Injecting mount/recovery double power-cut after {cut_delay:.3f}s")
        _ = self.power_off_and_on()
        self.oracle["total_mount_cuts"] += 1
        self.save_oracle()

    def execute_workload_and_cut(self, cycle: int, strategy: str, mount_cut: bool = False) -> Dict[str, Any]:
        deadline = time.monotonic() + 15.0
        started = False
        while time.monotonic() < deadline:
            line = self.read_line(0.5)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if parsed and parsed[0] == "PLR_WORKLOAD_START":
                started = True
                break
            if parsed and parsed[0] == "PLR_WORKLOAD_ERROR":
                raise RuntimeError(f"Workload error before start: {line}")
        if not started:
            raise TimeoutError("Timed out waiting for PLR_WORKLOAD_START")

        start_ts = time.monotonic()
        cut_deadline: Optional[float] = None
        target_n = 0
        if strategy == "mid_atom":
            target_n = self.rng.randint(1, 2)
        elif strategy in ("mid_ballast", "mid_wal"):
            target_n = 1
        seen_matches = 0
        fallback_used = False
        trigger_wait_deadline = start_ts + 60.0

        if strategy == "short":
            cut_deadline = start_ts + self.rng.uniform(0.015, 0.250)
        elif strategy == "medium":
            cut_deadline = start_ts + self.rng.uniform(0.250, 2.500)

        cycle_begins = 0
        cycle_commits = 0
        cycle_reads = 0
        cycle_meta = 0
        cycle_bgw = 0
        cycle_stalls = 0

        while True:
            now = time.monotonic()
            if cut_deadline is not None and now >= cut_deadline:
                break
            if cut_deadline is None and now >= trigger_wait_deadline:
                fallback_used = True
                break

            poll_s = 0.02
            if cut_deadline is not None:
                poll_s = min(poll_s, max(0.001, cut_deadline - now))
            line = self.read_line(poll_s)
            if line is None:
                continue
            parsed = parse_plr_line(line)
            if not parsed:
                if "FAIL" in line and ("Tests" in line or "TEST(" in line):
                    raise RuntimeError(f"Runtime failure during workload: {line}")
                continue
            tag, kv = parsed
            if tag == "PLR_WORKLOAD_ERROR":
                raise RuntimeError(f"Workload runtime error: {line}")
            self.apply_event(tag, kv)
            if tag == "PLR_BEGIN":
                cycle_begins += 1
                op = kv.get("op", "")
                if strategy == "mid_atom" and op == "ATOM" and cut_deadline is None:
                    seen_matches += 1
                    if seen_matches >= target_n:
                        cut_deadline = time.monotonic() + self.rng.uniform(0.005, 0.180)
                elif strategy == "mid_ballast" and op == "BALLAST" and cut_deadline is None:
                    seen_matches += 1
                    if seen_matches >= target_n:
                        cut_deadline = time.monotonic() + self.rng.uniform(0.020, 0.900)
                elif strategy == "mid_wal" and op in ("WAL", "WAL_ROT") and cut_deadline is None:
                    seen_matches += 1
                    if seen_matches >= target_n:
                        cut_deadline = time.monotonic() + self.rng.uniform(0.005, 0.120)
            elif tag == "PLR_COMMIT":
                cycle_commits += 1
            elif tag == "PLR_READER_STATS":
                r = parse_int(kv["reads"])
                m = parse_int(kv.get("meta_ops", "0"))
                w = parse_int(kv.get("bg_writes", "0"))
                s = parse_int(kv.get("stalls", "0"))
                if r > cycle_reads:
                    cycle_reads = r
                if m > cycle_meta:
                    cycle_meta = m
                if w > cycle_bgw:
                    cycle_bgw = w
                if s > cycle_stalls:
                    cycle_stalls = s
            elif tag == "PLR_PHASE":
                phase = kv.get("phase", "")
                if strategy == "reclaim" and phase == "RECLAIM_START" and cut_deadline is None:
                    cut_deadline = time.monotonic() + self.rng.uniform(0.050, 8.000)
                elif strategy == "mid_churn" and phase == "CHURN_START" and cut_deadline is None:
                    cut_deadline = time.monotonic() + self.rng.uniform(0.010, 0.400)
                elif strategy == "mid_dtree" and phase == "DTREE_START" and cut_deadline is None:
                    cut_deadline = time.monotonic() + self.rng.uniform(0.005, 0.200)

        run_ms = (time.monotonic() - start_ts) * 1000.0
        off_duration, extra_begins, extra_commits, extra_reads, extra_meta, extra_bgw, extra_stalls = self.power_off_and_on()
        final_reads = max(cycle_reads, extra_reads)
        final_meta = max(cycle_meta, extra_meta)
        final_bgw = max(cycle_bgw, extra_bgw)
        final_stalls = max(cycle_stalls, extra_stalls)
        self.oracle["total_concurrent_reads"] += final_reads
        self.oracle["total_meta_ops"] += final_meta
        self.oracle["total_bg_writes"] += final_bgw
        self.oracle["total_stalls"] += final_stalls
        self.save_oracle()
        return {
            "strategy": strategy,
            "mount_cut": mount_cut,
            "fallback": fallback_used,
            "run_ms": round(run_ms, 1),
            "off_s": round(off_duration, 3),
            "cycle_begins": cycle_begins + extra_begins,
            "cycle_commits": cycle_commits + extra_commits,
            "concurrent_reads": final_reads,
            "meta_ops": final_meta,
            "bg_writes": final_bgw,
            "stalls": final_stalls,
        }

    def build_strategy_schedule(self, cycles: int) -> List[str]:
        weights = [
            ("short", 0.06),
            ("medium", 0.10),
            ("mid_atom", 0.14),
            ("mid_ballast", 0.14),
            ("mid_wal", 0.14),
            ("mid_dtree", 0.12),
            ("mid_churn", 0.08),
            ("reclaim", 0.12),
            ("mount_cut", 0.10),
        ]
        sched: List[str] = []
        for name, frac in weights:
            sched.extend([name] * int(round(cycles * frac)))
        while len(sched) < cycles:
            sched.append("medium")
        sched = sched[:cycles]
        self.rng.shuffle(sched)
        if sched and sched[0] == "mount_cut":
            for i in range(1, len(sched)):
                if sched[i] != "mount_cut":
                    sched[0], sched[i] = sched[i], sched[0]
                    break
            else:
                sched[0] = "mid_atom"
        return sched

    def write_reports(self, status: str, error_msg: str = "") -> None:
        if self.cycle_rows:
            fieldnames = list(self.cycle_rows[0].keys())
            with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(self.cycle_rows)

        summary = {
            "status": status,
            "error": error_msg,
            "cycles_requested": self.args.cycles,
            "cycles_verified": len(self.cycle_rows),
            "seed": self.args.seed,
            "port": self.args.port,
            "hub": f"{self.args.hub}:{self.args.hub_port}",
            "baseline_total": self.oracle["baseline_total"],
            "baseline_bad_blocks": self.oracle["baseline_bad_blocks"],
            "total_begins": self.oracle["total_begins"],
            "total_commits": self.oracle["total_commits"],
            "workload_begins": self.oracle["workload_begins"],
            "workload_commits": self.oracle["workload_commits"],
            "total_reclaims": self.oracle["total_reclaims"],
            "total_concurrent_reads": self.oracle["total_concurrent_reads"],
            "total_meta_ops": self.oracle["total_meta_ops"],
            "total_bg_writes": self.oracle["total_bg_writes"],
            "total_stalls": self.oracle["total_stalls"],
            "total_mount_cuts": self.oracle["total_mount_cuts"],
            "total_wal_rotations": self.oracle["total_wal_rotations"],
            "total_wal_torn": self.oracle["total_wal_torn"],
            "boot_download_retries": self.boot_download_retries,
            "wal_final": {
                "first_seq": self.oracle["wal"]["first_seq"],
                "last_seq": self.oracle["wal"]["last_seq"],
                "valid_bytes": self.oracle["wal"]["valid_bytes"],
                "chain_crc": hex(self.oracle["wal"]["chain_crc"]),
            },
            "health_checks": self.health_rows,
            "log_dir": self.log_dir,
        }
        with open(self.summary_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)

    def run(self) -> int:
        status_text = self.run_uhubctl()
        if "power" not in status_text:
            raise RuntimeError(f"Target USB hub port not powered: {status_text}")

        if not os.path.exists(self.args.port):
            self.log_host("Serial port absent at start; powering hub port ON")
            self.run_uhubctl("on")
            time.sleep(2.0)

        if not self.args.skip_init:
            _ = self.power_off_and_on()
            self.run_init()
            self.run_verify_health("baseline")
        else:
            self.open_serial()

        schedule = self.build_strategy_schedule(self.args.cycles)
        pending_cut_info: Optional[Dict[str, Any]] = None

        for cycle in range(1, self.args.cycles + 1):
            strategy = schedule[cycle - 1]
            did_mount_cut = False
            active_strategy = strategy
            if cycle > 1 and strategy == "mount_cut":
                self.log_host(f"=== Cycle {cycle}/{self.args.cycles} (next_cut=mount_cut) ===")
                self.inject_mount_cut()
                did_mount_cut = True
                active_strategy = self.rng.choice(["mid_atom", "mid_ballast", "mid_wal", "mid_dtree", "reclaim"])
                self.log_host(f"=== Cycle {cycle}/{self.args.cycles} (post_mount_cut={active_strategy}) ===")
            else:
                self.log_host(f"=== Cycle {cycle}/{self.args.cycles} (next_cut={strategy}) ===")

            self.ensure_unity_menu()
            self.send_cmd("[plr_run]")
            snap = self.collect_verify_snapshot(timeout_s=150.0)
            try:
                vstat = self.validate_snapshot(snap, update_oracle=True, expect_cold_boot=(cycle > 1))
            except Exception as exc:
                self.log_host(f"VERIFICATION FAILED before cycle {cycle}: {exc}")
                self.send_cmd("STOP")
                time.sleep(1.0)
                raise

            if cycle > 1 and pending_cut_info is not None:
                prev_cycle = cycle - 1
                need_health = (
                    self.args.health_interval > 0 and (prev_cycle % self.args.health_interval == 0)
                )
                if need_health:
                    self.send_cmd("RECOVER")
                    self.wait_recover_ok(timeout_s=30.0)
                    health = self.run_verify_health(f"cycle_{prev_cycle}")
                    self.ensure_unity_menu()
                    self.send_cmd("[plr_run]")
                    snap2 = self.collect_verify_snapshot(timeout_s=150.0)
                    _ = self.validate_snapshot(snap2, update_oracle=True, expect_cold_boot=False)
                else:
                    health = None

                self.send_cmd("GO")
                go_info = self.wait_go_ok(timeout_s=30.0)

                row = {
                    "cycle": prev_cycle,
                    "strategy": pending_cut_info["strategy"],
                    "mount_cut": pending_cut_info["mount_cut"],
                    "fallback": pending_cut_info["fallback"],
                    "run_ms": pending_cut_info["run_ms"],
                    "off_s": pending_cut_info["off_s"],
                    "begins": pending_cut_info["cycle_begins"],
                    "commits": pending_cut_info["cycle_commits"],
                    "concurrent_reads": pending_cut_info["concurrent_reads"],
                    "meta_ops": pending_cut_info["meta_ops"],
                    "bg_writes": pending_cut_info["bg_writes"],
                    "stalls": pending_cut_info["stalls"],
                    "reset_reason": vstat["reset_reason"],
                    "uptime_ms": vstat["uptime_ms"],
                    "kept_old": vstat["kept_old"],
                    "committed_new": vstat["committed_new"],
                    "mut_corrupt": vstat["mut_corrupt"],
                    "wal_torn": vstat["wal_torn"],
                    "tmp_orphans": vstat["tmp_orphans"],
                    "churn_orphans": vstat["churn_orphans"],
                    "dtree_orphans": vstat["dtree_orphans"],
                    "bgw_orphans": vstat["bgw_orphans"],
                    "reclaim_ms": health["reclaim_ms"] if health else "",
                    "used": health["used"] if health else go_info["used"],
                    "total": health["total"] if health else go_info["total"],
                    "bad_blocks": health["bad_blocks"] if health else "",
                    "uncorrectable_pages": health["uncorrectable_pages"] if health else "",
                }
                self.cycle_rows.append(row)
                self.log_host(
                    f"Cycle {prev_cycle} VERIFIED: rst={row['reset_reason']} up={row['uptime_ms']}ms "
                    f"old={row['kept_old']} new={row['committed_new']} mut_corrupt={row['mut_corrupt']} "
                    f"wal_torn={row['wal_torn']} tmp={row['tmp_orphans']} churn={row['churn_orphans']} "
                    f"dtree={row['dtree_orphans']} bgw={row['bgw_orphans']} reads={row['concurrent_reads']} "
                    f"meta={row['meta_ops']} bg_w={row['bg_writes']} stalls={row['stalls']} "
                    f"used={row['used']}/{row['total']}"
                )
            else:
                self.send_cmd("GO")
                _ = self.wait_go_ok(timeout_s=30.0)

            pending_cut_info = self.execute_workload_and_cut(cycle, active_strategy, mount_cut=did_mount_cut)

        self.log_host(f"=== Verifying final cycle {self.args.cycles}/{self.args.cycles} ===")
        self.ensure_unity_menu()
        self.send_cmd("[plr_run]")
        snap = self.collect_verify_snapshot(timeout_s=150.0)
        try:
            vstat = self.validate_snapshot(snap, update_oracle=True, expect_cold_boot=True)
        except Exception as exc:
            self.log_host(f"FINAL VERIFICATION FAILED: {exc}")
            self.send_cmd("STOP")
            time.sleep(1.0)
            raise

        self.send_cmd("RECOVER")
        self.wait_recover_ok(timeout_s=30.0)

        health = self.run_verify_health(f"final_{self.args.cycles}")
        if pending_cut_info is not None:
            row = {
                "cycle": self.args.cycles,
                "strategy": pending_cut_info["strategy"],
                "mount_cut": pending_cut_info["mount_cut"],
                "fallback": pending_cut_info["fallback"],
                "run_ms": pending_cut_info["run_ms"],
                "off_s": pending_cut_info["off_s"],
                "begins": pending_cut_info["cycle_begins"],
                "commits": pending_cut_info["cycle_commits"],
                "concurrent_reads": pending_cut_info["concurrent_reads"],
                "meta_ops": pending_cut_info["meta_ops"],
                "bg_writes": pending_cut_info["bg_writes"],
                "stalls": pending_cut_info["stalls"],
                "reset_reason": vstat["reset_reason"],
                "uptime_ms": vstat["uptime_ms"],
                "kept_old": vstat["kept_old"],
                "committed_new": vstat["committed_new"],
                "mut_corrupt": vstat["mut_corrupt"],
                "wal_torn": vstat["wal_torn"],
                "tmp_orphans": vstat["tmp_orphans"],
                "churn_orphans": vstat["churn_orphans"],
                "dtree_orphans": vstat["dtree_orphans"],
                "bgw_orphans": vstat["bgw_orphans"],
                "reclaim_ms": health["reclaim_ms"],
                "used": health["used"],
                "total": health["total"],
                "bad_blocks": health["bad_blocks"],
                "uncorrectable_pages": health["uncorrectable_pages"],
            }
            self.cycle_rows.append(row)
            self.log_host(
                f"Cycle {self.args.cycles} VERIFIED: rst={row['reset_reason']} up={row['uptime_ms']}ms "
                f"old={row['kept_old']} new={row['committed_new']} mut_corrupt={row['mut_corrupt']} "
                f"wal_torn={row['wal_torn']} tmp={row['tmp_orphans']} churn={row['churn_orphans']} "
                f"dtree={row['dtree_orphans']} bgw={row['bgw_orphans']} reads={row['concurrent_reads']} "
                f"meta={row['meta_ops']} bg_w={row['bg_writes']} stalls={row['stalls']} "
                f"reclaim={row['reclaim_ms']}ms used={row['used']}/{row['total']}"
            )

        self.write_reports("PASS")
        self.log_host(f"ALL {self.args.cycles} CYCLES PASSED. Summary: {self.summary_path}")
        return 0

    def cleanup(self) -> None:
        self.close_serial()
        try:
            self.run_uhubctl("on")
        except Exception as exc:
            self.log_host(f"Warning: failed to restore hub power on cleanup: {exc}")
        self.serial_log.close()


def main() -> int:
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    parser = argparse.ArgumentParser(description="Extreme random power-loss test runner for mosaico_nand_storage")
    parser.add_argument("--port", required=True, help="Serial port path (e.g. /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--hub", required=True, help="uhubctl hub location (e.g. 1-8.3)")
    parser.add_argument("--hub-port", type=int, required=True, help="uhubctl port number (e.g. 3)")
    parser.add_argument("--cycles", type=int, default=50, help="Number of power-loss cycles")
    parser.add_argument("--seed", type=int, default=20261211, help="PRNG seed")
    parser.add_argument("--off-min", type=float, default=0.6, help="Minimum power-off seconds")
    parser.add_argument("--off-max", type=float, default=3.0, help="Maximum power-off seconds")
    parser.add_argument("--health-interval", type=int, default=10, help="Cycles between raw NAND health scans")
    parser.add_argument("--log-dir", default=f"/tmp/mosaico_nand_plr_{ts}", help="Output directory")
    parser.add_argument("--skip-init", action="store_true", help="Reuse existing oracle.json without formatting")
    args = parser.parse_args()

    runner = PowerLossRunner(args)
    try:
        return runner.run()
    except KeyboardInterrupt:
        runner.log_host("Interrupted by user")
        runner.write_reports("INTERRUPTED", "KeyboardInterrupt")
        return 130
    except Exception as exc:
        runner.log_host(f"ERROR: {exc}")
        runner.write_reports("FAIL", str(exc))
        return 1
    finally:
        runner.cleanup()


if __name__ == "__main__":
    sys.exit(main())

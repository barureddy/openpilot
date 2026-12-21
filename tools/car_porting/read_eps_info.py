#!/usr/local/venv/bin/python3
"""
Read-only EPS (0x30) UDS identification reader for 2014-2018 Jeep Cherokee KL (CUSW).

Safety guarantees:
  - Targets EPS ONLY (physical address 0x30 -> req 0x18DA30F1 / resp 0x18DAF130 on bus 0).
  - Default session ONLY; sends pure UDS 0x22 (ReadDataByIdentifier) requests by default.
  - Optional --read-dtcs adds read-only UDS 0x19 02 FF (ReadDTCInformation, status mask 0xFF).
  - Zero state-changing services anywhere in this script.
  - Passive 1.5 s baseline safety gate before ANY frame is transmitted: requires active CAN-C
    (0x1EC >= 10 Hz and 0x4EE present), Park (PRNDL == 1), and stationary (speed < 0.2 m/s).
  - Clean finally teardown: waits 150 ms for TX drain, resets Panda to noOutput, closes Panda,
    and resumes openpilot pandad.

Usage on comma device:
  /data/openpilot/tools/car_porting/read_eps_info.py
  /data/openpilot/tools/car_porting/read_eps_info.py --read-dtcs
  /data/openpilot/tools/car_porting/read_eps_info.py --log /data/openpilot/eps_info_results.json
"""

from __future__ import annotations

import os
import sys

VENV_PY = "/usr/local/venv/bin/python3"
if os.path.exists(VENV_PY) and sys.executable != VENV_PY and not os.environ.get("_EPS_INFO_REEXEC"):
  os.environ["_EPS_INFO_REEXEC"] = "1"
  os.execv(VENV_PY, [VENV_PY, *sys.argv])

import argparse
import json
import subprocess
import time
from collections import Counter
from datetime import datetime, timezone

if "/data/openpilot" not in sys.path:
  sys.path.insert(0, "/data/openpilot")

from opendbc.car.structs import CarParams
from panda import Panda

# Hard-coded EPS target on Jeep Cherokee KL (CUSW)
EPS_ECU_ADDR = 0x30
EPS_REQ_ID = 0x18DA00F1 | (EPS_ECU_ADDR << 8)   # 0x18DA30F1
EPS_RESP_ID = 0x18DAF100 | EPS_ECU_ADDR          # 0x18DAF130
EPS_BUS = 0

# Safety gate thresholds
BASELINE_DURATION_S = 1.5
MIN_0X1EC_HZ = 10.0
MAX_SPEED_MS = 0.2
DID_PACE_S = 0.06
TX_DRAIN_WAIT_S = 0.15

PRNDL_PARK = 1
PRNDL_NAMES = {
  0: "UNKNOWN (0)",
  1: "PARK (P)",
  2: "REVERSE (R)",
  3: "NEUTRAL (N)",
  4: "DRIVE (D)",
  5: "SPORT (S)",
}

# Standard ISO 14229 + FCA/Mopar read-only identification DIDs
IDENTIFICATION_DIDS: list[tuple[int, str]] = [
  (0xF132, "FCA/Mopar Software Part Number (used by openpilot)"),
  (0xF110, "FCA/Mopar Supplier Diagnostic Info (F110)"),
  (0xF111, "FCA/Mopar Supplier Diagnostic Info (F111)"),
  (0xF112, "FCA/Mopar Supplier Diagnostic Info (F112)"),
  (0xF113, "FCA/Mopar Supplier Diagnostic Info (F113)"),
  (0xF180, "Boot Software Identification"),
  (0xF181, "Application Software Identification"),
  (0xF182, "Application Data Identification"),
  (0xF183, "Boot Software Fingerprint"),
  (0xF184, "Application Software Fingerprint"),
  (0xF185, "Application Data Fingerprint"),
  (0xF186, "Active Diagnostic Session"),
  (0xF187, "Vehicle Manufacturer Spare Part Number"),
  (0xF188, "Vehicle Manufacturer ECU Software Number"),
  (0xF189, "Vehicle Manufacturer ECU Software Version"),
  (0xF18A, "System Supplier Identifier"),
  (0xF18B, "ECU Manufacturing Date"),
  (0xF18C, "ECU Serial Number"),
  (0xF190, "VIN"),
  (0xF191, "Vehicle Manufacturer ECU Hardware Number"),
  (0xF192, "System Supplier ECU Hardware Number"),
  (0xF193, "System Supplier ECU Hardware Version"),
  (0xF194, "System Supplier ECU Software Number"),
  (0xF195, "System Supplier ECU Software Version"),
  (0xF197, "System Name / Engine Type"),
  (0xF199, "Programming Date"),
  (0xF1A0, "FCA/Mopar Extended ID (F1A0)"),
  (0xF1A1, "FCA/Mopar Extended ID (F1A1)"),
  (0xF1A2, "FCA/Mopar Extended ID (F1A2)"),
  (0xF1A3, "FCA/Mopar Extended ID (F1A3)"),
  (0xF1A4, "FCA/Mopar Extended ID (F1A4)"),
  (0xF1A5, "FCA/Mopar Extended ID (F1A5)"),
]

UDS_NRC_NAMES = {
  0x11: "serviceNotSupported",
  0x12: "subFunctionNotSupported",
  0x13: "incorrectMessageLengthOrInvalidFormat",
  0x22: "conditionsNotCorrect",
  0x31: "requestOutOfRange",
  0x33: "securityAccessDenied",
  0x78: "responsePending",
  0x7E: "subFunctionNotSupportedInActiveSession",
  0x7F: "serviceNotSupportedInActiveSession",
}

DTC_TYPE_PREFIX = ("P", "C", "B", "U")


class VehicleStateMonitor:
  def __init__(self) -> None:
    self.prndl: int | None = None
    self.speed_ms: float | None = None
    self.counts: Counter[int] = Counter()
    self.bus0_total: int = 0
    self.last_hb_ts: float = 0.0

  def reset_counts(self) -> None:
    self.counts.clear()
    self.bus0_total = 0

  def process(self, frames: list[tuple[int, bytes, int]]) -> None:
    for addr, data, bus in frames:
      if bus != EPS_BUS:
        continue
      self.bus0_total += 1
      self.counts[addr] += 1
      dat = bytes(data)
      if addr == 0x4EE and len(dat) >= 2:
        self.prndl = dat[1] & 0x0F
      elif addr == 0x1E4 and len(dat) >= 6:
        raw = ((dat[4] & 0x0F) << 8) | dat[5]
        self.speed_ms = raw * 0.0174
      elif addr == 0x4F4 and len(dat) >= 2:
        raw = (dat[0] << 8) | dat[1]
        self.speed_ms = raw * 0.0174


def maybe_send_heartbeat(panda: Panda, mon: VehicleStateMonitor) -> None:
  now = time.monotonic()
  if now - mon.last_hb_ts >= 0.25:
    panda.send_heartbeat(True)
    mon.last_hb_ts = now


def drain_and_update(panda: Panda, mon: VehicleStateMonitor) -> list[tuple[int, bytes, int]]:
  maybe_send_heartbeat(panda, mon)
  frames = panda.can_recv()
  mon.process(frames)
  return frames


def to_ascii_preview(data: bytes) -> str:
  return "".join(chr(b) if 32 <= b < 127 else "." for b in data)


def decode_sae_dtc(b_hi: int, b_lo: int, ftb: int) -> str:
  prefix = DTC_TYPE_PREFIX[(b_hi >> 6) & 0x03]
  digit1 = (b_hi >> 4) & 0x03
  digit2 = b_hi & 0x0F
  return f"{prefix}{digit1}{digit2:X}{b_lo:02X}-{ftb:02X}"


def decode_dtc_status(status: int) -> list[str]:
  flags = [
    (0x01, "testFailed"),
    (0x02, "testFailedThisOpCycle"),
    (0x04, "pending"),
    (0x08, "confirmed"),
    (0x10, "notCompletedSinceClear"),
    (0x20, "failedSinceClear"),
    (0x40, "notCompletedThisOpCycle"),
    (0x80, "warningIndicator"),
  ]
  return [name for mask, name in flags if status & mask]


def pause_openpilot_pandad() -> None:
  print("[setup] Pausing openpilot pandad so this script can talk to Panda cleanly...")
  subprocess.run(["pkill", "-STOP", "-f", "openpilot.selfdrive.pandad.pandad"], check=False)
  subprocess.run(["pkill", "-INT", "-x", "pandad"], check=False)
  deadline = time.monotonic() + 2.0
  while time.monotonic() < deadline:
    res = subprocess.run(["pgrep", "-x", "pandad"], stdout=subprocess.DEVNULL, check=False)
    if res.returncode != 0:
      break
    time.sleep(0.1)
  time.sleep(0.2)


def resume_openpilot_pandad() -> None:
  print("[cleanup] Resuming openpilot pandad...")
  subprocess.run(["pkill", "-CONT", "-f", "openpilot.selfdrive.pandad.pandad"], check=False)


def run_baseline_check(panda: Panda, mon: VehicleStateMonitor, duration_s: float = BASELINE_DURATION_S) -> dict:
  """Passive read-only safety check before transmitting any diagnostic frame."""
  mon.reset_counts()
  # Flush any stale RX buffered before baseline window
  panda.can_recv()
  t_start = time.monotonic()
  while time.monotonic() - t_start < duration_s:
    drain_and_update(panda, mon)
    time.sleep(0.01)
  elapsed = max(time.monotonic() - t_start, 1e-3)

  hz_0x1ec = mon.counts[0x1EC] / elapsed
  hz_0x4ee = mon.counts[0x4EE] / elapsed
  bus0_hz = mon.bus0_total / elapsed
  speed = mon.speed_ms
  prndl = mon.prndl

  reasons: list[str] = []
  if hz_0x1ec < MIN_0X1EC_HZ:
    reasons.append(f"0x1EC EPS_STATUS rate {hz_0x1ec:.1f} Hz < {MIN_0X1EC_HZ:.1f} Hz (ignition may be OFF)")
  if mon.counts[0x4EE] == 0:
    reasons.append("0x4EE GEAR frame not seen")
  elif prndl != PRNDL_PARK:
    reasons.append(f"shifter is {PRNDL_NAMES.get(prndl, f'UNKNOWN ({prndl})')}, not PARK (P)")
  if speed is None:
    reasons.append("vehicle speed frame (0x1E4/0x4F4) not seen")
  elif speed >= MAX_SPEED_MS:
    reasons.append(f"vehicle speed {speed:.2f} m/s >= {MAX_SPEED_MS:.2f} m/s")

  info = {
    "elapsed_s": round(elapsed, 2),
    "bus0_hz": round(bus0_hz, 1),
    "hz_0x1ec": round(hz_0x1ec, 1),
    "hz_0x4ee": round(hz_0x4ee, 1),
    "prndl": prndl,
    "prndl_name": PRNDL_NAMES.get(prndl, f"UNKNOWN ({prndl})") if prndl is not None else "NONE",
    "speed_ms": round(speed, 3) if speed is not None else None,
    "safe_to_query": len(reasons) == 0,
    "blocked_reasons": reasons,
  }

  print(
    f"[baseline] {info['elapsed_s']:.2f}s | bus0={info['bus0_hz']:.1f} Hz | "
    f"0x1EC={info['hz_0x1ec']:.1f} Hz | 0x4EE={info['hz_0x4ee']:.1f} Hz | "
    f"gear={info['prndl_name']} | speed={info['speed_ms']} m/s"
  )
  return info


def _uds_request_eps(
  panda: Panda,
  mon: VehicleStateMonitor,
  req_payload: bytes,
  expected_sid: int,
  expected_prefix: bytes,
  base_timeout_s: float = 0.25,
  max_timeout_s: float = 1.50,
) -> dict:
  """
  Send a single read-only ISO-TP UDS request to EPS (0x18DA30F1) and reassemble
  Single-Frame or First/Consecutive-Frame responses, properly waiting through NRC 0x78.
  """
  if not req_payload or req_payload[0] not in (0x22, 0x19):
    raise ValueError(f"Refusing non-read-only UDS service: {req_payload[:1].hex()}")
  if len(req_payload) > 7:
    raise ValueError("Single-frame UDS request exceeds 7 bytes")

  drain_and_update(panda, mon)
  sf = bytes([len(req_payload)]) + req_payload + bytes(7 - len(req_payload))
  pos_sid = expected_sid + 0x40

  t_start = time.monotonic()
  panda.can_send(EPS_REQ_ID, sf, EPS_BUS)

  deadline = t_start + base_timeout_s
  pending_78 = False
  fc_sent = False
  buf: bytearray | None = None
  total_len: int | None = None
  expected_sn = 1

  def handle_complete(payload: bytes) -> dict | None:
    nonlocal pending_78, fc_sent, buf, total_len, expected_sn, deadline
    if len(payload) >= 3 and payload[0] == 0x7F and payload[1] == expected_sid:
      nrc = payload[2]
      if nrc == 0x78:
        pending_78 = True
        fc_sent = False
        buf = None
        total_len = None
        expected_sn = 1
        deadline = min(t_start + max_timeout_s, max(deadline, time.monotonic() + 0.50))
        return None
      return {
        "ok": False,
        "nrc": nrc,
        "nrc_name": UDS_NRC_NAMES.get(nrc, f"0x{nrc:02X}"),
        "pending_78": pending_78,
        "timeout": False,
        "latency_ms": round((time.monotonic() - t_start) * 1000.0, 2),
        "data": b"",
      }
    if len(payload) >= 1 + len(expected_prefix) and payload[0] == pos_sid and payload[1 : 1 + len(expected_prefix)] == expected_prefix:
      return {
        "ok": True,
        "nrc": None,
        "nrc_name": None,
        "pending_78": pending_78,
        "timeout": False,
        "latency_ms": round((time.monotonic() - t_start) * 1000.0, 2),
        "data": bytes(payload[1 + len(expected_prefix) :]),
      }
    return None

  while time.monotonic() < deadline:
    frames = drain_and_update(panda, mon)
    matched_any = False

    for addr, data, rx_bus in frames:
      if rx_bus != EPS_BUS or addr != EPS_RESP_ID:
        continue
      dat = bytes(data)
      if not dat:
        continue
      matched_any = True
      pci = dat[0] & 0xF0

      if pci == 0x00:
        ln = min(dat[0] & 0x0F, len(dat) - 1)
        res = handle_complete(dat[1 : 1 + ln])
        if res is not None:
          return res

      elif pci == 0x10 and len(dat) >= 6:
        ff_len = ((dat[0] & 0x0F) << 8) | dat[1]
        ff_payload = dat[2:8]
        is_our_pos = (
          len(ff_payload) >= 1 + len(expected_prefix)
          and ff_payload[0] == pos_sid
          and ff_payload[1 : 1 + len(expected_prefix)] == expected_prefix
        )
        is_our_nrc = len(ff_payload) >= 2 and ff_payload[0] == 0x7F and ff_payload[1] == expected_sid
        if not (is_our_pos or is_our_nrc):
          continue

        buf = bytearray(ff_payload)
        total_len = ff_len
        expected_sn = 1
        fc_sent = True
        panda.can_send(EPS_REQ_ID, b"\x30\x00\x00\x00\x00\x00\x00\x00", EPS_BUS)
        deadline = min(t_start + max_timeout_s, max(deadline, time.monotonic() + 0.25))

      elif pci == 0x20 and fc_sent and buf is not None and total_len is not None:
        if (dat[0] & 0x0F) != expected_sn:
          continue
        buf.extend(dat[1:8])
        expected_sn = (expected_sn + 1) & 0x0F
        deadline = min(t_start + max_timeout_s, max(deadline, time.monotonic() + 0.15))

        if len(buf) >= total_len:
          res = handle_complete(bytes(buf[:total_len]))
          if res is not None:
            return res

    if not matched_any:
      time.sleep(0.001)

  return {
    "ok": False,
    "nrc": None,
    "nrc_name": None,
    "pending_78": pending_78,
    "timeout": True,
    "latency_ms": round((time.monotonic() - t_start) * 1000.0, 2),
    "data": b"",
  }


def read_eps_did(
  panda: Panda,
  mon: VehicleStateMonitor,
  did: int,
  base_timeout_s: float = 0.25,
  max_timeout_s: float = 1.50,
) -> dict:
  did_bytes = bytes([(did >> 8) & 0xFF, did & 0xFF])
  return _uds_request_eps(
    panda,
    mon,
    req_payload=b"\x22" + did_bytes,
    expected_sid=0x22,
    expected_prefix=did_bytes,
    base_timeout_s=base_timeout_s,
    max_timeout_s=max_timeout_s,
  )


def read_eps_dtcs(
  panda: Panda,
  mon: VehicleStateMonitor,
  status_mask: int = 0xFF,
  base_timeout_s: float = 0.30,
  max_timeout_s: float = 1.50,
) -> dict:
  """Read-only UDS 0x19 02 (reportDTCByStatusMask)."""
  res = _uds_request_eps(
    panda,
    mon,
    req_payload=bytes([0x19, 0x02, status_mask & 0xFF]),
    expected_sid=0x19,
    expected_prefix=b"\x02",
    base_timeout_s=base_timeout_s,
    max_timeout_s=max_timeout_s,
  )
  dtcs: list[dict] = []
  avail_mask: int | None = None
  if res["ok"] and len(res["data"]) >= 1:
    avail_mask = res["data"][0]
    raw_entries = res["data"][1:]
    for i in range(0, len(raw_entries) - 3, 4):
      b_hi, b_lo, ftb, status = raw_entries[i : i + 4]
      dtcs.append({
        "code": decode_sae_dtc(b_hi, b_lo, ftb),
        "raw_hex": bytes([b_hi, b_lo, ftb]).hex(),
        "status": f"0x{status:02X}",
        "flags": decode_dtc_status(status),
      })
  return {
    "ok": res["ok"],
    "nrc": res["nrc"],
    "nrc_name": res["nrc_name"],
    "timeout": res["timeout"],
    "pending_78": res["pending_78"],
    "latency_ms": res["latency_ms"],
    "availability_mask": f"0x{avail_mask:02X}" if avail_mask is not None else None,
    "dtcs": dtcs,
  }


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="Read-only EPS (0x30) UDS identification reader for Jeep Cherokee KL")
  parser.add_argument("--read-dtcs", action="store_true", help="Also run read-only UDS 0x19 02 FF to list stored EPS DTCs")
  parser.add_argument("--log", default="/data/openpilot/eps_info_results.json", help="Output JSON log path")
  args = parser.parse_args(argv)

  summary: dict = {
    "timestamp": datetime.now(timezone.utc).isoformat(),
    "target_ecu": f"0x{EPS_ECU_ADDR:02X} (EPS)",
    "req_id": f"0x{EPS_REQ_ID:08X}",
    "resp_id": f"0x{EPS_RESP_ID:08X}",
    "bus": EPS_BUS,
    "read_dtcs_requested": args.read_dtcs,
    "baseline": None,
    "dids": {},
    "dtcs": None,
  }

  panda: Panda | None = None
  pause_openpilot_pandad()
  try:
    panda = Panda()
    mon = VehicleStateMonitor()
    panda.set_safety_mode(CarParams.SafetyModel.allOutput, 1)
    panda.send_heartbeat(True)
    print(f"[setup] Connected to Panda {panda.get_usb_serial()} (fw {panda.get_version()})")

    baseline = run_baseline_check(panda, mon)
    summary["baseline"] = baseline
    if not baseline["safe_to_query"]:
      print("\n[STOP] Baseline safety gate failed — NO CAN frames transmitted:")
      for reason in baseline["blocked_reasons"]:
        print(f"       - {reason}")
      print("       Put Jeep in PARK (P) with ignition in RUN and stationary, then re-run.")
      return 1

    print(f"\n[query] Reading {len(IDENTIFICATION_DIDS)} identification DIDs from EPS (0x{EPS_ECU_ADDR:02X}) via UDS 0x22...")
    print(f"{'DID':<8} {'STATUS':<14} {'HEX':<32} {'ASCII':<24} LABEL")
    print("-" * 112)

    for did, label in IDENTIFICATION_DIDS:
      res = read_eps_did(panda, mon, did)
      did_key = f"0x{did:04X}"
      if res["ok"]:
        hex_str = res["data"].hex()
        ascii_str = to_ascii_preview(res["data"])
        status_str = "OK"
      elif res["timeout"]:
        hex_str = ""
        ascii_str = ""
        status_str = "TIMEOUT"
      else:
        hex_str = ""
        ascii_str = ""
        status_str = f"NRC {res['nrc_name']}"

      summary["dids"][did_key] = {
        "label": label,
        "ok": res["ok"],
        "status": status_str,
        "nrc": f"0x{res['nrc']:02X}" if res["nrc"] is not None else None,
        "pending_78": res["pending_78"],
        "timeout": res["timeout"],
        "latency_ms": res["latency_ms"],
        "hex": hex_str,
        "ascii": ascii_str,
      }
      print(f"{did_key:<8} {status_str:<14} {hex_str[:30]:<32} {ascii_str[:22]:<24} {label}")
      time.sleep(DID_PACE_S)

    if args.read_dtcs:
      print(f"\n[query] Reading EPS DTCs (0x{EPS_ECU_ADDR:02X}) via read-only UDS 0x19 02 FF...")
      dtc_res = read_eps_dtcs(panda, mon, status_mask=0xFF)
      summary["dtcs"] = dtc_res
      if dtc_res["ok"]:
        if not dtc_res["dtcs"]:
          print(f"[dtcs] None stored (availability mask {dtc_res['availability_mask']}).")
        else:
          print(f"[dtcs] Found {len(dtc_res['dtcs'])} DTC(s) (availability mask {dtc_res['availability_mask']}):")
          for d in dtc_res["dtcs"]:
            flags = ", ".join(d["flags"]) if d["flags"] else "none"
            print(f"       - {d['code']} (status={d['status']}: {flags})")
      elif dtc_res["timeout"]:
        print("[dtcs] TIMEOUT reading DTCs.")
      else:
        print(f"[dtcs] NRC {dtc_res['nrc_name']}")

    return 0

  except KeyboardInterrupt:
    print("\n[interrupted] Stopping cleanly...")
    return 130
  finally:
    try:
      with open(args.log, "w") as f:
        json.dump(summary, f, indent=2)
      print(f"\n[log] Saved results to {args.log}")
    except Exception as e:
      print(f"[warn] Could not write log {args.log}: {e}")

    if panda is not None:
      try:
        # Allow any queued final frame to finish transmitting before resetting Panda CAN
        time.sleep(TX_DRAIN_WAIT_S)
        panda.set_safety_mode(CarParams.SafetyModel.noOutput, 0)
        panda.close()
      except Exception as e:
        print(f"[warn] Error resetting Panda safety mode: {e}")
    resume_openpilot_pandad()


if __name__ == "__main__":
  sys.exit(main())

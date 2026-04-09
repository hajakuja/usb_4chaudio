#!/usr/bin/env python3
"""
Probe and record from the Gargoyle/MicNode USB mic using python-sounddevice.

Usage:
  uv run host_audio_probe.py
  uv run host_audio_probe.py --seconds 3 --channels 4
"""

from __future__ import annotations

import argparse
import queue
import sys
from dataclasses import dataclass

import numpy as np
import sounddevice as sd


@dataclass
class Candidate:
  index: int
  name: str
  hostapi_name: str
  max_input_channels: int


def find_candidates(min_channels: int) -> list[Candidate]:
  devices = sd.query_devices()
  hostapis = sd.query_hostapis()
  out: list[Candidate] = []
  for idx, dev in enumerate(devices):
    name = str(dev["name"])
    max_in = int(dev["max_input_channels"])
    if max_in < min_channels:
      continue
    lname = name.lower()
    if "gargoyle" not in lname and "micnode" not in lname:
      continue
    api_idx = int(dev["hostapi"])
    api_name = str(hostapis[api_idx]["name"])
    out.append(Candidate(idx, name, api_name, max_in))
  return out


def hostapi_rank(api: str) -> int:
  # Prefer APIs that typically work best on Windows for capture.
  order = {
    "Windows WASAPI": 0,
    "MME": 1,
    "Windows DirectSound": 2,
    "Windows WDM-KS": 3,
  }
  return order.get(api, 9)


def try_open(device_index: int, samplerate: int, channels: int, seconds: float) -> np.ndarray:
  block_queue: "queue.Queue[np.ndarray]" = queue.Queue()
  blocks: list[np.ndarray] = []
  target_frames = int(seconds * samplerate)
  collected = 0

  def callback(indata: np.ndarray, frames: int, time_info, status) -> None:  # type: ignore[no-untyped-def]
    if status:
      print(f"callback status: {status}", file=sys.stderr)
    block_queue.put(indata.copy())

  with sd.InputStream(
    device=device_index,
    samplerate=samplerate,
    channels=channels,
    dtype="int16",
    callback=callback,
  ):
    while collected < target_frames:
      blk = block_queue.get(timeout=2.0)
      blocks.append(blk)
      collected += blk.shape[0]

  data = np.concatenate(blocks, axis=0)
  if data.shape[0] > target_frames:
    data = data[:target_frames, :]
  return data


def main() -> int:
  parser = argparse.ArgumentParser()
  parser.add_argument("--samplerate", type=int, default=48000)
  parser.add_argument("--channels", type=int, default=4)
  parser.add_argument("--seconds", type=float, default=2.0)
  args = parser.parse_args()

  print("Searching input candidates...")
  candidates = find_candidates(args.channels)
  if not candidates:
    print("No Gargoyle/MicNode input device found with sufficient channel count.")
    print("All devices:")
    print(sd.query_devices())
    return 1

  candidates.sort(key=lambda c: (hostapi_rank(c.hostapi_name), c.index))
  print("Candidates:")
  for c in candidates:
    print(f"  idx={c.index:2d} api={c.hostapi_name:20s} chans={c.max_input_channels} name={c.name}")

  for c in candidates:
    print(f"\nTrying idx={c.index} [{c.hostapi_name}] {c.name} ...")
    try:
      sd.check_input_settings(
        device=c.index,
        samplerate=args.samplerate,
        channels=args.channels,
        dtype="int16",
      )
      data = try_open(c.index, args.samplerate, args.channels, args.seconds)
    except Exception as exc:  # noqa: BLE001
      print(f"  FAIL: {exc}")
      continue

    abs_data = np.abs(data.astype(np.int32))
    per_ch_peak = abs_data.max(axis=0)
    per_ch_rms = np.sqrt((data.astype(np.float64) ** 2).mean(axis=0))
    print("  SUCCESS")
    print(f"  shape={data.shape}, dtype={data.dtype}")
    print(f"  peak={per_ch_peak.tolist()}")
    print(f"  rms={[float(x) for x in per_ch_rms]}")
    return 0

  print("\nNo working host API/device combination found.")
  return 2


if __name__ == "__main__":
  raise SystemExit(main())

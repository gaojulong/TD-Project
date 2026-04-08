#!/usr/bin/env python3
"""
Minimal auto-navigation script for ArduSub via mavlink2rest.

Flow:
1) Wait for vehicle heartbeat
2) Read current GLOBAL_POSITION_INT as start point
3) Compute a target point that is 10 m away from the start (along current heading if available)
4) Repeatedly send SET_POSITION_TARGET_GLOBAL_INT towards the target until within acceptance radius or timeout

Notes:
- This script assumes mavlink2rest is reachable at http://127.0.0.1:2770/mavlink2rest
- It does NOT change flight modes or parameters. You must put the vehicle in a mode that accepts position targets (e.g. GUIDED) yourself.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional

import requests

MAVLINK2REST_URL = "http://127.0.0.1:2770/mavlink2rest"


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


@dataclass
class VehiclePosition:
    lat: float
    lon: float
    alt_m: float


class Mavlink2RestClient:
    def __init__(self, base_url: str = MAVLINK2REST_URL, vehicle: int = 1, component: int = 1) -> None:
        self.base_url = base_url.rstrip("/")
        self.vehicle = vehicle
        self.component = component

    def _messages_base(self) -> str:
        return f"{self.base_url}/mavlink/vehicles/{self.vehicle}/components/{self.component}/messages"

    def get_text(self, path: str, timeout_s: float = 1.0) -> Optional[str]:
        try:
            resp = requests.get(self._messages_base() + path, timeout=timeout_s)
            if resp.status_code != 200:
                return None
            return resp.text
        except requests.RequestException:
            return None

    def get_json(self, path: str, timeout_s: float = 1.0) -> Optional[Dict[str, Any]]:
        try:
            resp = requests.get(self._messages_base() + path, timeout=timeout_s)
            if resp.status_code != 200:
                return None
            return resp.json()
        except (requests.RequestException, ValueError):
            return None

    def helper_template(self, name: str, timeout_s: float = 2.0) -> Dict[str, Any]:
        resp = requests.get(f"{self.base_url}/helper/mavlink?name={name}", timeout=timeout_s)
        resp.raise_for_status()
        return resp.json()

    def post_mavlink(self, message: Dict[str, Any], timeout_s: float = 2.0) -> bool:
        try:
            resp = requests.post(f"{self.base_url}/mavlink", json=message, timeout=timeout_s)
            if resp.status_code != 200:
                # Print server response to help diagnose why setpoint is rejected
                print(
                    f"ERROR: mavlink2rest POST /mavlink returned {resp.status_code}: {resp.text[:200]}"
                )
                return False
            return True
        except requests.RequestException as e:
            print(f"ERROR: mavlink2rest POST /mavlink request failed: {e}")
            return False

    def wait_heartbeat(self, timeout_s: float = 30.0) -> bool:
        t0 = time.time()
        while True:
            if self.get_text("/HEARTBEAT", timeout_s=1.0):
                return True
            if time.time() - t0 > timeout_s:
                return False
            time.sleep(0.2)

    def get_heading_deg(self) -> Optional[float]:
        """
        Fetch heading in degrees from VFR_HUD if available.
        """
        j = self.get_json("/VFR_HUD/message", timeout_s=1.0)
        if not j:
            return None
        try:
            return float(j["heading"])
        except (KeyError, ValueError, TypeError):
            return None

    def get_global_position(self) -> Optional[VehiclePosition]:
        j = self.get_json("/GLOBAL_POSITION_INT/message", timeout_s=1.0)
        if not j:
            return None
        try:
            lat = float(j["lat"]) / 1e7
            lon = float(j["lon"]) / 1e7
            # relative_alt is mm above/below home (can be negative in water setups)
            alt_m = float(j.get("relative_alt", j.get("alt", 0.0))) / 1000.0
            return VehiclePosition(lat=lat, lon=lon, alt_m=alt_m)
        except (KeyError, ValueError, TypeError):
            return None

    def send_position_target_global_int(
        self,
        lat: float,
        lon: float,
        alt_m: float,
        yaw_deg: Optional[float] = None,
        yaw_rate_dps: Optional[float] = None,
    ) -> bool:
        """
        Sends SET_POSITION_TARGET_GLOBAL_INT (position-only by default).
        """
        data = self.helper_template("SET_POSITION_TARGET_GLOBAL_INT")
        msg = data["message"]

        msg["target_system"] = 1
        msg["target_component"] = 1

        msg["lat_int"] = int(lat * 1e7)
        msg["lon_int"] = int(lon * 1e7)
        msg["alt"] = float(alt_m)

        # type_mask bits: ignore everything except position, optional yaw/yaw_rate
        # Bits per MAVLink spec for SET_POSITION_TARGET_*:
        # 0-2 pos, 3-5 vel, 6-8 accel/force, 9 yaw, 10 yaw_rate
        ignore_vel = (1 << 3) | (1 << 4) | (1 << 5)
        ignore_acc = (1 << 6) | (1 << 7) | (1 << 8)
        ignore_yaw = 0 if yaw_deg is not None else (1 << 9)
        ignore_yaw_rate = 0 if yaw_rate_dps is not None else (1 << 10)
        mask_value = int(ignore_vel | ignore_acc | ignore_yaw | ignore_yaw_rate)
        # In mavlink2rest helpers, bitmask fields are usually represented as:
        # "type_mask": { "bits": 0 }. Handle both that and plain integer.
        if isinstance(msg.get("type_mask"), dict) and "bits" in msg["type_mask"]:
            msg["type_mask"]["bits"] = mask_value
        else:
            msg["type_mask"] = mask_value

        # Optional yaw / yaw_rate fields – only set if provided.
        if yaw_deg is not None and "yaw" in msg:
            msg["yaw"] = math.radians(float(yaw_deg))
        if yaw_rate_dps is not None and "yaw_rate" in msg:
            msg["yaw_rate"] = math.radians(float(yaw_rate_dps))

        # time_boot_ms and coordinate_frame are kept from the template.
        return self.post_mavlink(data)


def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=(
            "Minimal navigation: use current position as start, "
            "compute an end point 10 m away, and navigate there."
        )
    )
    p.add_argument("--mavlink2rest-url", default=MAVLINK2REST_URL, help="mavlink2rest base URL")
    p.add_argument("--vehicle", type=int, default=1)
    p.add_argument("--component", type=int, default=1)
    p.add_argument(
        "--distance-m",
        type=float,
        default=10.0,
        help="Distance between start and end point in meters (default 10 m).",
    )
    p.add_argument(
        "--accept-radius",
        type=float,
        default=1.5,
        help="Acceptance radius in meters to consider target reached.",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=120.0,
        help="Navigation timeout in seconds.",
    )
    p.add_argument(
        "--rate",
        type=float,
        default=5.0,
        help="Setpoint send rate (Hz).",
    )

    return p


def main() -> int:
    args = build_argparser().parse_args()
    cli = Mavlink2RestClient(base_url=args.mavlink2rest_url, vehicle=args.vehicle, component=args.component)

    if not cli.wait_heartbeat(timeout_s=30.0):
        print("ERROR: no HEARTBEAT from vehicle (mavlink2rest unreachable or no MAVLink stream).")
        return 2

    # 1) Get start position from GLOBAL_POSITION_INT
    start = cli.get_global_position()
    if not start:
        print("ERROR: unable to read GLOBAL_POSITION_INT for start point.")
        return 2

    # 2) Compute target point that is `distance_m` away from start.
    #    Prefer moving along current heading if available; otherwise move due north.
    heading_deg = cli.get_heading_deg()
    if heading_deg is None:
        heading_deg = 0.0  # due north as fallback

    distance_m = float(args.distance_m)
    bearing_rad = math.radians(heading_deg)

    # Convert start lat/lon to a new lat/lon offset by (distance_m) along bearing.
    r = 6371000.0
    d_r = distance_m / r
    lat1 = math.radians(start.lat)
    lon1 = math.radians(start.lon)

    lat2 = math.asin(
        math.sin(lat1) * math.cos(d_r) + math.cos(lat1) * math.sin(d_r) * math.cos(bearing_rad)
    )
    lon2 = lon1 + math.atan2(
        math.sin(bearing_rad) * math.sin(d_r) * math.cos(lat1),
        math.cos(d_r) - math.sin(lat1) * math.sin(lat2),
    )

    target_lat = math.degrees(lat2)
    target_lon = math.degrees(lon2)
    target_alt = start.alt_m  # keep current relative alt / depth

    print(
        f"Start: lat={start.lat:.7f}, lon={start.lon:.7f}, alt={start.alt_m:.2f} m; "
        f"Target: lat={target_lat:.7f}, lon={target_lon:.7f}, alt={target_alt:.2f} m; "
        f"nominal distance={distance_m:.2f} m"
    )

    dt = 1.0 / max(0.5, float(args.rate))
    t0 = time.time()
    last_print = 0.0
    while True:
        ok = cli.send_position_target_global_int(
            target_lat,
            target_lon,
            target_alt,
        )
        if not ok:
            print("WARN: failed to send setpoint (will retry).")

        pos = cli.get_global_position()
        now = time.time()
        if pos and (now - last_print) > 1.0:
            dist_m = _haversine_m(pos.lat, pos.lon, target_lat, target_lon)
            print(
                f"Current: lat={pos.lat:.7f}, lon={pos.lon:.7f}, alt={pos.alt_m:.2f} m; "
                f"distance to target={dist_m:.2f} m; elapsed={now - t0:.1f} s"
            )
            last_print = now
            if dist_m <= float(args.accept_radius):
                print("OK: reached acceptance radius.")
                return 0

        if now - t0 > float(args.timeout):
            print("ERROR: timeout waiting to reach target.")
            return 4

        time.sleep(dt)


if __name__ == "__main__":
    raise SystemExit(main())


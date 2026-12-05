# SPDX-License-Identifier: GPL-3.0-or-later
"""UHD Zero-Epoch hardware clock alignment to UTC and GPST TOW helpers.

Preserves sub-nanosecond precision by keeping Unix epoch seconds in arbitrary-
precision Python ints (int64_t on the C++ side) separate from [0, 1) fractional
seconds, preventing the ~238 ns IEEE-754 double quantization error of raw Unix
timestamps (~1.77e9 s).
"""
from __future__ import annotations

import math
import time

UNIX_TO_GPS_EPOCH_SECS = 315964800  # 1980-01-06 00:00:00 UTC - 1970-01-01 00:00:00 UTC
GPS_WEEK_SECS = 604800
GPS_WEEK_MILLIS = 604800000


def split_ns_to_sec_frac(timestamp_ns: int) -> tuple[int, float]:
    """Split integer nanoseconds since Unix epoch into (int_secs, frac_secs)."""
    full_secs, rem_ns = divmod(int(timestamp_ns), 1_000_000_000)
    return full_secs, rem_ns * 1e-9


def normalize_split_seconds(full_secs: int, frac_secs: float) -> tuple[int, float]:
    """Normalize (full_secs, frac_secs) so frac_secs lies strictly in [0.0, 1.0)."""
    if not math.isfinite(frac_secs):
        raise ValueError("frac_secs must be finite")
    carry = math.floor(frac_secs)
    rem = frac_secs - carry
    if rem >= 1.0:
        rem -= 1.0
        carry += 1
    elif rem < 0.0:
        rem += 1.0
        carry -= 1
    return int(full_secs) + int(carry), float(rem)


def utc_uhd_to_gpst_tow(
    utc_base_secs: int,
    utc_base_frac: float,
    uhd_full_secs: int,
    uhd_frac_secs: float,
    gps_leap_seconds: int = 18,
) -> float:
    """Convert split Boot UTC + split UHD elapsed time into GPST TOW [0, 604800)."""
    carry_secs, rem_frac = normalize_split_seconds(0, utc_base_frac + uhd_frac_secs)
    gpst_secs = (
        (int(utc_base_secs) - UNIX_TO_GPS_EPOCH_SECS)
        + int(uhd_full_secs)
        + int(gps_leap_seconds)
        + carry_secs
    )
    tow_secs = gpst_secs % GPS_WEEK_SECS
    tow = float(tow_secs) + rem_frac
    if tow >= GPS_WEEK_SECS or tow < 0.0:
        tow = tow % float(GPS_WEEK_SECS)
    return tow


def quantize_gpst_tow_ms(tow_s: float) -> float:
    """Round GPST TOW to 1 ms while rolling 604800.000 over to 0.000."""
    # Match C++ std::llround (halfway cases away from zero for non-negative TOW)
    rounded_ms = int(math.floor(tow_s * 1000.0 + 0.5))
    wrapped_ms = rounded_ms % GPS_WEEK_MILLIS
    return wrapped_ms / 1000.0


def _make_zero_time_spec(time_spec_factory=None):
    if time_spec_factory is not None:
        return time_spec_factory(0)
    from gnuradio import uhd
    return uhd.time_spec(0)


def align_usrp_zero_epoch_utc(
    usrp_device,
    use_external_pps: bool = False,
    time_source: str | None = None,
    pps_timeout_s: float = 2.5,
    max_pps_host_skew_s: float = 0.35,
    time_spec_factory=None,
    clock_ns_fn=time.time_ns,
    sleep_fn=time.sleep,
) -> tuple[int, float]:
    """Zero a USRP motherboard clock once and return (utc_base_secs, utc_base_frac).

    Note: On single-motherboard devices such as USRP B210, uhd_usrp_source and
    uhd_usrp_sink share the same hardware timekeeper. Call this function ONCE
    on either block (do not reset both sequentially).

    Args:
        usrp_device: uhd.usrp_source / uhd.usrp_sink (or compatible mock).
        use_external_pps: If False (default), brackets a single set_time_now(0)
            with host CLOCK_REALTIME (time.time_ns) and returns the midpoint.
            If True, aligns set_time_next_pps(0) to an external 1PPS / GPSDO edge.
        time_source: Optional UHD time source name (e.g. 'external' or 'gpsdo')
            applied when use_external_pps is True or when explicitly specified.
        pps_timeout_s: Timeout waiting for 1PPS edges in external PPS mode.
        max_pps_host_skew_s: Maximum allowed |host_utc - integer_second| right
            after a 1PPS edge to guard against unsynchronized host NTP clocks.

    Returns:
        (utc_base_secs, utc_base_frac) with int64-safe integer seconds and
        fractional seconds in [0.0, 1.0).
    """
    zero_ts = _make_zero_time_spec(time_spec_factory)
    if time_source:
        usrp_device.set_time_source(time_source, 0)
    elif use_external_pps:
        usrp_device.set_time_source("external", 0)

    if not use_external_pps:
        t0_ns = clock_ns_fn()
        usrp_device.set_time_now(zero_ts)
        t1_ns = clock_ns_fn()
        mid_ns = (t0_ns + t1_ns) // 2
        return split_ns_to_sec_frac(mid_ns)

    def _pps_ticks():
        ts = usrp_device.get_time_last_pps()
        if hasattr(ts, "get_real_secs"):
            return (getattr(ts, "get_full_secs", lambda: int(ts.get_real_secs()))(),
                    ts.get_frac_secs() if hasattr(ts, "get_frac_secs") else 0.0)
        return ts

    # Wait for a clean 1PPS edge with safe margin (>200 ms) before the next edge.
    deadline_ns = clock_ns_fn() + int(pps_timeout_s * 1e9)
    initial_pps = _pps_ticks()
    while True:
        current_pps = _pps_ticks()
        if current_pps != initial_pps:
            edge_ns = clock_ns_fn()
            nearest_sec = int((edge_ns + 500_000_000) // 1_000_000_000)
            skew_s = (edge_ns - nearest_sec * 1_000_000_000) * 1e-9
            if abs(skew_s) > max_pps_host_skew_s:
                raise RuntimeError(
                    f"Host UTC skew relative to 1PPS edge ({skew_s:+.3f} s) exceeds "
                    f"{max_pps_host_skew_s:.3f} s; verify NTP/GPSD synchronization"
                )
            # Ensure ample time remains before upcoming PPS edge to latch register
            if skew_s < 0.75:
                next_utc_sec = nearest_sec + 1
                armed_from_pps = current_pps
                usrp_device.set_time_next_pps(zero_ts)
                break
            initial_pps = current_pps
        if clock_ns_fn() >= deadline_ns:
            raise TimeoutError("Timed out waiting for USRP 1PPS edge")
        sleep_fn(0.005)

    # Wait for the upcoming 1PPS edge to latch time_spec(0).
    latch_deadline_ns = clock_ns_fn() + int(1.5 * 1e9)
    while _pps_ticks() == armed_from_pps:
        if clock_ns_fn() >= latch_deadline_ns:
            raise TimeoutError("Timed out waiting for set_time_next_pps(0) latch")
        sleep_fn(0.005)

    return int(next_utc_sec), 0.0

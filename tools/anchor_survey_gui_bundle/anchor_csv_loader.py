"""Load anchor, initiator ENU, and WGS84 ENU origin from survey_llh_to_enu.py output.

load_anchor_config(path) returns:
    [0] anchor_ids: list[int]
    [1] anchor_positions_m: list[list[float]]
    [2] vehicle_height_m: float (initiator ENU Up), or None for old CSVs

load_enu_origin(path, origin_id=None) returns:
    (origin_lat_deg, origin_lon_deg, origin_ellipsoidal_height_m)

The row with anchor_id='initiator' is kept separate from positioning anchors.
"""
import csv
import math
from pathlib import Path


def load_anchor_config(csv_path):
    path = Path(csv_path).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"Anchor CSV not found: {path}")

    positions_by_id = {}
    vehicle_height_m = None
    with path.open('r', newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        required = {'anchor_id', 'east_m', 'north_m', 'up_m'}
        if reader.fieldnames is None or not required.issubset(reader.fieldnames):
            raise ValueError(f"CSV requires columns: {', '.join(sorted(required))}")
        for lineno, row in enumerate(reader, 2):
            try:
                label = row['anchor_id'].strip()
                is_initiator = label.lower() == 'initiator'
                anchor_id = None if is_initiator else int(label)
                position = [float(row[k]) for k in ('east_m', 'north_m', 'up_m')]
            except (AttributeError, TypeError, ValueError) as exc:
                raise ValueError(f"Invalid site data on CSV line {lineno}") from exc
            if not all(math.isfinite(v) for v in position):
                raise ValueError(f"Non-finite ENU coordinate on line {lineno}")
            if is_initiator:
                if vehicle_height_m is not None:
                    raise ValueError('Duplicate initiator row')
                vehicle_height_m = position[2]
            else:
                if anchor_id < 0 or anchor_id in positions_by_id:
                    raise ValueError(f"Invalid or duplicate anchor_id {anchor_id} on line {lineno}")
                positions_by_id[anchor_id] = position

    ids = sorted(positions_by_id)
    if not ids or ids != list(range(len(ids))):
        raise ValueError('Anchor IDs must be contiguous starting at 0')
    if len(ids) > 8:
        raise ValueError('Position Solver supports at most 8 anchors')

    return ids, [positions_by_id[i] for i in ids], vehicle_height_m


def load_enu_origin(csv_path, origin_id=None):
    """Load the WGS84 (lat_deg, lon_deg, ellipsoidal_height_m) of the ENU origin.

    Prefers 'antenna_ellipsoidal_height_m' when present in anchors_enu.csv;
    falls back to 'ground_elevation_m' + 'antenna_agl_m' for legacy CSVs.
    If origin_id is None, locates the anchor row at ENU (0, 0, 0).
    """
    path = Path(csv_path).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"Anchor CSV not found: {path}")

    candidates = {}
    with path.open('r', newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        required = {'anchor_id', 'east_m', 'north_m', 'up_m', 'latitude_deg', 'longitude_deg'}
        if reader.fieldnames is None or not required.issubset(reader.fieldnames):
            raise ValueError(f"CSV requires columns for ENU origin: {', '.join(sorted(required))}")
        has_ellip = 'antenna_ellipsoidal_height_m' in reader.fieldnames
        has_legacy_h = {'ground_elevation_m', 'antenna_agl_m'}.issubset(reader.fieldnames)
        if not has_ellip and not has_legacy_h:
            raise ValueError(
                "CSV requires 'antenna_ellipsoidal_height_m' or "
                "('ground_elevation_m' and 'antenna_agl_m')"
            )
        for lineno, row in enumerate(reader, 2):
            try:
                label = row['anchor_id'].strip()
                if label.lower() == 'initiator':
                    continue
                anchor_id = int(label)
                enu = [float(row[k]) for k in ('east_m', 'north_m', 'up_m')]
                lat = float(row['latitude_deg'])
                lon = float(row['longitude_deg'])
                ellip_cell = row.get('antenna_ellipsoidal_height_m', '') if has_ellip else ''
                if ellip_cell is not None and ellip_cell.strip() != '':
                    height_m = float(ellip_cell)
                elif has_legacy_h:
                    height_m = float(row['ground_elevation_m']) + float(row['antenna_agl_m'])
                else:
                    raise ValueError("Missing ellipsoidal height value")
            except (AttributeError, TypeError, ValueError) as exc:
                raise ValueError(f"Invalid origin site data on CSV line {lineno}") from exc
            if (anchor_id < 0 or anchor_id in candidates
                    or not -90.0 <= lat <= 90.0 or not -180.0 <= lon <= 180.0
                    or not all(math.isfinite(v) for v in (*enu, lat, lon, height_m))):
                raise ValueError(f"Invalid coordinate or anchor_id on line {lineno}")
            candidates[anchor_id] = (enu, (lat, lon, height_m))

    if not candidates:
        raise ValueError("Anchor CSV contains no anchor rows")

    if origin_id is not None:
        if origin_id not in candidates:
            raise ValueError(f"Origin anchor_id={origin_id} not found in CSV")
        enu, llh = candidates[origin_id]
        if math.hypot(*enu) > 1e-3:
            raise ValueError(f"Selected origin anchor_id={origin_id} is not at ENU (0, 0, 0)")
        return llh

    zero_rows = [
        (aid, llh) for aid, (enu, llh) in sorted(candidates.items())
        if math.hypot(*enu) <= 1e-6
    ]
    if not zero_rows:
        raise ValueError("No anchor row located at ENU origin (0, 0, 0)")
    for aid, llh in zero_rows:
        if aid == 0:
            return llh
    return zero_rows[0][1]


if __name__ == '__main__':
    import sys
    anchor_ids, anchor_positions_m, vehicle_height_m = load_anchor_config(sys.argv[1])
    print('anchor_ids =', anchor_ids)
    print('anchor_positions_m =', anchor_positions_m)
    print('vehicle_height_m =', vehicle_height_m)
    try:
        print('enu_origin_llh =', load_enu_origin(sys.argv[1]))
    except ValueError:
        pass

"""静止撮影の生スキャンを校正候補で再投影し、校正値を保存する。

座標は車体の前・左・上を各X・Y・Z、距離はm、角度はrad、時刻はs。
サーボ角はUno指令角[deg]で、正の変換後角は前方が下がる。
"""
import bisect
import json
import math
import os
import tempfile


def validate_calibration(value):
    """校正値の数値と範囲を検証し、独立した辞書を返す。不正ならValueError。"""
    try:
        result = json.loads(json.dumps(value, allow_nan=False))
        servo, lidar, imu = (result[k] for k in ('servo', 'lidar', 'imu'))
        fields = ((servo, ('center_deg', 'sign')),
                  (lidar, ('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad', 'time_offset_s')),
                  (imu, ('gyro_bias', 'accel_bias')))
        for group, names in fields:
            for name in names:
                v = group[name]
                vals = v if isinstance(v, list) else [v]
                if not all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in vals):
                    raise ValueError('non-finite calibration')
        for key in ('gyro_bias', 'accel_bias'):
            if not isinstance(imu[key], list) or len(imu[key]) != 3:
                raise ValueError('IMU vector must have three elements')
        height = lidar['height_m']
        if not isinstance(height, (int, float)) or isinstance(height, bool) or not math.isfinite(height):
            raise ValueError('invalid lidar height')
        scale = imu.setdefault('accel_scale', [1.0, 1.0, 1.0])
        if not isinstance(scale, list) or len(scale) != 3 or any(
                not isinstance(x, (int, float)) or isinstance(x, bool) or not math.isfinite(x) or x <= 0 for x in scale):
            raise ValueError('invalid accelerometer scale')
        if not 0 <= servo['center_deg'] <= 180 or servo['sign'] not in (-1, 1):
            raise ValueError('invalid servo calibration')
        for key in fields[0][1]:
            if isinstance(servo[key], list):
                raise ValueError('servo value must be scalar')
        for key in fields[1][1]:
            if isinstance(lidar[key], list):
                raise ValueError('LiDAR value must be scalar')
        return result
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError('invalid calibration') from exc


def save_calibration(path, value):
    """検証済み校正を同じディレクトリの一時ファイルから置換する。"""
    value = validate_calibration(value)
    directory = os.path.dirname(os.path.abspath(path))
    fd, temp = tempfile.mkstemp(prefix='.calibration-', dir=directory)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as out:
            json.dump(value, out, ensure_ascii=False, indent=2, allow_nan=False)
            out.flush()
            os.fsync(out.fileno())
        os.replace(temp, path)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)
    return value


def reproject(scans, servo_samples, calibration, max_gap_s=0.1):
    """生scanとサーボ指令から点を返す。車体が静止している記録に限る。

    scanはstamp_s, angle_min, angle_increment, time_increment, scan_time,
    range_min, range_max, rangesを持つ辞書。servo_samplesは時刻[s]と
    Uno指令角[deg]の組で単調増加。各点はxyz[m], direction(-1/1),
    stamp_sを持つ辞書。時刻不足・通信途絶時はValueErrorで全体を拒否。
    lidarのxyz/rpyは車体から首振り軸への変換で、height_mは軸から
    測距原点までの高さ[m]（省略時0.0325）。
    """
    c = validate_calibration(calibration)
    rows = [(float(t), float(a)) for t, a in servo_samples]
    if (len(rows) < 2 or not math.isfinite(max_gap_s) or max_gap_s <= 0 or
            any(not math.isfinite(v) for row in rows for v in row) or
            any(b[0] <= a[0] for a, b in zip(rows, rows[1:]))):
        raise ValueError('invalid servo samples')
    times = [r[0] for r in rows]
    l, s = c['lidar'], c['servo']
    height = l.get('height_m', 0.0325)
    if not isinstance(height, (int, float)) or isinstance(height, bool) or not math.isfinite(height):
        raise ValueError('invalid lidar height')
    cr, sr = math.cos(l['roll_rad']), math.sin(l['roll_rad'])
    cp, sp = math.cos(l['pitch_rad']), math.sin(l['pitch_rad'])
    cy, sy = math.cos(l['yaw_rad']), math.sin(l['yaw_rad'])
    points = []
    for scan in scans:
        ranges = scan['ranges']
        for i, distance in enumerate(ranges):
            if not math.isfinite(distance) or not scan['range_min'] <= distance <= scan['range_max']:
                continue
            dt = scan['time_increment'] if scan['time_increment'] > 0 else scan['scan_time'] / max(len(ranges), 1)
            t = scan['stamp_s'] + i * dt
            lookup = t + l['time_offset_s']
            j = bisect.bisect_right(times, lookup)
            if j == len(rows) and lookup == times[-1]:
                j -= 1
            if j == 0 or j == len(rows) or rows[j][0] - rows[j-1][0] > max_gap_s + 1e-9:
                raise ValueError('servo angle unavailable at beam time')
            t0, a0 = rows[j-1]
            t1, a1 = rows[j]
            phi = math.radians(s['sign'] * (a0 + (a1-a0)*(lookup-t0)/(t1-t0) - s['center_deg']))
            angle = scan['angle_min'] + i * scan['angle_increment']
            x, y, z = distance * math.cos(angle), distance * math.sin(angle), height
            x, z = math.cos(phi)*x + math.sin(phi)*z, -math.sin(phi)*x + math.cos(phi)*z
            y, z = cr*y - sr*z, sr*y + cr*z
            x, z = cp*x + sp*z, -sp*x + cp*z
            x, y = cy*x - sy*y, sy*x + cy*y
            points.append({'xyz': [x+l['x_m'], y+l['y_m'], z+l['z_m']],
                           'direction': 1 if a1 > a0 else -1 if a1 < a0 else 0, 'stamp_s': t})
    return points


def wall_offset(points, y_limit_m=0.15, z_bin_m=0.05):
    """正面壁の同じ高さの往復点を比較し、差の中央値[m]と対数を返す。

    前方X値の中央値を高さごとに比較する。両方向がない場合はValueError。
    """
    if not math.isfinite(y_limit_m) or y_limit_m <= 0 or not math.isfinite(z_bin_m) or z_bin_m <= 0:
        raise ValueError('invalid wall selection')
    import statistics
    bins = {}
    for point in points:
        x, y, z = point['xyz']
        direction = point['direction']
        if x > 0 and abs(y) <= y_limit_m and direction in (-1, 1):
            bins.setdefault(math.floor(z / z_bin_m), {1: [], -1: []})[direction].append(x)
    diffs = [statistics.median(b[1]) - statistics.median(b[-1]) for b in bins.values() if b[1] and b[-1]]
    if not diffs:
        raise ValueError('no overlapping wall bins')
    return {'offset_m': statistics.median(diffs), 'bins': len(diffs)}


def corrected_imu(accel, gyro, calibration):
    """生の加速度[m/s²]と角速度[rad/s]を補正して返す。入力は各3軸。"""
    imu = validate_calibration(calibration)['imu']
    if any(len(v) != 3 or any(not math.isfinite(float(x)) for x in v) for v in (accel, gyro)):
        raise ValueError('invalid IMU sample')
    return {'accel': [(float(v)-b)*s for v, b, s in zip(accel, imu['accel_bias'], imu['accel_scale'])],
            'gyro': [float(v)-b for v, b in zip(gyro, imu['gyro_bias'])]}


def runtime_settings(calibration):
    """適用に必要なROSノードのパラメータと静的TFの値を返す。

    値を返すだけでノードの設定は変更しない。静的TFの変更には発行元の
    再起動が必要。利用先は設定の反映と再起動を操作者に通知する。
    """
    c = validate_calibration(calibration)
    s, l = c['servo'], c['lidar']
    height = l.get('height_m', 0.0325)
    if not isinstance(height, (int, float)) or isinstance(height, bool) or not math.isfinite(height):
        raise ValueError('invalid lidar height')
    return {'serial_angle_bridge': {'center_angle_deg': s['center_deg'], 'angle_sign': s['sign']},
            'servo_tf_node': {'lidar_height': height},
            'scan_to_cloud': {'lidar_height': height, 'servo_time_offset_s': l['time_offset_s']},
            'base_to_servo': {key: l[key] for key in ('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad')},
            'imu': c['imu']}


def project_scan(scan, angles, recorded_settings, candidate_settings):
    """記録された角度[rad]と生scanを候補設定で車体座標[m]に投影する。

    anglesは(時刻[s], 記録時の校正済み角度[rad], 角速度[rad/s])の列。
    scanのstampは先頭ビーム時刻[s]、rangesのnullは無効値。候補と記録の
    中央角・符号の差を取り戻して再適用し、各ビームの時刻に補間する。
    角度の欠損や0.1秒を超える間隔ではValueError。車体静止時のみ有効。
    """
    recorded = validate_calibration(recorded_settings)
    candidate = validate_calibration(candidate_settings)
    servo = recorded['servo']
    try:
        rows = [(float(t), math.degrees(float(angle)) / servo['sign'] + servo['center_deg'])
                for t, angle, velocity in angles if math.isfinite(float(velocity))]
        clean_scan = dict(scan)
        clean_scan['stamp_s'] = scan['stamp']
        clean_scan['ranges'] = [float('nan') if r is None else r for r in scan['ranges']]
        projected = reproject([clean_scan], rows, candidate)
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError('invalid scan or servo samples') from exc
    # 方向は候補の角度符号を反映し、校正後の角度の増減を表す。
    return [p['xyz'] + [p['direction'] * candidate['servo']['sign']] for p in projected]


def wall_error_mm(points):
    """正面壁の往復差の大きさ[mm]。比較できる高さがなければNone。"""
    try:
        result = wall_offset([{'xyz': p[:3], 'direction': p[3]} for p in points])
        return abs(result['offset_m']) * 1000.0
    except ValueError:
        return None

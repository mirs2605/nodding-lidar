"""静止中のIMU標本からジャイロの偏りと6面の加速度補正候補を求める。

標本は (時刻[s], 加速度[m/s²]の3要素, 角速度[rad/s]の3要素)。
しきい値は検証用であり、機器に合わせた実測による確認が必要。
"""
import math
import statistics

GRAVITY = 9.80665


def static_window(samples, min_duration_s=2.0, min_samples=50,
                  max_gyro_std_rad_s=0.02, max_accel_std_m_s2=0.15,
                  max_gyro_norm_rad_s=0.1, gravity_tolerance_m_s2=1.0, max_gap_s=0.25):
    """静止区間の平均を返す。時間、欠損、動きが不適切ならValueError。

    時刻は単調増加、各標本は有限値でなければならない。判定は静止を
    保証しないため、別の静止区間で適用前後を比較する。
    """
    rows = list(samples)
    if len(rows) < min_samples:
        raise ValueError("insufficient IMU samples")
    if any(len(row) != 3 or len(row[1]) != 3 or len(row[2]) != 3 for row in rows):
        raise ValueError("invalid IMU sample")
    if any(not math.isfinite(float(v)) for t, a, g in rows for v in (t, *a, *g)):
        raise ValueError("non-finite IMU sample")
    times = [float(row[0]) for row in rows]
    if (not math.isfinite(max_gap_s) or max_gap_s <= 0 or
            any(b <= a or b - a > max_gap_s for a, b in zip(times, times[1:])) or
            times[-1] - times[0] < min_duration_s):
        raise ValueError("invalid IMU sample timing")
    accel = list(zip(*(row[1] for row in rows)))
    gyro = list(zip(*(row[2] for row in rows)))
    amean = [statistics.mean(axis) for axis in accel]
    gmean = [statistics.mean(axis) for axis in gyro]
    if (max(statistics.pstdev(axis) for axis in gyro) > max_gyro_std_rad_s or
            max(statistics.pstdev(axis) for axis in accel) > max_accel_std_m_s2 or
            math.sqrt(sum(v * v for v in gmean)) > max_gyro_norm_rad_s or
            abs(math.sqrt(sum(v * v for v in amean)) - GRAVITY) > gravity_tolerance_m_s2):
        raise ValueError("IMU window is not stationary")
    return {"accel_mean": amean, "gyro_mean": gmean, "duration_s": times[-1] - times[0],
            "samples": len(rows)}


def six_face_candidate(faces):
    """±X、±Y、±Zの静止平均から対角スケールとバイアス候補を返す。

    faces は x+, x-, y+, y-, z+, z- をキーとする static_window の結果。
    各面の重力方向が指定軸に沿わない場合はValueError。
    軸間の傾きや温度依存は補正しない。
    """
    bias, scale = [], []
    for axis, name in enumerate("xyz"):
        positive = faces[name + "+"]["accel_mean"]
        negative = faces[name + "-"]["accel_mean"]
        if (positive[axis] < GRAVITY * 0.8 or negative[axis] > -GRAVITY * 0.8 or
                any(abs(vector[j]) > GRAVITY * 0.3 for vector in (positive, negative)
                    for j in range(3) if j != axis)):
            raise ValueError("invalid six-face orientation")
        bias.append((positive[axis] + negative[axis]) / 2)
        scale.append(2 * GRAVITY / (positive[axis] - negative[axis]))
    return {"accel_bias": bias, "accel_scale": scale}


def validate_candidate(calibration_samples, validation_samples, gyro_bias):
    """別の静止区間で補正前後の平均角速度[rad/s]を比較する。

    2区間の時刻範囲は重複不可。各区間が静止条件を満たさない場合や
    バイアスが有限な3要素でない場合はValueError。
    """
    first, second = list(calibration_samples), list(validation_samples)
    static_window(first)
    result = static_window(second)
    if not (first[-1][0] < second[0][0] or second[-1][0] < first[0][0]):
        raise ValueError("validation interval overlaps calibration")
    if len(gyro_bias) != 3 or any(not math.isfinite(float(v)) for v in gyro_bias):
        raise ValueError("invalid gyro bias")
    before = result["gyro_mean"]
    after = [v - float(b) for v, b in zip(before, gyro_bias)]
    return {"before_rad_s": before, "after_rad_s": after,
            "before_norm_rad_s": math.sqrt(sum(v*v for v in before)),
            "after_norm_rad_s": math.sqrt(sum(v*v for v in after)),
            "accel_mean_m_s2": result["accel_mean"],
            "duration_s": result["duration_s"], "samples": result["samples"]}


def correct_measurement(accel, gyro, accel_covariance, gyro_bias, accel_bias, accel_scale):
    """生IMUの加速度と角速度、加速度共分散を校正して返す。

    加速度はm/s²、角速度はrad/s、共分散は行優先の3×3行列。
    加速度は(raw-bias)*scale、角速度はraw-bias。加速度共分散は
    対角スケールで両側から変換する。先頭が-1の未提供共分散は保持する。
    値が有限でない場合や配列長が不正な場合はValueError。
    """
    vectors = (accel, gyro, gyro_bias, accel_bias, accel_scale)
    if (any(len(v) != 3 or any(not math.isfinite(float(x)) for x in v) for v in vectors)
            or len(accel_covariance) != 9
            or any(not math.isfinite(float(x)) for x in accel_covariance)
            or any(float(x) <= 0 for x in accel_scale)):
        raise ValueError('invalid IMU measurement or calibration')
    corrected_accel = [(float(v) - float(b)) * float(s)
                       for v, b, s in zip(accel, accel_bias, accel_scale)]
    corrected_gyro = [float(v) - float(b) for v, b in zip(gyro, gyro_bias)]
    covariance = list(accel_covariance)
    if covariance[0] != -1:
        covariance = [float(covariance[i * 3 + j]) * float(accel_scale[i]) * float(accel_scale[j])
                      for i in range(3) for j in range(3)]
    if any(not math.isfinite(x) for x in corrected_accel + corrected_gyro + covariance):
        raise ValueError('IMU correction overflow')
    return corrected_accel, corrected_gyro, covariance

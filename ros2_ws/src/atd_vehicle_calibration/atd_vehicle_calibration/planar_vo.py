"""ROS 座標系の連続 VO に平面拘束を適用する。"""

from decimal import Decimal, InvalidOperation
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from .inputs import conjugate, finite_vector, multiply, quaternion, rotate


def project_tum(source: Path, output: Path) -> int:
    """odom → base_link の各相対運動を平面上で積分し、元時刻のまま TUM に保存する。"""
    previous_stamp = Decimal(0)
    previous_position = [0., 0., 0.]
    previous_rotation = [0., 0., 0., 1.]
    planar_position = [0., 0.]
    planar_rotation = previous_rotation
    count = 0

    with TemporaryDirectory(prefix='.planar-vo-', dir=output.parent) as temporary:
        staged = Path(temporary) / output.name
        with source.open(encoding='utf-8') as poses, staged.open('w', encoding='utf-8') as projected:
            for line_number, line in enumerate(poses, 1):
                fields = line.partition('#')[0].split()
                if not fields:
                    continue
                try:
                    if len(fields) != 8:
                        raise ValueError('時刻と姿勢の8列が必要です')
                    stamp = Decimal(fields[0])
                    if not stamp.is_finite() or stamp <= previous_stamp:
                        raise ValueError('ROS 時刻は正の有限値で厳密に増加する必要があります')
                    position = finite_vector(map(float, fields[1:4]))
                    rotation = quaternion(map(float, fields[4:]))

                    # 前回の観測姿勢を基準にした相対運動を、平面上の前回姿勢から適用する。
                    previous_inverse = conjugate(previous_rotation)
                    local_delta = rotate([new - old for new, old in zip(position, previous_position)], previous_inverse)
                    displacement = rotate(local_delta, planar_rotation)
                    planar_position = finite_vector([x + dx for x, dx in zip(planar_position, displacement)], 2)
                    advanced = multiply(planar_rotation, multiply(previous_inverse, rotation))

                    # OpenCV の右方向（+X）は ROS の -Y。ROS の左方向を水平面に投影して yaw を求める。
                    lateral_x, lateral_y, _ = rotate([0., 1., 0.], advanced)
                    if math.hypot(lateral_x, lateral_y) <= 8 * math.ulp(1.):
                        raise ValueError('車体の横軸が鉛直方向を向くため yaw を求められません')
                    half_yaw = math.atan2(-lateral_x, lateral_y) / 2
                    planar_rotation = [0., 0., math.sin(half_yaw), math.cos(half_yaw)]
                except (InvalidOperation, ValueError) as error:
                    raise ValueError(f'TUM {line_number} 行目の平面拘束に失敗しました: {error}') from error

                x, y = planar_position
                _, _, qz, qw = planar_rotation
                projected.write(f'{fields[0]} {x:.17g} {y:.17g} 0 0 0 {qz:.17g} {qw:.17g}\n')
                previous_stamp, previous_position, previous_rotation = stamp, position, rotation
                count += 1
        if not count:
            raise ValueError('平面拘束に使用できる TUM 姿勢がありません')
        staged.replace(output)
    return count

"""Validate the Studio export before passing any value to CMake."""
import json
import sys
from pathlib import Path


def build_options(profile):
    keys = {'schema', 'steering', 'throttle', 'servo_neutral_us'}
    if (type(profile) is not dict or set(profile) != keys or
            profile['schema'] != 'atd.receiver.v1'):
        raise ValueError('atd.receiver.v1 の受信機設定を指定してください')
    center = profile['servo_neutral_us']
    if type(center) is not int or not 1000 < center < 2000:
        raise ValueError('操舵中立は 1001〜1999 µs の整数で指定してください')
    options = [f'-DJPBB_SERVO_NEUTRAL_US={center}']
    for key in ('steering', 'throttle'):
        points = profile[key]
        if (type(points) is not list or len(points) != 3 or
                not all(type(v) is int and 0 <= v <= 2047 for v in points) or
                not points[0] < points[1] < points[2]):
            raise ValueError(f'{key} の raw は 0〜2047 の整数で最小 < 中立 < 最大が必要です')
        options.append(f'-DJPBB_{key.upper()}_RAW=' + ','.join(map(str, points)))
    return options


if __name__ == '__main__':
    try:
        print(*build_options(json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))))
    except (ValueError, OSError) as error:
        sys.exit(str(error))

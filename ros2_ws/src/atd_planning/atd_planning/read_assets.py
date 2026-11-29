"""既存の地図検証を起動時の読み取り処理として使う。"""
import json
import sys

from atd_localization.assets import map_metadata, verified_hdmap


def main():
    root, map_id = sys.argv[1:]
    try:
        identity = map_metadata(root, map_id)
        document = json.loads(verified_hdmap(root, identity))
        print(json.dumps({'identity': identity, 'doc': document}, ensure_ascii=False, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(json.dumps({'error': str(error)}, ensure_ascii=False))


if __name__ == '__main__':
    main()

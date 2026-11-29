"""実際に接続し、クライアントとホストサービスの完全なバージョンを確認する。"""

from pathlib import Path
import sys


def main():
    try:
        pin = Path(__file__).resolve().parents[1] / "jetson-stats.env"
        expected = next(
            line.split("=", 1)[1]
            for line in pin.read_text().splitlines()
            if line.startswith("JETSON_STATS_VERSION=")
        )
        import jtop

        if jtop.__version__ != expected:
            raise RuntimeError(f"クライアント {jtop.__version__} / 必要 {expected}")
        if not Path("/run/jtop.sock").is_socket():
            raise RuntimeError("/run/jtop.sock がありません")

        # 上流クライアントは major/minor のみ比較するため、初期応答の patch も確認する。
        class PinnedJtop(jtop.jtop):
            def _get_configuration(self):
                config = super()._get_configuration()
                actual = config.get("version")
                if actual != expected:
                    raise RuntimeError(f"ホストサービス {actual} / 必要 {expected}")
                return config

        with PinnedJtop() as monitor:
            if not monitor.ok():
                raise RuntimeError("統計を取得できません")
    except Exception as error:
        print(f"jtop: {error}", file=sys.stderr)
        return 1
    print(f"jtop: クライアントとホストサービスの接続を確認 ({expected})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

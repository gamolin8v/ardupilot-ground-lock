from __future__ import annotations

import argparse

from hold.app import HoldApp, Settings


def main() -> None:
    parser = argparse.ArgumentParser(description="Удержание точки ArduPilot по камере вниз, без GPS")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--lock-now", action="store_true", help="захватить центр первого подходящего кадра")
    parser.add_argument("--selftest", action="store_true", help="проверить геометрию и поиск на синтетической картинке")
    args = parser.parse_args()
    if args.selftest:
        from hold.selftest import run

        raise SystemExit(run())
    HoldApp(Settings.load(args.config), lock_now=args.lock_now).run()


if __name__ == "__main__":
    main()

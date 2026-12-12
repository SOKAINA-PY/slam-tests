#!/usr/bin/env python3
"""Mesure CPU / RAM d'un processus (sans ROS) -> resources.csv, même format que trajectory_logger.py.

Usage : python3 resource_monitor.py <resources.csv> <nom_du_processus> [...]
Arrêt : SIGTERM / SIGINT.
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trajectory_logger import ResourceSampler  # noqa: E402  (ne dépend de ROS que dans main())


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    sampler = ResourceSampler(sys.argv[1], sys.argv[2:], lambda: 0.0)
    stop = {"flag": False}

    def handler(*_):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, handler)
    signal.signal(signal.SIGINT, handler)
    sampler.start()
    while not stop["flag"]:
        time.sleep(0.2)
    sampler.stop_event.set()
    sampler.join(timeout=3)


if __name__ == "__main__":
    main()

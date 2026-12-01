"""连续搜索对照入口；复用推块逻辑，默认读取独立的两份参数。"""
from pathlib import Path
import sys

from fightcar import push_test


def config_path(name):
    root=Path(__file__).resolve().parents[1]
    deployed=root/'config'/name
    return deployed if deployed.is_file() else root.parent/'config'/name


def main(argv=None):
    args=list(sys.argv[1:] if argv is None else argv)
    defaults=['--config',str(config_path('push_continuous.json')),
              '--approach-config',str(config_path('approach_continuous.json')),
              '--edge-config',str(config_path('edge_stop.json'))]
    previous=sys.argv
    try:
        sys.argv=[previous[0]]+defaults+args
        print('连续搜索对照入口：默认使用独立连续版参数，原分段版未改',flush=True)
        return push_test.main()
    finally:
        sys.argv=previous


if __name__=='__main__':raise SystemExit(main())

"""独立跟随入口，复用靠近任务的传感器保护和非阻塞总线主循环。"""

import time

from fightcar.approach import run as run_visual
from fightcar.behaviors.follow_block import FollowBlockBehavior


def run(config, hardware, source, clock=time.monotonic, sleep=time.sleep):
    return run_visual(config, hardware, source, clock, sleep,
                      behavior_factory=FollowBlockBehavior, task_name='follow')

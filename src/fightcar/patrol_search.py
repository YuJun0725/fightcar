"""未找到方块时短距离换位；仅用于搜索巡逻，不改变推完后的转向策略。"""
import math
import time
from fightcar.edge_stop import PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, sample_pair, stop_and_drain
from fightcar.models import WheelCommand
from fightcar.approach_test import MAX_FRAME_AGE_S, SETTLE_S
from fightcar.photo_confirmation import EdgeConfirmation


def configure_patrol(cfg):
    for key, value in dict(patrol_search_s=8., patrol_speed=300, patrol_forward_s=.5,
                           patrol_backoff_s=.4, patrol_turn_s=1.).items():
        cfg.setdefault(key,value)
    if type(cfg['patrol_speed']) is not int or not 1<=cfg['patrol_speed']<=512:
        raise ValueError('patrol_speed须为1～512')
    for key, low, high in [('patrol_search_s',.5,60),('patrol_forward_s',.1,2),
                           ('patrol_backoff_s',.05,1),('patrol_turn_s',.1,5)]:
        value=cfg[key]
        if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:
            raise ValueError(f'{key}须在{low}～{high}秒之间')


def patrol_step(cfg, motion, read_front, latest, apply, *, recover_only=False,
                clock=time.monotonic, sleep=time.sleep, log=print):
    active=cfg['front_photo']['active_level']
    sign=motion.get('forward_sign',1)

    def front_hit():
        levels=sample_pair(read_front,clock,'巡逻前光电',1)
        return active in levels

    def stopped_check():
        """停着复核，区分起步一帧跳变与持续触边。"""
        photo=cfg['front_photo']
        confirm=EdgeConfirmation((photo['left_io'],photo['right_io']),active,cfg.get('front_confirm_ms',20),log)
        clear_at=None
        clear_count=0
        deadline=clock()+.6
        while clock()<deadline:
            levels=sample_pair(read_front,clock,'起步复核前光电',1)
            if active not in levels:
                if clear_at is None:clear_at=clock()
                clear_count+=1
                if clear_count>=2 and clock()-clear_at>=cfg.get('front_confirm_ms',20)/1000:
                    return 'clear'
            else:
                clear_at,clear_count=None,0
            if confirm.update(levels,clock()):return 'edge'
            apply(STOP)
            sleep(PERIOD_S)
        raise SensorReadError('起步前光电反复跳变，无法确认台内，保持停车')

    def timed(wheels, seconds, guard_front, look_for_target=False):
        requested, ready=clock(),None
        try:
            while ready is None or clock()-ready<seconds:
                if guard_front and front_hit():
                    return 'edge'
                view=latest()
                if view is None or not 0<=clock()-view.timestamp<=MAX_FRAME_AGE_S:
                    raise SensorReadError('巡逻期间相机帧失效，停车')
                if look_for_target and view.distance_m is not None:
                    return 'target'
                if apply(wheels) and ready is None:ready=clock()
                if ready is None and clock()-requested>=STOP_TIMEOUT_S:
                    raise TimeoutError('巡逻运动指令未能发完')
                sleep(PERIOD_S)
            return 'done'
        finally:
            stop_and_drain(apply,clock,sleep)

    try:
        stop_and_drain(apply,clock,sleep)
        sleep(SETTLE_S)
        if recover_only:
            log('起步前出现触边读数，先保持停车复核')
            if stopped_check()=='clear':return True,'前光电已稳定恢复，继续搜索'
            result='edge'
        else:
            speed=sign*cfg['patrol_speed']
            log(f"未发现方块，巡逻前进{cfg['patrol_forward_s']:g}秒，控制值{cfg['patrol_speed']}；前光电持续检查")
            result=timed(WheelCommand(speed,speed),cfg['patrol_forward_s'],True,True)
        if result!='edge':
            return True,'发现目标，重新停稳锁定' if result=='target' else '巡逻短移完成，重新搜索'
        log('巡逻前光电触边，已停车，执行短退')
        speed=-sign*cfg['backoff_speed']
        timed(WheelCommand(speed,speed),cfg['patrol_backoff_s'],False)
        sleep(SETTLE_S)
        if stopped_check()!='clear':return False,'巡逻退回后前光电仍触边，停车'
        speed=cfg['cycle_turn_speed']*cfg['cycle_turn_direction']
        log(f"巡逻换方向{cfg['patrol_turn_s']:g}秒；转向中保留前光电检查")
        if timed(WheelCommand(speed,-speed),cfg['patrol_turn_s'],True)=='edge':
            return False,'巡逻转向再次触边，停车'
        return True,'巡逻避边完成，重新搜索'
    except SensorReadError as error:
        return False,str(error)
    finally:
        stop_and_drain(apply,clock,sleep)

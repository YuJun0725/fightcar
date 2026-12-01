"""推块前触边恢复：后方仍在台内时，退到前方恢复正常。"""
import math
import time
from fightcar.edge_stop import PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, sample_pair, stop_and_drain
from fightcar.models import WheelCommand
from fightcar.platform_state import RearPlatformFilter


def configure_recovery(cfg):
    cfg.setdefault('rear_confirm_ms',50)
    RearPlatformFilter(confirm_ms=cfg['rear_confirm_ms'])
    rear = cfg.setdefault('rear_platform',dict(left_io=6,right_io=4,on_level=0))
    for key in ('left_io','right_io'):
        if type(rear[key]) is not int or not 0<=rear[key]<=7:
            raise ValueError('rear_platform通道须为IO0～7')
    if rear['left_io']==rear['right_io'] or type(rear['on_level']) is not int or rear['on_level'] not in (0,1):
        raise ValueError('后方两路通道须不同，台内电平须为0或1')
    front=cfg['front_photo']
    if {rear['left_io'],rear['right_io']} & {front['left_io'],front['right_io']}:
        raise ValueError('前后光电通道不可重复')
    for key,default,low,high in [('front_recovery_timeout_s',3.,.1,10.),('front_clear_s',.1,.02,.5),('backoff_s',.4,.02,2.)]:
        v=cfg.setdefault(key,default)
        if type(v) not in (int,float) or not math.isfinite(v) or not low<=v<=high:
            raise ValueError(f'{key}须在{low}～{high}秒之间')
    if cfg['front_clear_s']>=cfg['front_recovery_timeout_s']:
        raise ValueError('前方恢复确认时间须小于后退超时')


def recover_front_edge(cfg, direction, read_front, read_rear, apply, *,
                       clock=time.monotonic, sleep=time.sleep, log=print):
    try:
        stop_and_drain(apply,clock,sleep)
        if read_rear is None:
            return False,'未接入后光电读数，保持停车'
        deadline=clock()+cfg['front_recovery_timeout_s']
        reverse=WheelCommand(-direction*cfg['backoff_speed'],-direction*cfg['backoff_speed'])
        rear_filter=RearPlatformFilter(cfg['rear_platform']['on_level'],cfg.get('rear_confirm_ms',50))
        def check_rear():
            rear=sample_pair(read_rear,clock,'后方台内光电',1)
            photo=cfg['rear_platform']
            safe=rear_filter.update(rear,clock())
            if safe is False:
                raise SensorReadError(f"后方不能确认台内：IO{photo['left_io']}={rear[0]}、"
                                      f"IO{photo['right_io']}={rear[1]}，要求均为{photo['on_level']}，停止后退")
            return safe

        segment=0
        while clock()<deadline:
            if deadline-clock()<cfg['backoff_s']:
                return False,'恢复超时余量不足再退完整一段，保持停车'
            segment+=1
            requested,finish=clock(),None
            log(f"第{segment}段后退：控制值{cfg['backoff_speed']}，持续{cfg['backoff_s']:g}秒；后方持续检查")
            while finish is None or clock()<finish:
                if clock()>=deadline:
                    return False,'后退恢复超时，保持停车'
                if check_rear() is None:
                    apply(STOP)
                    sleep(PERIOD_S)
                    continue
                if apply(reverse) and finish is None:
                    finish=clock()+cfg['backoff_s']
                if finish is None and clock()-requested>=STOP_TIMEOUT_S:
                    raise TimeoutError('前触边恢复指令未能发完')
                remaining=deadline-clock() if finish is None else min(deadline,finish)-clock()
                sleep(min(PERIOD_S,max(0.,remaining)))
            stop_and_drain(apply,clock,sleep)
            # 停稳后才看前方，不因倒车中的瞬间恢复提前截断这一段。
            if deadline-clock()<.12:
                return False,'后退恢复超时，保持停车'
            sleep(.12)
            clear_since=None
            count=0
            while clock()<deadline:
                if check_rear() is None:
                    apply(STOP)
                    sleep(PERIOD_S)
                    continue
                front=sample_pair(read_front,clock,'前光电',1)
                if cfg['front_photo']['active_level'] in front:
                    log(f"第{segment}段后前光电仍触边{front}，准备再退一段")
                    break
                if clear_since is None:clear_since=clock()
                count+=1
                if count>=2 and clock()-clear_since>=cfg['front_clear_s']:
                    return True,f'前光电已稳定恢复台内，完成{segment}段后退'
                apply(STOP)
                sleep(min(PERIOD_S,max(0.,deadline-clock())))
        return False,'后退恢复超时，前光电未稳定恢复，保持停车'
    except SensorReadError as error:
        return False,str(error)
    finally:
        stop_and_drain(apply,clock,sleep)

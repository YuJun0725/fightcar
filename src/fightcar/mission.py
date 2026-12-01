"""登台→清边→发现/锁定/靠近→可选推行/退回。单循环、单指令出口。"""

import logging
import time

from fightcar.approach import ApproachTask
from fightcar.behaviors.climb import ClimbBehavior
from fightcar.behaviors.enter_platform import EnterPlatformBehavior
from fightcar.config import edge_photo_config, push_config
from fightcar.control.safety import validate_command, validate_snapshot
from fightcar.perception.platform import PlatformPerception
from fightcar.push import PushTask

LOG = logging.getLogger('fightcar')


def run(config, hardware, source, clock=time.monotonic, sleep=time.sleep,
        start_on_platform=False, on_report=None):
    """on_report 仅输出诊断结果，控制器不会接收仿真真值。"""
    result = 1
    phase, owner = 'climb', None
    try:
        if edge_photo_config(config['sensors']) is None:
            raise ValueError('组合流程需要四角光电配置')
        source.start()
        hardware.open()
        started = clock()
        phase = 'approach' if start_on_platform else 'climb'
        owner = (ApproachTask(config, source, started, clock) if start_on_platform
                 else ClimbBehavior(config, started))
        perception = PlatformPerception(config)
        previous, last_log = None, float('-inf')
        while True:
            cycle = clock()
            if cycle-started >= config['runtime']['max_run_s']:
                raise TimeoutError('组合任务总时长超限')
            behavior = owner.behavior if phase in ('approach', 'push') else owner
            if hasattr(hardware, 'set_phase'):
                hardware.set_phase(phase)
            if hasattr(hardware, 'set_state'):
                hardware.set_state(behavior.state, cycle)
            if phase in ('approach', 'push') and hasattr(source, 'set_state'):
                source.set_state(behavior.state, cycle)
            snapshot = hardware.read()
            now = clock()
            validate_snapshot(snapshot, now, config)
            if now-started >= config['runtime']['max_run_s']:
                raise TimeoutError('采集期间组合任务总时长超限')
            command = (owner.tick(perception.observe(snapshot), now) if phase == 'climb'
                       else owner.tick(snapshot, now))
            now = clock()
            validate_snapshot(snapshot, now, config)
            if now-started >= config['runtime']['max_run_s']:
                raise TimeoutError('决策期间组合任务总时长超限')
            validate_command(command)
            ready = hardware.apply(command)
            if ready:
                owner.mark_applied(clock())
            edge_state = owner.avoidance.state if phase == 'approach' else ''
            key = (phase, behavior.state, edge_state)
            if key != previous or now-last_log >= config['runtime']['telemetry_s']:
                reason = owner.avoidance.reason if phase == 'approach' and owner.edge_command is not None else behavior.reason
                LOG.info('task=mission phase=%s state=%s edge=%s reason=%s wheels=(%s,%s) outputs_ready=%s',
                         phase, behavior.state, edge_state, reason,
                         command.wheels.left, command.wheels.right, ready)
                previous, last_log = key, now
            if behavior.done and ready:
                if behavior.state == 'fault':
                    break
                if phase == 'climb':
                    # 没有重开硬件/相机，停车发送完成后才交接控制权。
                    phase, owner = 'entry', EnterPlatformBehavior(config, behavior.direction, clock())
                elif phase == 'entry':
                    phase, owner = 'approach', ApproachTask(config, source, clock(), clock)
                elif phase == 'approach' and push_config(config)['enabled']:
                    guard = owner.guard
                    phase, owner = 'push', PushTask(config, source, behavior.target_id, clock(), clock, guard)
                else:
                    result = 0
                    break
            sleep(max(0.0, config['runtime']['period_s']-(clock()-cycle)))
    except KeyboardInterrupt:
        LOG.warning('组合任务中断，停车')
        result = 130
        if phase == 'push' and owner is not None:
            owner.behavior.fail('任务中断', clock())
    except Exception as error:
        LOG.error('组合任务停止：%s', error)
        if phase == 'push' and owner is not None:
            owner.behavior.fail(str(error), clock())
    finally:
        for resource in (hardware, source):
            try:
                resource.close()
            except Exception as error:
                LOG.error('退出清理失败：%s', error)
                result = 1
        if phase == 'push' and owner is not None:
            b = owner.behavior
            report = dict(target_id=b.target_id, state=b.state, outcome=b.outcome,
                          reason=b.reason, result=result)
            LOG.info('push_result=%s target=%s reason=%s', b.outcome, b.target_id, b.reason)
            if on_report is not None:
                on_report(report)
    return result

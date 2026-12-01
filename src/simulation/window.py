"""电脑端操作窗口；主线程绘图，后台运行原比赛主循环。"""

from datetime import datetime
import math
from pathlib import Path
import queue
import threading
import time

from direct.gui.DirectGui import DirectButton, DirectFrame, DirectLabel, DirectSlider
from direct.gui.OnscreenImage import OnscreenImage
from direct.gui import DirectGuiGlobals as DGG
from panda3d.core import Filename, TextNode, WindowProperties

from fightcar.config import follow_config
from fightcar.perception.target import level_position

from .config import ROOT, random_layout_config, CLIMB_SCENARIOS
from .scene import Scene
from .session import Session

SCENARIOS = [('mission','完整流程'),('push','台上推块'),('push-angled','斜放方块'),('approach','台上靠近'),
             ('front','前进登台'),('rear','倒退登台'),('edge','边缘保护'),('no-target','无目标停车'),
             ('follow','目标跟随')]
PHASES = {'ready':'等待开始','climb':'定位与登台','entry':'清出台边','approach':'识别与靠近',
          'push':'推行与退回','follow':'持续跟随目标','complete':'任务完成','fault':'保护停车','stopped':'已停止'}
STATES = {'initialize':'初始化','locate':'定位台阶','align':'摆正 / 对准','fine_align':'测距精调','prepare':'准备登台',
          'approach':'向目标移动','lift_leading':'前端支撑','retract':'收回支撑爪',
          'lift_trailing':'后端支撑','settle':'平稳登台','verify':'确认上台','complete':'完成',
          'stow':'收爪','advance':'驶入台内','search':'搜索方块','confirm':'锁定确认',
          'lost':'目标不可见','fault':'故障停车', 'prepare_push':'推行准备', 'close_in':'低速接近',
          'pushing':'推行方块', 'edge_stop':'触边停车', 'retreat':'低速退回', 'clear':'确认恢复',
          'follow':'向前跟随', 'hold':'保持距离', 'backoff':'后退保持距离'}


class Window:
    def __init__(self, cfg, robot, args):
        self.cfg, self.robot, self.args = cfg,robot,args
        self.requests = queue.Queue()
        self.scenario, self.vision = args.scenario,args.vision
        self.speed, self.drag, self.closed, self.saved = 1.0,None,False,False
        self.drive_speed_percent = 100
        self.target_mode, self.target_speed = None, None
        self.target_keys, self.target_drag, self.focused = set(), False, True
        angle = getattr(args,'climb_angle',None)
        initial = self.scenario if self.scenario in CLIMB_SCENARIOS else 'climb-angled'
        self.climb_angle = (cfg['scenarios'].get(initial,{}).get('start',[0,0,30])[2]
                            - CLIMB_SCENARIOS[initial] if angle is None else angle)
        self.random_layout = getattr(args,'randomize',None)
        if self.random_layout is None:
            self.random_layout = random_layout_config(cfg)['enabled'] or getattr(args,'seed',None) is not None
        self.notice, self.notice_until = '',0.0
        self.session = self._session(seed=getattr(args,'seed',None))
        self.scene = Scene(self.session.world,visible=True)
        self.base = self.scene.base
        props = WindowProperties(); props.setFixedSize(True); self.base.win.requestProperties(props)
        self.base.cam.node().getDisplayRegion(0).setDimensions(0,.71,0,1)
        self.base.camLens.setAspectRatio(1280*.71/800)
        font_path = Path('C:/Windows/Fonts/msyh.ttc')
        self.font = self.base.loader.loadFont(str(Filename.fromOsSpecific(str(font_path)))) if font_path.exists() else None
        self._ui()
        self.base.accept('space',self.toggle)
        self.base.accept('r',self.reset)
        self.base.accept('escape',self.close)
        self.base.accept('mouse1',self.begin_drag)
        self.base.accept('mouse1-up',lambda: setattr(self,'drag',None))
        self.base.accept('mouse3',self.begin_target_drag)
        self.base.accept('mouse3-up',lambda: setattr(self,'target_drag',False))
        for key in ('w','a','s','d','arrow_up','arrow_down','arrow_left','arrow_right'):
            self.base.accept(key,self.target_key,[key,True])
            self.base.accept(key+'-up',self.target_key,[key,False])
        self.base.accept('wheel_up',self.zoom,[-.3])
        self.base.accept('wheel_down',self.zoom,[.3])
        self.base.accept('window-event',self.window_event)
        self.base.taskMgr.add(self.update,'simulation-ui')
        if args.auto_start:
            self.toggle()

    def _session(self,seed=None):
        result = Session(self.cfg,self.robot,self.scenario,self.args.task,realtime=True,
                         renderer=self.request_image if self.vision == 'rendered' else None,
                         randomize=self.random_layout,seed=seed,
                         climb_angle=self.climb_angle if self.scenario in CLIMB_SCENARIOS else None)
        result.speed = self.speed
        result.set_drive_speed(self.drive_speed_percent)
        motion = result.world.target_motion
        if motion:
            if self.target_mode is not None:
                result.set_target_mode(self.target_mode)
            if self.target_speed is not None:
                result.set_target_speed(self.target_speed)
            self.target_mode, self.target_speed = motion.mode, motion.manual_speed
        return result

    def label(self,text,x,y,size=16,color=(.17,.22,.27,1)):
        options = dict(parent=self.base.pixel2d,text=text,pos=(x,0,-y),text_scale=size,
                       text_align=TextNode.ALeft,frameColor=(0,0,0,0),text_fg=color)
        if self.font: options['text_font'] = self.font
        return DirectLabel(**options)

    def button(self,text,x,y,width,callback):
        options = dict(parent=self.base.pixel2d,text=text,pos=(x,0,-y),
                       frameSize=(0,width,-34,0),text_scale=14,text_pos=(width/2,-22),
                       frameColor=(.88,.92,.93,1),text_fg=(.12,.22,.26,1),
                       relief=DGG.FLAT,command=callback)
        if self.font: options['text_font'] = self.font
        return DirectButton(**options)

    def _ui(self):
        DirectFrame(parent=self.base.pixel2d,frameSize=(909,1280,-800,0),frameColor=(.98,.99,1,1))
        DirectFrame(parent=self.base.pixel2d,frameSize=(0,909,-174,0),frameColor=(.94,.96,.97,1))
        DirectFrame(parent=self.base.pixel2d,frameSize=(0,909,-800,-724),frameColor=(.94,.96,.97,1))
        self.label('FightCar · 运动学实验场',28,38,23)
        self.label('拖动旋转视角  ·  滚轮缩放  ·  空格暂停  ·  R 重置',28,69,14)
        self.drive_speed_label = self.label('小车速度 100%',520,32,16)
        self.drive_reset_button = self.button('恢复100%',786,11,94,lambda:self.set_drive_speed(100))
        self.drive_slider = DirectSlider(parent=self.base.pixel2d,pos=(700,0,-60),
            range=(50,300),value=self.drive_speed_percent,scrollSize=5,pageSize=25,
            frameSize=(-180,180,-8,8),frameColor=(.78,.85,.87,1),relief=DGG.FLAT,
            thumb_frameSize=(-7,7,-10,10),thumb_frameColor=(.13,.43,.48,1),
            thumb_relief=DGG.FLAT,command=self.adjust_drive_speed)
        self.label('50%',520,80,11)
        self.label('300%',850,80,11)
        self.layout_title = self.label('方块摆放',28,112,14)
        self.layout_buttons = {
            True:self.button('随机',106,88,88,lambda:self.change_layout(True)),
            False:self.button('固定',204,88,88,lambda:self.change_layout(False))}
        self.new_layout_button = self.button('换一组',314,88,98,self.reset)
        self.replay_button = self.button('重跑本组',424,88,110,self.replay_layout)
        self.layout_label = self.label('',554,112,13)
        self.target_mode_buttons = {
            'auto':self.button('自动',106,88,88,lambda:self.change_target_mode('auto')),
            'manual':self.button('手动',204,88,88,lambda:self.change_target_mode('manual'))}
        self.target_speed_label = self.label('手动速度 8 cm/s',314,111,13)
        self.target_slider = DirectSlider(parent=self.base.pixel2d,pos=(558,0,-104),
            range=(1,20),value=(self.target_speed or .08)*100,scrollSize=1,pageSize=2,
            frameSize=(-110,110,-7,7),frameColor=(.78,.85,.87,1),relief=DGG.FLAT,
            thumb_frameSize=(-6,6,-9,9),thumb_frameColor=(.13,.43,.48,1),thumb_relief=DGG.FLAT,
            command=self.adjust_target_speed)
        self.target_hint = self.label('手动：WASD / 方向键 / 右键',685,110,12)
        self.label('流程测试',931,36,23)
        self.label('3.8 m 场地 / 2.4 m 擂台 / 6 cm 台阶',931,63,13)
        self.label('场景',931,89,14)
        self.scenario_buttons = {}
        for i,(key,title) in enumerate(SCENARIOS):
            self.scenario_buttons[key] = self.button(title,931+(i%2)*164,99+(i//2)*38,152,
                                                      lambda k=key:self.change_scenario(k))
        self.target_button = self.button('暂停目标',1095,251,152,self.toggle_target)
        self.label('斜角登台',28,156,14)
        for i,(key,title) in enumerate((('climb-angled','前向'),('climb-rear-angled','后向'))):
            self.scenario_buttons[key] = self.button(title,106+i*78,132,70,lambda k=key:self.change_scenario(k))
        self.label('偏角',272,156,14)
        self.angle_buttons = {}
        for i,angle in enumerate((-60,-45,-30,-15,0,15,30,45,60)):
            self.angle_buttons[angle] = self.button('{:+d}°'.format(angle) if angle else '0°',
                322+i*62,132,54,lambda a=angle:self.change_climb_angle(a))
        self.label('视觉输入',931,307,14)
        self.vision_buttons = {
            'ideal':self.button('理想位置',931,319,152,lambda:self.change_vision('ideal')),
            'rendered':self.button('AprilTag 识别',1095,319,152,lambda:self.change_vision('rendered'))}
        self.start_button = self.button('开始',931,364,98,self.toggle)
        self.button('重置',1040,364,98,self.reset)
        self.button('保存结果',1149,364,98,self.save)
        self.label('播放倍速',931,428,14)
        self.speed_buttons = {}
        for i,speed in enumerate((1,2,4)):
            self.speed_buttons[speed] = self.button(str(speed)+'×',1000+83*i,407,74,lambda s=speed:self.set_speed(s))
        self.status = self.label('',931,467,17)
        self.telemetry = self.label('',931,495,14)
        self.label('车载相机',931,622,14)
        # pixel2d 横纵同单位：使用完整的 4:3 视图，不裁切或拉伸。
        self.preview = OnscreenImage(parent=self.base.pixel2d,image=self.scene.camera_texture,
                                     pos=(1089,0,-714),scale=(104,1,78))
        self.note = self.label('',28,750,16)
        self.footer = self.label('几何触发 · 示例参数 · 不计算力和打滑',28,779,13)
        self._selection()

    def _selection(self):
        for values,current in ((self.scenario_buttons,self.scenario),(self.vision_buttons,self.vision),
                               (self.speed_buttons,self.speed),(self.layout_buttons,self.random_layout),
                               (self.target_mode_buttons,self.target_mode),
                               (self.angle_buttons,self.climb_angle if self.scenario in CLIMB_SCENARIOS else None)):
            for key,button in values.items():
                selected = key == current
                button['frameColor'] = (.13,.43,.48,1) if selected else (.88,.92,.93,1)
                button['text_fg'] = (1,1,1,1) if selected else (.12,.22,.26,1)
        w = self.session.world
        for widget in (*self.layout_buttons.values(),self.new_layout_button,self.replay_button,self.layout_label):
            (widget.hide if w.target_motion else widget.show)()
        for widget in (*self.target_mode_buttons.values(),self.target_speed_label,self.target_slider,self.target_hint):
            (widget.show if w.target_motion else widget.hide)()
        self.layout_title['text'] = '目标移动' if w.target_motion else '方块摆放'
        manual = w.target_motion and w.target_motion.mode == 'manual'
        self.target_slider['state'] = DGG.NORMAL if manual else DGG.DISABLED
        if w.target_motion:
            self.target_speed_label['text'] = '手动速度 {:.0f} cm/s'.format(w.target_motion.manual_speed*100)
        self.footer['text'] = ('WASD/方向键按当前视角移动，松键停；右键点台面移动至蓝色标记；左键拖动视角'
                               if manual else '几何触发 · 示例参数 · 不计算力和打滑')
        self.target_button['state'] = DGG.NORMAL if w.target_motion else DGG.DISABLED
        self.target_button['text'] = '继续目标' if w.target_motion and w.target_motion.paused else '暂停目标'
        allowed = w.scenario.get('randomize_blocks',True) and not w.scenario.get('hide_blocks',False)
        for button in self.layout_buttons.values():
            button['state'] = DGG.NORMAL if allowed else DGG.DISABLED
            if not allowed:
                button['frameColor'],button['text_fg'] = (.88,.92,.93,1),(.48,.52,.55,1)
        self.new_layout_button['state'] = DGG.NORMAL if w.randomized else DGG.DISABLED
        self.layout_label['text'] = ('布局编号 {}'.format(w.layout_seed) if w.randomized else
                                     ('固定测试布局' if allowed else '专项测试布局'))

    def request_image(self):
        session = self.session
        event, output = threading.Event(), []
        self.requests.put((session,event,output))
        while not event.wait(.02):
            if session.cancel.is_set():
                raise KeyboardInterrupt
        if isinstance(output[0],Exception):
            raise output[0]
        return output[0]

    def change_scenario(self,key):
        self.scenario = key
        self.reset()

    def toggle_target(self):
        self.clear_target_controls()
        self.session.toggle_target_motion()
        self._selection()

    def change_target_mode(self, mode):
        self.clear_target_controls()
        self.session.set_target_mode(mode)
        self.target_mode = mode
        self._selection()

    def adjust_target_speed(self):
        if not hasattr(self, 'target_slider'):
            return
        speed = round(self.target_slider.getValue()) / 100
        self.target_speed = speed
        self.session.set_target_speed(speed)
        self.target_speed_label['text'] = '手动速度 {:.0f} cm/s'.format(speed*100)

    def clear_target_controls(self):
        self.target_keys.clear()
        self.target_drag = False
        self.session.clear_target_input()

    def can_control_target(self):
        motion = self.session.world.target_motion
        return (self.focused and motion is not None and motion.mode == 'manual' and not motion.paused
                and self.session.thread is not None and not self.session.paused and not self.session.finished.is_set())

    def target_key(self, key, pressed):
        if pressed:
            if not self.can_control_target():
                return
            self.target_keys.add(key)
        else:
            self.target_keys.discard(key)
        self.update_target_keys()

    def update_target_keys(self):
        if not self.can_control_target():
            return
        keys = self.target_keys
        forward = int(bool(keys & {'w','arrow_up'})) - int(bool(keys & {'s','arrow_down'}))
        right = int(bool(keys & {'d','arrow_right'})) - int(bool(keys & {'a','arrow_left'}))
        yaw = math.radians(self.scene.orbit_yaw)
        self.session.set_target_input(direction=(-forward*math.cos(yaw)-right*math.sin(yaw),
                                                 -forward*math.sin(yaw)+right*math.cos(yaw)))

    def move_target_to_pointer(self):
        if not self.can_control_target():
            return
        p = self.scene_pointer()
        if p is not None:
            # 主画面只占窗口宽度71%，须换算为该相机的归一化坐标。
            point = self.scene.ground_point((p.x+1)/.71-1, p.y)
            if point is not None:
                self.target_keys.clear()
                self.session.set_target_input(goal=point)

    def begin_target_drag(self):
        if self.can_control_target() and self.scene_pointer() is not None:
            self.target_drag = True
            self.move_target_to_pointer()

    def change_climb_angle(self,angle):
        self.climb_angle = angle
        if self.scenario not in CLIMB_SCENARIOS:
            self.scenario = 'climb-angled'
        self.reset()

    def change_vision(self,key):
        self.vision = key
        self.reset(reuse_layout=True)

    def change_layout(self,randomize):
        if self.random_layout != randomize:
            self.random_layout = randomize
            self.reset()

    def replay_layout(self):
        self.reset(reuse_layout=True)
        self.toggle()

    def set_speed(self,speed):
        self.speed = self.session.speed = speed
        self._selection()

    def adjust_drive_speed(self):
        self.set_drive_speed(round(self.drive_slider.getValue()/5)*5)

    def set_drive_speed(self,percent):
        self.session.set_drive_speed(percent)
        self.drive_speed_percent = self.session.hardware.drive_speed_percent
        self.drive_speed_label['text'] = '小车速度 {}%'.format(self.drive_speed_percent)
        if abs(self.drive_slider.getValue()-self.drive_speed_percent) > .01:
            self.drive_slider['value'] = self.drive_speed_percent

    def toggle(self):
        self.clear_target_controls()
        if self.session.finished.is_set():
            self.reset()
        if self.session.thread is None:
            self.session.start()
        else:
            self.session.paused = not self.session.paused

    def reset(self,reuse_layout=False):
        self.clear_target_controls()
        seed = self.session.world.layout_seed if reuse_layout else None
        self.session.stop()
        self.session = self._session(seed=seed)
        self.scene.replace_world(self.session.world)
        self.saved = False
        self.notice_until = 0
        self.note['text'] = ''
        self._selection()

    def save(self):
        directory = ROOT/'measurements'/'simulation'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.session.save(directory/'result.json')
        self.scene.save(directory/'scene.png')
        self.notice = '已保存至 measurements/simulation/'+directory.name
        self.notice_until = time.monotonic()+4

    def scene_pointer(self):
        if self.base.mouseWatcherNode.hasMouse():
            p = self.base.mouseWatcherNode.getMouse()
            x, y = (p.x+1)*640, (1-p.y)*400
            if x < 909 and 174 < y < 724:
                return p
        return None

    def begin_drag(self):
        p = self.scene_pointer()
        if p is not None:
            self.drag = (p.x,p.y)

    def zoom(self,delta):
        if self.scene_pointer() is not None:
            self.scene.orbit_distance = max(2.5,min(9,self.scene.orbit_distance+delta))

    def update(self,task):
        if self.closed:
            return task.done
        while not self.requests.empty():
            session,event,output = self.requests.get_nowait()
            if session is self.session and not session.cancel.is_set():
                try:
                    output.append(self.scene.camera_image())
                except Exception as error:
                    output.append(error)
            else:
                output.append(RuntimeError('场景已重置'))
            event.set()
        if self.drag and self.base.mouseWatcherNode.hasMouse():
            p = self.base.mouseWatcherNode.getMouse()
            self.scene.orbit_yaw -= (p.x-self.drag[0])*120
            self.scene.orbit_pitch = max(15,min(85,self.scene.orbit_pitch+(p.y-self.drag[1])*90))
            self.drag = (p.x,p.y)
        if self.target_drag:
            self.move_target_to_pointer()
        elif self.target_keys:
            self.update_target_keys()
        self.scene.update()
        s,w = self.session,self.session.world.view()
        state = s.hardware.state or ''
        if s.finished.is_set() and s.push_report:
            state = s.push_report['state']
        self.status['text'] = PHASES.get(s.phase,s.phase)+'  ·  '+STATES.get(state,state)
        if s.avoidance not in ('idle','') and not s.finished.is_set():
            self.status['text'] = '边缘保护  ·  '+{'stop':'停车','move':'避让','settle':'恢复确认','fault':'保护停车'}.get(s.avoidance,s.avoidance)
        snap, cfg = s.snapshot,self.robot['sensors']
        gray = tuple(snap.adc[ch] for ch in cfg['gray_channels'])
        edge = ''.join('●' if snap.io[ch] == cfg['edge_photo']['active_level'] else '○'
                       for ch in cfg['edge_photo']['channels'])
        visible = (', '.join(p.target_id.replace('block:','') for p in s.source.frame.positions)
                   if s.source.frame else '') or '—'
        dropped = sum(b['dropped'] for b in w['blocks'])
        self.telemetry['text'] = ('仿真时间  {:.1f} s\n实际轮速指令  L {}  /  R {}\n灰度  {}  /  {}    光电  {}\n目标  {}\n场景记录：掉落 {} 块（独立验证）\n{}').format(
            w['time'],*w['wheels'],*gray,edge,visible,dropped,w['blocked'] or ('小车已掉台' if w['fell'] else ''))
        if s.task == 'follow':
            follow = follow_config(self.robot)
            frame = s.source.frame
            target = next((p for p in frame.positions if p.target_id in follow['target_ids']), None) if frame else None
            distance = ('{:.2f} m'.format(level_position(target.position_m, follow['camera_pitch_deg'])[2])
                        if target and w['time']-frame.timestamp <= follow['max_frame_age_s'] else '—')
            motion = s.world.target_motion
            motion_text = ('目标已暂停' if motion and motion.paused else
                           '目标受阻：'+motion.block_reason if motion and motion.blocked else
                           '手动移动目标' if motion and motion.mode == 'manual' else
                           '目标正在返回自动路径' if motion and motion.rejoining else '目标自动移动')
            lines = self.telemetry['text'].split('\n')
            lines[4:] = ['距离 {} / 设定 {:.2f} m'.format(distance, follow['distance_m']), motion_text]
            self.telemetry['text'] = '\n'.join(lines)
        self.start_button['text'] = ('重新开始' if s.finished.is_set() else
                                     ('开始' if s.thread is None else ('继续' if s.paused else '暂停')))
        if time.monotonic() < self.notice_until:
            self.note['text'] = self.notice
        elif s.finished.is_set() and s.push_report:
            self.note['text'] = s.push_report['reason']
        elif s.messages:
            msg = s.messages[-1]
            reason = msg.split('reason=')[-1].split(' wheels=')[0] if 'reason=' in msg else msg
            self.note['text'] = reason[:60]
        else:
            self.note['text'] = '点击开始运行当前布局' if s.thread is None else ''
        if s.finished.is_set() and not self.saved:
            self.saved = True
            if self.args.summary: s.save(self.args.summary)
            if self.args.screenshot:
                self.args.screenshot.parent.mkdir(parents=True,exist_ok=True)
                self.scene.save(self.args.screenshot)
            if self.args.auto_close:
                self.close()
                return task.done
        return task.cont

    def window_event(self,window):
        if not window.getProperties().getOpen():
            self.close()
        elif window == self.base.win:
            self.focused = window.getProperties().getForeground()
            if not self.focused:
                self.clear_target_controls()
                self.drag = None

    def close(self):
        if self.closed: return
        self.closed = True
        self.clear_target_controls()
        self.session.stop()
        self.base.taskMgr.stop()

    def run(self):
        try:
            self.base.run()
        finally:
            self.close()
            self.scene.close()

"""ID0偏边短推的保守几何检查；只基于当前可见方块，不输出电机指令。"""
import math


def segment_distance(point, start, end):
    dx,dz=end[0]-start[0],end[1]-start[1]
    length=dx*dx+dz*dz
    t=0. if length==0 else max(0.,min(1.,((point[0]-start[0])*dx+(point[1]-start[1])*dz)/length))
    return math.hypot(point[0]-start[0]-t*dx,point[1]-start[1]-t*dz)


def ground_point(xyz,pitch_deg):
    x,y,z=xyz;angle=math.radians(pitch_deg)
    return x,z*math.cos(angle)-y*math.sin(angle)


def vehicle_path_clearance(point,start,end,cfg,obstacle_radius):
    # 对平移路径使用车体矩形的包围扫掠区；旋转另外检查外接圆。
    left=min(start[0],end[0])-cfg['bumper_width_m']/2
    right=max(start[0],end[0])+cfg['bumper_width_m']/2
    back=min(start[1],end[1])-cfg['camera_rear_m']
    front=max(start[1],end[1])+cfg['camera_front_m']
    dx=max(left-point[0],0.,point[0]-right)
    dz=max(back-point[1],0.,point[1]-front)
    return math.hypot(dx,dz)-obstacle_radius-cfg['clearance_m']


def scene(record,cfg):
    if record.get('state')!='live' or record.get('pose_status')!='ready' or not record.get('center_geometry'):
        raise ValueError('相机或方块中心数据未就绪')
    result=[];accounted={}
    for block in record.get('blocks',[]):
        if (not isinstance(block.get('tag_ids'),(list,tuple)) or not block['tag_ids']
                or any(type(tag) is not int for tag in block['tag_ids'])
                or not isinstance(block.get('id'),str) or not block['id']):
            raise ValueError('方块身份字段无效')
        ids=set(block['tag_ids']);xyz=block['xyz_m']
        if len(xyz)!=3 or not all(type(v) in (int,float) and math.isfinite(v) and abs(v)<=5 for v in xyz) or xyz[2]<=0:
            raise ValueError('方块位置无效')
        point=ground_point(xyz,cfg['camera_pitch_deg'])
        if point[1]<=0:raise ValueError('方块不在有效前方平面')
        result.append(dict(key=block['id'],ids=sorted(ids),point=point,xyz=xyz))
        for tag in block['tag_ids']:accounted[tag]=accounted.get(tag,0)+1
    seen={}
    for tag in record.get('tags',[]):seen[tag['id']]=seen.get(tag['id'],0)+1
    for tag in {cfg['target_id'],*cfg['protected_ids']}:
        if seen.get(tag,0)>accounted.get(tag,0):
            raise ValueError(f'已识别ID{tag}但部分中心缺失，暂不运动')
    keys=[b['key'] for b in result]
    if len(set(keys))!=len(keys):raise ValueError('方块编号重复，无法区分目标')
    return result


def make_plan(blocks,cfg,target_key=None):
    candidates=[b for b in blocks if b['ids']==[cfg['target_id']]]
    if target_key is None:
        if not candidates:return dict(status='blocked',reason='没有可推的ID0方块')
        target=min(candidates,key=lambda b:math.hypot(*b['point']))
    else:
        target=next((b for b in candidates if b['key']==target_key),None)
        if target is None:return dict(status='blocked',reason='锁定的ID0方块丢失')
    obstacles=[b for b in blocks if b['key']!=target['key']]
    radius=cfg['block_edge_m']/math.sqrt(2)  # 方块在任意平面朝向的外接圆。
    body=math.hypot(max(cfg['camera_front_m'],cfg['camera_rear_m']),cfg['bumper_width_m']/2)
    margin=cfg['clearance_m'];t=target['point']
    pairs=[dict(key=b['key'],ids=b['ids'],distance_m=math.dist(target['xyz'],b['xyz'])) for b in obstacles]
    base=dict(target=target,obstacles=obstacles,pairs=pairs,block_radius_m=radius,body_radius_m=body)
    for b in obstacles:
        if math.dist(t,b['point'])<2*radius+margin:
            return dict(base,status='blocked',reason='目标与其他块过近或贴靠，无法保守保证只推动0')
    # 先到观察距离，不把远处的偏边接触计算当成可以直接横移的路线。
    if t[1]>cfg['inspect_distance_m']:
        distance=math.hypot(*t)
        travel=max(0.,distance-cfg['inspect_distance_m'])
        end=(t[0]*travel/distance,t[1]*travel/distance)
        if any(vehicle_path_clearance(b['point'],(0,0),end,cfg,radius)<0 for b in obstacles):
            return dict(base,status='blocked',reason='靠近观察位置的通道被其他方块占用')
        return dict(base,status='inspect',reason='先靠近观察',desired_x_m=0.,aim_deg=math.degrees(math.atan2(t[0],t[1])))
    offset=cfg['bumper_width_m']/2+cfg['block_edge_m']/2-cfg['contact_overlap_m']
    stop_z=cfg['camera_front_m']+radius+cfg['standoff_m']
    options=[]
    for label,wanted_x in [('正面',0.),('右前沿接触0左侧',offset),('左前沿接触0右侧',-offset)]:
        pre=(t[0]-wanted_x,max(0.,t[1]-stop_z))
        finish=(pre[0],pre[1]+cfg['push_probe_m'])
        clearances=[]
        for b in obstacles:
            clearances += [vehicle_path_clearance(b['point'],(0,0),pre,cfg,radius),
                           vehicle_path_clearance(b['point'],pre,finish,cfg,radius),
                           segment_distance(b['point'],t,(t[0],t[1]+cfg['push_probe_m']))-2*radius-margin]
        good=not clearances or min(clearances)>=0
        options.append(dict(label=label,desired_x_m=wanted_x,waypoint=pre,finish=finish,
                            feasible=good,clearance_m=min(clearances) if clearances else None))
    feasible=[o for o in options if o['feasible']]
    if not feasible:return dict(base,status='blocked',reason='车身或目标推行路径可能碰到其他方块',options=options)
    choice=next((o for o in feasible if o['desired_x_m']==0),None) or max(feasible,key=lambda o:o['clearance_m'])
    aim=math.degrees(math.atan2(t[0]-choice['desired_x_m'],t[1]))
    return dict(base,status='plan',reason='局部几何候选可行，仍需短行程实测',options=options,choice=choice,
                desired_x_m=choice['desired_x_m'],aim_deg=aim,stop_z_m=stop_z)

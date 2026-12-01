"""Panda3D 只负责画面，不启用物理引擎；所有运动来自 World。"""

import math
from pathlib import Path

import cv2
import numpy as np
from panda3d.core import (AmbientLight, DirectionalLight, Filename, Geom, GeomNode,
                          GeomTriangles, GeomVertexData, GeomVertexFormat, GeomVertexWriter,
                          LineSegs, PerspectiveLens, Point2, Point3, Texture, loadPrcFileData)
from direct.showbase.ShowBase import ShowBase


def mesh(parent, name, faces, color):
    data = GeomVertexData(name, GeomVertexFormat.getV3n3t2(), Geom.UHStatic)
    vertices, normals, uv = [GeomVertexWriter(data, field) for field in ('vertex', 'normal', 'texcoord')]
    triangles = GeomTriangles(Geom.UHStatic)
    index = 0
    for points, normal in faces:
        for point, tex in zip(points, ((0, 0), (1, 0), (1, 1), (0, 1))):
            vertices.addData3(*point); normals.addData3(*normal); uv.addData2(*tex)
        for k in range(1, len(points)-1):
            triangles.addVertices(index, index+k, index+k+1)
        index += len(points)
    geometry = Geom(data); geometry.addPrimitive(triangles)
    node = GeomNode(name); node.addGeom(geometry)
    result = parent.attachNewNode(node)
    result.setColor(*color, 1)
    return result


def plane(center, right, up, width, height):
    c, r, u = (np.asarray(a, dtype=float) for a in (center, right, up))
    points = [tuple(c+r*x*width/2+u*y*height/2) for x, y in ((-1,-1),(1,-1),(1,1),(-1,1))]
    return points, tuple(np.cross(r, u))


def box(parent, name, size, color, pos=(0,0,0)):
    x, y, z = size
    faces = [plane((x/2,0,0),(0,1,0),(0,0,1),y,z),
             plane((-x/2,0,0),(0,-1,0),(0,0,1),y,z),
             plane((0,y/2,0),(-1,0,0),(0,0,1),x,z),
             plane((0,-y/2,0),(1,0,0),(0,0,1),x,z),
             plane((0,0,z/2),(1,0,0),(0,1,0),x,y),
             plane((0,0,-z/2),(-1,0,0),(0,1,0),x,y)]
    node = mesh(parent, name, faces, color)
    node.setPos(*pos)
    return node


def wheel(parent, radius, width):
    faces = []
    for i in range(24):
        a, b = 2*math.pi*i/24, 2*math.pi*(i+1)/24
        ca, sa, cb, sb = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
        faces.append(([(radius*ca,-width/2,radius*sa),(radius*ca,width/2,radius*sa),
                       (radius*cb,width/2,radius*sb),(radius*cb,-width/2,radius*sb)],
                      ((ca+cb)/2,0,(sa+sb)/2)))
        for side in (-1,1):
            points = [(0,side*width/2,0),(radius*ca,side*width/2,radius*sa),(radius*cb,side*width/2,radius*sb)]
            if side == 1: points.reverse()
            faces.append((points,(0,side,0)))
    n = mesh(parent,'wheel',faces,(.10,.13,.16))
    n.setTwoSided(True)
    for side in (-1,1):
        box(n,'hub',(.018,.002,radius*1.5),(.72,.77,.8),(0,side*(width/2+.001),0))
    return n


class Scene:
    def __init__(self, world, visible=False):
        loadPrcFileData('', '\n'.join([
            'window-title FightCar - 3D simulation', 'win-size 1280 800',
            'audio-library-name null', 'sync-video true', 'show-frame-rate-meter false',
            'textures-power-2 none', 'framebuffer-srgb false', 'notify-level warning']))
        self.base = ShowBase(windowType='onscreen' if visible else 'offscreen')
        self.base.disableMouse()
        self.base.setBackgroundColor(.92,.94,.96,1)
        self.base.camLens.setNearFar(.02,100)
        self.base.camLens.setFov(52)
        self.world, self.root = world, self.base.render.attachNewNode('simulation')
        self._build()
        c = world.cfg['camera']
        self.camera_texture = Texture('virtual camera')
        self.buffer = self.base.win.makeTextureBuffer('virtual camera', c['width'], c['height'], self.camera_texture, True)
        self.buffer.setClearColor((.92,.94,.96,1)); self.buffer.setSort(-100)
        lens = PerspectiveLens(); lens.setAspectRatio(c['width']/c['height'])
        lens.setFov(c['horizontal_fov_deg']); lens.setNearFar(.02,20)
        self.virtual_camera = self.base.makeCamera(self.buffer, lens=lens, scene=self.base.render)
        self.virtual_camera.reparentTo(self.base.render)
        self.orbit_yaw, self.orbit_pitch, self.orbit_distance = -125, 43, 7.0
        self.update()
        self.base.graphicsEngine.renderFrame()

    def _build(self):
        w, a, v = self.world, self.world.cfg['arena'], self.world.v
        self.root.setLightOff()
        self.root.setTwoSided(False)
        box(self.root,'floor',(a['outer_size_m']+.12,a['outer_size_m']+.12,.035),(.13,.16,.19),(0,0,-.022))
        box(self.root,'platform',(a['platform_size_m'],)*2+(a['platform_height_m'],),(.69,.72,.74),(0,0,a['platform_height_m']/2))
        box(self.root,'center',(.30,.30,.002),(.7,.17,.18),(0,0,a['platform_height_m']+.001))
        for side, color in ((-1,(.12,.40,.85)),(1,(.95,.69,.12))):
            box(self.root,'start',(.40,.50,.002),color,(side*1.60,0,.001))
        outer = a['outer_size_m']/2
        for lower, upper, name in w.arena_boxes():
            if name == 'fence':
                box(self.root,name,tuple(b-a for a,b in zip(lower,upper)),(.23,.26,.29),
                    tuple((a+b)/2 for a,b in zip(lower,upper)))
        grid = LineSegs(); grid.setColor(.60,.64,.67,1); grid.setThickness(1)
        half = a['platform_size_m']/2
        for i in range(-5,6):
            p = i*.2
            grid.moveTo(-half,p,a['platform_height_m']+.001); grid.drawTo(half,p,a['platform_height_m']+.001)
            grid.moveTo(p,-half,a['platform_height_m']+.001); grid.drawTo(p,half,a['platform_height_m']+.001)
        self.root.attachNewNode(grid.create())
        self.block_nodes = {}
        for b in w.blocks:
            self._block(b)
        self.car = self.root.attachNewNode('car')
        r = v['wheel_radius_m']
        body = box(self.car,'body',(v['length_m']-.02,v['width_m']-.065,.065),(.13,.39,.48),(0,0,r+.033))
        box(self.car,'top',(.19,.15,.018),(.20,.55,.61),(0,0,r+.074))
        box(self.car,'front bumper',(.018,.19,.024),(.96,.53,.2),(v['length_m']/2-.008,0,r+.014))
        box(self.car,'camera',(.035,.05,.03),(.10,.14,.19),(w.cfg['camera']['forward_m'],0,w.cfg['camera']['height_m']))
        height = w.cfg['camera']['height_m']
        box(self.car,'camera mount',(.012,.012,max(.01,height-.12)),(.28,.32,.34),
            (w.cfg['camera']['forward_m'],0,(height+.12)/2))
        self.wheels, self.claws = [], []
        for f in (1,-1):
            for side in (1,-1):
                wh = wheel(self.car,r,.04)
                wh.setPos(f*v['wheelbase_m']/2,side*v['track_m']/2,r)
                self.wheels.append((wh,0 if side == 1 else 1))
                claw = self.car.attachNewNode('claw hinge')
                claw.setPos(f*(v['length_m']/2-.01),side*.075,r+.02)
                reach = v['claw_reach_m']
                box(claw,'claw',(reach+.02,.018,.016),(.89,.57,.19),(f*reach/2,0,0))
                self.claws.append((claw,0 if f == 1 else 1,f))
        self.probes = []
        for i in range(4):
            self.probes.append(box(self.root,'edge sensor',(.018,.018,.009),(.10,.70,.46)))
        ambient = AmbientLight('ambient'); ambient.setColor((.65,.65,.65,1))
        amb = self.root.attachNewNode(ambient)
        sun = DirectionalLight('sun'); sun.setColor((.6,.6,.6,1))
        sunlight = self.root.attachNewNode(sun); sunlight.setHpr(-30,-60,0)
        self.car.clearLight(); self.car.setLight(amb); self.car.setLight(sunlight)
        self.path_node = None

    def replace_world(self, world):
        self.root.removeNode()
        self.world = world
        self.root = self.base.render.attachNewNode('simulation')
        self._build()
        self.update()

    def _block(self, b):
        c = self.world.cfg['camera']
        x, y = b['xy_m']; size = b['size_m']; z = b['base_m']+size/2
        root = self.root.attachNewNode('block:'+b['id']); root.setPos(x,y,z)
        root.setH(b['yaw_deg'])
        self.block_nodes[b['id']] = root
        box(root,'cube',(size,)*3,b['color'])
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,'DICT_APRILTAG_'+c['family'][3:]))
        face_axes = [((1,0,0),(0,1,0),(0,0,1)),((-1,0,0),(0,-1,0),(0,0,1)),
                     ((0,1,0),(-1,0,0),(0,0,1)),((0,-1,0),(1,0,0),(0,0,1)),
                     ((0,0,1),(1,0,0),(0,1,0)),((0,0,-1),(-1,0,0),(0,1,0))]
        # 黑框 .12m，白边每侧 .01m。相机标定使用黑框，不把白边算进去。
        border = max(2, round(240*(size*.93/c['tag_size_m']-1)/2))
        full = c['tag_size_m']*(240+2*border)/240
        for tag, (normal,right,up) in zip(b['tag_ids'],face_axes):
            pixels = cv2.aruco.generateImageMarker(dictionary,tag,240)
            pixels = cv2.copyMakeBorder(pixels,border,border,border,border,cv2.BORDER_CONSTANT,value=255)
            texture = Texture('tag '+str(tag))
            texture.setup2dTexture(pixels.shape[1],pixels.shape[0],Texture.TUnsignedByte,Texture.FRgb8)
            rgb = np.repeat(pixels[:,:,None],3,axis=2)
            texture.setRamImage(np.flipud(rgb).tobytes())
            texture.setMagfilter(Texture.FTNearest); texture.setMinfilter(Texture.FTLinear)
            center = tuple(n*(size/2+.0005) for n in normal)
            face = mesh(root,'AprilTag '+str(tag),[plane(center,right,up,full,full)],(1,1,1))
            face.setTexture(texture); face.setLightOff()

    def update(self):
        w = self.world.view()
        for b in w['blocks']:
            self.block_nodes[b['id']].setPos(*b['xy_m'], b['base_m']+b['size_m']/2)
            self.block_nodes[b['id']].setH(b['yaw_deg'])
        self.car.setPos(w['x'],w['y'],w['base'])
        self.car.setHpr(math.degrees(w['yaw']),0,-math.degrees(w['pitch']))
        for wheel_node, side in self.wheels:
            wheel_node.setR(math.degrees(w['wheel_angles'][side]))
        for claw, axle, sign in self.claws:
            claw.setR(sign*(40 if w['claws'][axle] else -45))
        for node, point in zip(self.probes,w['sensor_points']):
            on = self.world.on_stage(*point)
            node.setPos(point[0],point[1],w['base']+.005)
            node.setColor(*((.08,.75,.48,1) if on else (.94,.22,.20,1)))
        eye, yaw = w['camera']
        self.virtual_camera.setPos(*eye)
        pitch = math.radians(self.world.cfg['camera'].get('pitch_deg', 0))
        self.virtual_camera.lookAt(eye[0]+math.cos(yaw)*math.cos(pitch),
                                   eye[1]+math.sin(yaw)*math.cos(pitch), eye[2]-math.sin(pitch))
        az, el, d = math.radians(self.orbit_yaw), math.radians(self.orbit_pitch), self.orbit_distance
        self.base.camera.setPos(d*math.cos(el)*math.cos(az),d*math.cos(el)*math.sin(az),d*math.sin(el))
        self.base.camera.lookAt(0,0,0)
        if self.path_node is not None:
            self.path_node.removeNode()
        line = LineSegs(); line.setColor(.08,.62,.57,1); line.setThickness(2)
        for i,p in enumerate(w['path']):
            (line.moveTo if i == 0 else line.drawTo)(*p)
        if w['target_goal']:
            x, y = w['target_goal']
            z = self.world.cfg['arena']['platform_height_m']+.003
            line.setColor(.10,.35,.90,1)
            line.moveTo(x-.04,y,z); line.drawTo(x+.04,y,z)
            line.moveTo(x,y-.04,z); line.drawTo(x,y+.04,z)
        self.path_node = self.root.attachNewNode(line.create())

    def ground_point(self, x, y):
        """观察相机归一化坐标对应的台面位置；不依赖车载相机。"""
        near, far = Point3(), Point3()
        if not self.base.camLens.extrude(Point2(x, y), near, far):
            return None
        near = self.base.render.getRelativePoint(self.base.cam, near)
        far = self.base.render.getRelativePoint(self.base.cam, far)
        if abs(far.z-near.z) < 1e-8:
            return None
        t = (self.world.cfg['arena']['platform_height_m']-near.z)/(far.z-near.z)
        if not 0 <= t <= 1:
            return None
        point = (near.x+t*(far.x-near.x), near.y+t*(far.y-near.y))
        return point if self.world.on_stage(*point) else None

    def camera_image(self):
        self.update()
        self.base.graphicsEngine.renderFrame()
        c = self.world.cfg['camera']
        raw = self.camera_texture.getRamImageAs('BGR')
        return np.frombuffer(raw,dtype=np.uint8).reshape(c['height'],c['width'],3)[::-1].copy()

    def save(self, path):
        path = Path(path).resolve()
        path.parent.mkdir(parents=True,exist_ok=True)
        self.update(); self.base.graphicsEngine.renderFrame(); self.base.graphicsEngine.renderFrame()
        name = str(Filename.fromOsSpecific(str(path)))
        if not self.base.screenshot(namePrefix=name,defaultFilename=False):
            raise OSError('无法保存仿真截图：'+str(path))

    def close(self):
        self.base.destroy()

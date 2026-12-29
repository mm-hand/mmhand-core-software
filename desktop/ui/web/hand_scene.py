"""hand_scene.py - shared read-only URDF hand scene for the Hand and Contact pages.

职责：解析左右手 URDF、注册网格静态路由、按模型规格建手、更新关节原点和角度。
线程：NiceGUI 页面事件循环；只读 URDF 资源和场景对象。
输入：scene 元素、每个模型的颜色/透明度/原点修正/可选 link 回调。
输出：可直接 apply 角度的模型组。
状态所有权：只拥有本场景的模型组和显示缓存。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
from __future__ import annotations

from functools import cache
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from nicegui import app, ui

from desktop.core.kinematics import JOINT_NAMES
from desktop.paths import hand_urdf_path

# Matching finger bases in the two URDFs satisfy y_right = 0.067699704 - y_left.
PALM_Y_SUM = 0.067699704
# Fingers extend along +X. A 30-degree side view separates the thumb from the palm.
CAMERA = dict(x=-0.02225, y=0.201, z=-0.363, look_at_x=-0.02225,
              look_at_y=0.011, look_at_z=-0.0339,
              up_x=1.0, up_y=0.0, up_z=0.0)
FOV = 42
SCENE = dict(width=1200, height=620)


def _vec(text, default):
    return tuple(float(value) for value in (text or default).split())


@cache
def _register_meshes(hand_side):
    route = f'/hand-meshes/{hand_side}'
    app.add_static_files(route, hand_urdf_path(hand_side).parent.parent / 'meshes')
    return route


def camera_pose(hand_side='left'):
    if hand_side == 'right':
        return dict(CAMERA, y=PALM_Y_SUM - CAMERA['y'], look_at_y=PALM_Y_SUM - CAMERA['look_at_y'])
    return CAMERA.copy()


def make_camera(hand_side='left'):
    camera = ui.scene.perspective_camera(fov=FOV, near=0.01)
    for key, value in camera_pose(hand_side).items():
        setattr(camera, key, value)
    return camera


@cache
def _tree(hand_side):
    urdf = ET.parse(hand_urdf_path(hand_side)).getroot()
    indices = {name: i for i, name in enumerate(JOINT_NAMES)}
    links = {element.attrib['name']: element for element in urdf.findall('link')}
    joints = urdf.findall('joint')
    children = {joint.find('child').attrib['link'] for joint in joints}
    roots = set(links) - children
    by_parent = {}
    for joint in joints:
        by_parent.setdefault(joint.find('parent').attrib['link'], []).append(joint)
    return links, roots, by_parent, indices


def rotation_from_force(force):
    direction = np.asarray(force, float)
    norm = float(np.linalg.norm(direction))
    if not math.isfinite(norm) or norm <= 1e-9:
        return None, 0.0
    y = direction / norm
    helper = np.array([1.0, 0.0, 0.0]) if abs(y[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(helper, y)
    x /= max(np.linalg.norm(x), 1e-9)
    z = np.cross(x, y)
    return np.column_stack([x, y, z]).tolist(), norm


def add_force_arrow(scene, parent, points):
    x, y, _ = points.mean(axis=0)
    with parent, scene.group().move(x, y, points[:, 2].max() + 0.001):
        with scene.group() as arrow:
            scene.cylinder(0.001, 0.001, 0.7).move(0, 0.35, 0).material('#334155')
            scene.cylinder(0, 0.0024, 0.3).move(0, 0.85, 0).material('#334155')
    arrow.visible(False)
    return arrow


def draw_force_arrow(arrow, force):
    rotation, magnitude = (None, 0.0) if force is None else rotation_from_force(force)
    if rotation is not None:
        arrow.rotate_R(rotation).scale(1, min(0.02, 0.005 + 0.00012 * magnitude), 1)
    arrow.visible(rotation is not None)


class HandScene:
    """One scene, any number of hand models that share the same URDF tree."""

    def __init__(self, scene, hand_side='left'):
        self.scene = scene
        self.mesh_route = _register_meshes(hand_side)
        self.links, self.roots, self.by_parent, self.indices = _tree(hand_side)
        self.models = {}

    def add_model(self, name, color, opacity, origins=None, on_link=None):
        motors, origin_groups, meshes = [], {}, {}
        with self.scene:
            with self.scene.group() as group:
                for root in self.roots:
                    self._add_link(root, color, opacity, origins or {},
                                   motors, origin_groups, meshes, on_link)
        self.models[name] = {'group': group, 'motors': motors,
                             'origin_groups': origin_groups, 'meshes': meshes,
                             'origins': dict(origins or {}),
                             'color': color, 'opacity': opacity}

    def _add_link(self, name, color, opacity, origins, motors, origin_groups,
                  meshes, on_link):
        link = self.links[name]
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            origin = visual.find('origin')
            xyz = _vec(origin.get('xyz') if origin is not None else None, '0 0 0')
            rpy = _vec(origin.get('rpy') if origin is not None else None, '0 0 0')
            scale = _vec(mesh.get('scale'), '1 1 1')
            item = self.scene.stl(self.mesh_route + '/' + Path(mesh.attrib['filename']).name) \
                .move(*xyz).rotate(*rpy).scale(*scale) \
                .material(color, opacity=opacity)
            meshes.setdefault(name, []).append(item)
        for joint in self.by_parent.get(name, []):
            origin = joint.find('origin')
            xyz = _vec(origin.get('xyz') if origin is not None else None, '0 0 0')
            rpy = _vec(origin.get('rpy') if origin is not None else None, '0 0 0')
            override = origins.get(joint.attrib['name'])
            if override:
                xyz, rpy = tuple(override['xyz']), tuple(override['rpy'])
            axis_node = joint.find('axis')
            axis = _vec(axis_node.get('xyz') if axis_node is not None else None,
                        '1 0 0')
            child = joint.find('child').attrib['link']
            with self.scene.group().move(*xyz).rotate(*rpy) as origin_group:
                origin_groups[joint.attrib['name']] = (origin_group, xyz, rpy)
                with self.scene.group() as rotation:
                    index = self.indices.get(joint.attrib['name'])
                    if index is not None:
                        motors.append((index, axis, rotation))
                    if on_link is not None:
                        on_link(child, rotation)
                    self._add_link(child, color, opacity, origins, motors,
                                   origin_groups, meshes, on_link)

    def set_link_color(self, name, link_names, color):
        """Recolor the meshes of specific URDF links on one model."""
        model = self.models[name]
        for link in link_names:
            for item in model['meshes'].get(link, ()):
                item.material(color, opacity=model['opacity'])

    def set_origins(self, name, origins):
        """原地更新关节原点；返回是否真的变了。"""
        model = self.models[name]
        origins = origins or {}
        if origins == model['origins']:
            return False
        for joint_name, (group, xyz, rpy) in model['origin_groups'].items():
            override = origins.get(joint_name)
            if override:
                group.move(*override['xyz']).rotate(*override['rpy'])
            else:
                group.move(*xyz).rotate(*rpy)
        model['origins'] = dict(origins)
        return True

    def apply(self, name, angles):
        for index, axis, rotation in self.models[name]['motors']:
            value = angles[index] if index < len(angles) else None
            if value is None:
                continue
            try:
                value = float(value)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(value):
                continue
            x, y, z = axis
            norm = math.sqrt(x * x + y * y + z * z)
            if norm == 0:
                continue
            x, y, z = x / norm, y / norm, z / norm
            angle = math.radians(value)
            c, s = math.cos(angle), math.sin(angle)
            t = 1 - c
            rotation.rotate_R([
                [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])

    def show(self, name, visible):
        self.models[name]['group'].visible(visible)

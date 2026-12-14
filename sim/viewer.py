"""Main-thread GLFW window. The UI advances the same 50 Hz loop as headless trials."""
from dataclasses import replace
import time

import glfw
import mujoco as mj
import numpy as np
from PIL import Image

from .display import VIEWS, camera, options, panel
from .engine import Experiment
from .model import CONTROL_DT, MAX_SPEED, MAX_YAW
from .tasks import Task, WAVES, clamp


PRESETS = (Task('idle'), Task('demo'), Task('manual'), Task('brake', delay_ms=100), Task('duet'),
           Task('push', push_n=1.), Task('slope'), Task('threshold'), Task('spin'), Task('goto', seed=7))


class Viewer:
    def __init__(self, task, cfg):
        self.cfg = cfg
        self.paused = self.proxies = False
        self.view = 0
        self.orbit = [145., -24., .73]
        self.context = None
        self.load(task)

    def load(self, task):
        self.e = Experiment(task, replace(self.cfg, arms=task.name in WAVES), visual=True)
        self.scene = mj.MjvScene(self.e.model, maxgeom=1000)
        self.close()
        self.context = mj.MjrContext(self.e.model, mj.mjtFontScale.mjFONTSCALE_100)
        self.paused = False
        self.elapsed = 0.

    def close(self):
        if self.context is not None:
            self.context.free()
            self.context = None

    def key(self, key):
        if glfw.KEY_0 <= key <= glfw.KEY_9:
            self.load(PRESETS[key-glfw.KEY_0])
        elif key == glfw.KEY_SPACE:
            self.paused = not self.paused
        elif key == glfw.KEY_R:
            self.e.reset()
            self.paused, self.elapsed = False, 0.
        elif key == glfw.KEY_V:
            self.view = (self.view+1) % len(VIEWS)
        elif key == glfw.KEY_C:
            self.proxies = not self.proxies

    def advance(self, dt, down):
        if self.paused or self.e.done:
            return
        if self.e.task.name == 'manual':
            drive = (down(glfw.KEY_W) or down(glfw.KEY_UP)) - (down(glfw.KEY_S) or down(glfw.KEY_DOWN))
            turn = (down(glfw.KEY_A) or down(glfw.KEY_LEFT)) - (down(glfw.KEY_D) or down(glfw.KEY_RIGHT))
            self.e.policy.manual = drive*MAX_SPEED, turn*MAX_YAW
        self.elapsed += min(dt, .1)
        while self.elapsed >= CONTROL_DT and not self.e.done:
            self.e.advance()
            self.elapsed -= CONTROL_DT
        if self.e.done:
            print(self.e.task.name, self.e.result()['failures'] or 'within simulated limits', flush=True)

    def draw(self, width, height):
        mode = VIEWS[self.view]
        cam = camera(self.e, mode, *self.orbit)
        opt = options(self.proxies and mode != 'bow')
        mj.mjv_updateScene(self.e.model, self.e.data, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, self.scene)
        side = min(round(height*320/720), width//3)
        viewport = mj.MjrRect(0, 0, width-side, height)
        mj.mjr_render(viewport, self.scene, self.context)
        image = panel(self.e, mode, paused=self.paused, proxies=self.proxies and mode != 'bow')
        rgb = image.resize((side, height), Image.Resampling.BILINEAR)
        # MuJoCo clips glDrawPixels to the last render viewport on macOS.
        strip = mj.MjrRect(width-side, 0, side, height)
        mj.mjr_rectangle(strip, 0., 0., 0., 1.)
        mj.mjr_drawPixels(np.asarray(rgb)[::-1].ravel(), None, strip, self.context)


def launch(task, cfg, frames=None):
    if frames is not None and frames < 1:
        raise ValueError('Frame limit must be positive')
    if not glfw.init():
        raise RuntimeError('GLFW requires a desktop session. Use "run" for headless physics.')
    viewer = window = None
    try:
        glfw.window_hint(glfw.COCOA_RETINA_FRAMEBUFFER, glfw.FALSE)
        window = glfw.create_window(1200, 720, 'JoJo A1   /   MuJoCo', None, None)
        if not window:
            raise RuntimeError('Could not create OpenGL window')
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        glfw.set_window_size_limits(window, 900, 540, glfw.DONT_CARE, glfw.DONT_CARE)
        viewer = Viewer(task, cfg)
        keys = []

        def on_key(window, key, scancode, action, mods):
            if action == glfw.PRESS:
                keys.append(key)

        def scroll(window, dx, dy):
            viewer.view = 0
            viewer.orbit[2] = max(.38, min(4., viewer.orbit[2]*.91**clamp(dy, 10)))

        def down(key):
            return glfw.get_key(window, key) == glfw.PRESS

        glfw.set_key_callback(window, on_key)
        glfw.set_scroll_callback(window, scroll)
        last = time.monotonic()
        x, y = glfw.get_cursor_pos(window)
        count = 0
        while not glfw.window_should_close(window):
            glfw.poll_events()
            for key in keys:
                if key == glfw.KEY_ESCAPE:
                    return
                viewer.key(key)
            keys.clear()
            width, height = glfw.get_framebuffer_size(window)
            if min(width, height) < 3 or glfw.get_window_attrib(window, glfw.ICONIFIED):
                glfw.wait_events_timeout(.1)
                last = time.monotonic()
                continue
            nx, ny = glfw.get_cursor_pos(window)
            if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
                viewer.view = 0
                viewer.orbit[0] -= (nx-x)*.33
                viewer.orbit[1] = min(-3., max(-89., viewer.orbit[1]+(ny-y)*.25))
            x, y = nx, ny
            now = time.monotonic()
            viewer.advance(now-last, down)
            last = now
            viewer.draw(width, height)
            glfw.swap_buffers(window)
            count += 1
            if frames and count >= frames:
                print(f'{count} frames, t={viewer.e.data.time:.3f} s, {width}x{height}')
                return
    finally:
        if viewer is not None:
            viewer.close()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()

"""Render an actual A3 grasp (1x real-time) and room demo (3x) recording."""
import math
import subprocess

import mujoco as mj
from PIL import Image

from .display import camera, options, panel
from .engine import Experiment
from .model import verify_assets
from .suite import write_json
from .tasks import Task, heading


def shot_demo(e):
    t = e.data.time
    yaw = math.degrees(heading(e.data.qpos))
    if t < 4:
        return 'follow', camera(e, azimuth=yaw+157, elevation=-16, distance=.69)
    if t < 13 or 22 <= t < 31:
        return 'room', camera(e, 'room')
    if t < 22:
        return 'side', camera(e, azimuth=-90, elevation=-14, distance=.85)
    return 'follow', camera(e, azimuth=yaw+151+2.5*(t-31), elevation=-13, distance=.67)


def shot_grasp(e):
    t = e.data.time
    yaw = math.degrees(heading(e.data.qpos))
    az = yaw + 130 + 6.0*min(t, 5.)
    return 'follow', camera(e, azimuth=az, elevation=-18, distance=.66)


def _record(task_name, folder, stem, stride, shot_fn, still_frame):
    e = Experiment(Task(task_name), visual=True)
    cmd = ['ffmpeg', '-n', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', '1280x720', '-r', '25', '-i', '-', '-c:v', 'libx264', '-crf', '18',
           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(folder/(stem+'.mp4'))]
    opt = options()
    count = 0
    with mj.Renderer(e.model, height=720, width=960) as renderer, subprocess.Popen(cmd, stdin=subprocess.PIPE) as pipe:
        while not e.done:
            for _ in range(stride):
                e.advance()
            name, cam = shot_fn(e)
            renderer.update_scene(e.data, camera=cam, scene_option=opt)
            frame = Image.new('RGB', (1280, 720))
            frame.paste(Image.fromarray(renderer.render()))
            frame.paste(panel(e, name, movie=True), (960, 0))
            pipe.stdin.write(frame.tobytes())
            count += 1
            if count == still_frame:
                frame.save(folder/(stem+'.png'))
    if pipe.returncode:
        raise RuntimeError(f'ffmpeg exited with {pipe.returncode}')
    result = e.result()
    write_json(folder/(stem+'.json'), result)
    if not result['passed']:
        raise RuntimeError(f'{task_name}: {result["failures"]}')
    print(f'{stem}: {count} frames, {e.data.time:.2f} simulated seconds')


def render(folder):
    verify_assets()
    folder.mkdir(parents=True, exist_ok=False)
    _record('grasp', folder, 'grasp', 2, shot_grasp, 185)
    _record('demo', folder, 'demo', 6, shot_demo, 7)

import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "src/robo_sim/robots/models/boba.urdf"
DT = 0.005
ROBOT_HEIGHT = 0.105


def configure_bullet_view(physics):
    physics.configureDebugVisualizer(physics.COV_ENABLE_GUI, 0)
    physics.configureDebugVisualizer(physics.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
    physics.configureDebugVisualizer(physics.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
    physics.configureDebugVisualizer(physics.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)
    physics.configureDebugVisualizer(lightPosition=[-.5, 1.2, 7], shadowMapIntensity=.68)


class Playback:
    def __init__(self, speed):
        self.speed = speed
        self.started = None

    def frame_due(self, tick, step):
        interval = max(1, round(self.speed / (30 * step)))
        return tick % interval == 0

    def wait(self, simulation_time):
        now = time.monotonic()
        if self.started is None:
            self.started = now
        remaining = self.started + simulation_time / self.speed - now
        if remaining > 0:
            time.sleep(remaining)

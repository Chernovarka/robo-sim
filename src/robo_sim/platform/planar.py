import math


class PlanarRobot:
    def __init__(self, profile, x, y, yaw):
        self.profile = profile
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.left_angle = 0.0
        self.right_angle = 0.0
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.lift = 0.0
        self.servo = 0.0
        self.yaw_rate = 0.0

    def step(self, command, time_step, world):
        drive = self.profile['actions']['drive']
        radius = drive['wheel_radius_m']
        track = drive['wheel_track_m']
        maximum = drive['max_wheel_rad_s']
        self.left_speed = max(-maximum, min(maximum, command.left_wheel_rad_s))
        self.right_speed = max(-maximum, min(maximum, command.right_wheel_rad_s))
        speed = radius * (self.left_speed + self.right_speed) / 2
        self.yaw_rate = radius * (self.right_speed - self.left_speed) / track
        heading = self.yaw + self.yaw_rate * time_step / 2
        movement_x = speed * math.cos(heading) * time_step
        movement_y = speed * math.sin(heading) * time_step
        next_x = self.x + movement_x
        next_y = self.y + movement_y
        next_yaw = self.yaw + self.yaw_rate * time_step
        if hasattr(world, 'arena_scene'):
            rectangles = [[0, 0, *self.profile['footprint_m']]]
            if 'attachment_footprint_m' in self.profile:
                rectangles.append(self.profile['attachment_footprint_m'])
            blocked = any(world.arena_scene.blocks_rectangle(next_x, next_y, next_yaw, rectangle)
                          for rectangle in rectangles)
            if blocked:
                next_x, next_y, next_yaw = self.x, self.y, self.yaw
                movement_x, movement_y, self.yaw_rate = 0, 0, 0
        self.x, self.y = next_x, next_y
        self.yaw = math.atan2(math.sin(next_yaw), math.cos(next_yaw))
        self.left_angle += self.left_speed * time_step
        self.right_angle += self.right_speed * time_step
        self.lift += max(-.14 * time_step, min(.14 * time_step, command.lift_m - self.lift))
        self.servo += max(-1.8 * time_step, min(1.8 * time_step, command.servo_rad - self.servo))
        if getattr(world, 'warehouse', False):
            world.planar_contact(self.x, self.y, self.yaw, movement_x, movement_y)
        else:
            world.update(self.x, self.y, self.yaw, self.lift,
                         base_z=self.profile.get('start_height_m', .1), dt=time_step)

    def pose(self):
        return self.x, self.y, self.yaw

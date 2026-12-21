import math


class WarehouseReference:
    def __init__(self, grade):
        self.grade = grade
        self.phase = 'start'
        self.route = list(range(10))
        self.unloading = False
        self.x = -1.0
        self.y = 0.0
        self.last_encoders = None
        self.row_target = None
        self.last_yaw = 0.0
        self.current_phase_start = None
        self.seen = {}
        self.probes = [False, False, False]
        self.positions = [(-.60, .37), (-.30, .37), (0.0, .37),
                          (.30, .37), (.60, .37), (-.60, -.37),
                          (-.30, -.37), (0.0, -.37), (.30, -.37), (.60, -.37)]
        self.push_start_ticks = None

    @property
    def index(self):
        return self.route[0] if self.route else 10

    def advance(self, now):
        self.route.pop(0)
        if not self.route and self.grade != 9 and not self.unloading:
            self.unloading = True
            self.route = [cell for cell in reversed(self.seen) if self.seen[cell] == 1]
        self._update_phase('travel', now)

    def _go(self, robot, target_x, target_y, speed=.15):
        yaw = robot.read('orientation.yaw')
        dx, dy = target_x - self.x, target_y - self.y
        distance = math.hypot(dx, dy)
        if distance < (.045 if self.index == 10 else .012):
            robot.stop()
            return True
        desired = math.atan2(dy, dx)
        error = math.atan2(math.sin(desired - yaw), math.cos(desired - yaw))
        if abs(error) > .65:
            robot.drive(0, max(-1.7, min(1.7, 2.8 * error)))
        else:
            robot.drive(min(speed, max(.045, distance * 1.2)),
                        max(-1.4, min(1.4, 3.0 * error)))
        return False

    def _face(self, robot, heading):
        error = math.atan2(math.sin(heading - robot.read('orientation.yaw')),
                           math.cos(heading - robot.read('orientation.yaw')))
        if abs(error) < .03:
            robot.stop()
            return True
        robot.drive(0, max(-1.1, min(1.1, 2.6 * error)))
        return False

    def _estimate(self, robot):
        angles = (robot.read('encoder.left'), robot.read('encoder.right'))
        if self.last_encoders is not None:
            delta_ticks = sum(current - previous for current, previous in zip(angles, self.last_encoders)) / 2
            distance = delta_ticks * (2 * math.pi * .0314 / 360)
            yaw = robot.read('orientation.yaw')
            self.x += .026 * (math.cos(yaw) - math.cos(self.last_yaw))
            self.y += .026 * (math.sin(yaw) - math.sin(self.last_yaw))
            self.last_yaw = yaw
            self.x += distance * math.cos(yaw)
            self.y += distance * math.sin(yaw)
        self.last_encoders = angles
        reading = robot.read('distance.front')
        if reading is None:
            return
        yaw = robot.read('orientation.yaw')
        dx, dy = math.cos(yaw), math.sin(yaw)
        ray = reading - .030
        end_x, end_y = self.x + ray * dx, self.y + ray * dy
        if abs(dx) > .75 and abs(end_y) < .68:
            error = math.copysign(1.20, dx) - end_x
            if abs(error) < .060:
                self.x += .4 * error
        if abs(dy) > .75 and abs(end_x) < 1.13:
            error = math.copysign(.75, dy) - end_y
            if abs(error) < .060:
                self.y += .4 * error

    def _led_for(self, height):
        if self.grade == 9:
            return (height == 0, height == 1, height == 2)
        return (height == 1, height == 2, height == 3)

    def _final_leds(self):
        categories = (0, 1, 2) if self.grade == 9 else (1, 2, 3)
        return tuple(sum(number for number, height in self.seen.items() if height == value) % 2 == 1
                     for value in categories)

    def _update_phase(self, name, time_s):
        self.phase = name
        self.current_phase_start = time_s

    def step(self, robot):
        now = robot.read('time')
        self._estimate(robot)
        robot.leds(False, False, False)
        robot.servo(0)

        if self.phase == 'start':
            robot.stop()
            if self.grade == 9:
                robot.leds(*(now < 1.0 for _ in range(3)))
                if now >= 2.0:
                    self._update_phase('travel', now)
            else:
                for bit in range(3):
                    if bit * .3 <= now < (bit + 1) * .3:
                        bits = [False] * 3
                        bits[bit] = True
                        robot.leds(*bits)
                if now >= 1.9:
                    self._update_phase('travel', now)
            return

        if self.phase == 'travel':
            if self.index == 10:
                if self._go(robot, 1.0, 0.0):
                    self._update_phase('finished', now)
            else:
                x, y = self.positions[self.index]
                if self._go(robot, x, y * .86):
                    self._update_phase('align_column', now)
            return

        if self.phase == 'align_column':
            if not self._face(robot, 0):
                return
            reading = robot.read('distance.front')
            if reading is None:
                return
            x = 1.20 - (reading - .030) * math.cos(robot.read('orientation.yaw'))
            error = self.positions[self.index][0] + .013 - x
            if abs(error) < .004:
                self._update_phase('face', now)
            else:
                robot.drive(max(-.08, min(.08, 2 * error)))
            return

        if self.phase == 'face':
            heading = math.pi / 2 if self.index < 5 else -math.pi / 2
            if self._face(robot, heading):
                self.row_target = None
                self._update_phase('align_row', now)
            return

        if self.phase == 'align_row':
            distance = robot.read('distance.front')
            if distance is None:
                robot.stop()
                return
            if self.row_target is None:
                wall_distance = .75 - abs(self.y) + .030
                self.row_target = .41 if abs(distance - wall_distance) < .08 else .26
            error = distance - self.row_target
            if abs(error) < .004:
                robot.stop()
                if self.unloading:
                    self.push_start_ticks = (robot.read('encoder.left') + robot.read('encoder.right')) / 2
                    self._update_phase('push', now)
                else:
                    self._update_phase('scan', now)
                self.probes = [False, False, False]
            else:
                robot.drive(max(-.08, min(.08, 2 * error)))
            return

        if self.phase == 'scan':
            robot.stop()
            elapsed = now - self.current_phase_start
            if elapsed < .4:
                robot.servo(0)
                if elapsed > .25:
                    self.probes[0] = robot.read('distance.near') is not None
            elif elapsed < .8:
                robot.servo(-.20)
                if elapsed > .65:
                    self.probes[1] = robot.read('distance.near') is not None
            elif elapsed < 1.2:
                robot.servo(-.38)
                if elapsed > 1.05:
                    self.probes[2] = robot.read('distance.near') is not None
            else:
                height = sum(self.probes)
                self.seen[self.index] = height
                self._update_phase('announce', now)
            return

        if self.phase == 'announce':
            robot.stop()
            robot.leds(*self._led_for(self.seen[self.index]))
            if now - self.current_phase_start >= .20:
                if self.grade == 9 and self.seen[self.index] == 1:
                    self.push_start_ticks = (robot.read('encoder.left') + robot.read('encoder.right')) / 2
                    self._update_phase('push', now)
                else:
                    self.advance(now)
            return

        if self.phase in ('push', 'reverse'):
            current_ticks = (robot.read('encoder.left') + robot.read('encoder.right')) / 2
            distance = abs(current_ticks - self.push_start_ticks) * 2 * math.pi * .0314 / 360
            if distance >= .108:
                robot.stop()
                if self.phase == 'push':
                    self.push_start_ticks = current_ticks
                    self._update_phase('reverse', now)
                else:
                    self.advance(now)
            else:
                robot.drive(.08 if self.phase == 'push' else -.08)
            return

        if self.phase == 'finished':
            robot.stop()
            robot.leds(*self._final_leds())

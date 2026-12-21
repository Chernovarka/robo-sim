from solutions.fork_route import ForkRoute

ROBOSIM_API_VERSION = 1


class Program(ForkRoute):
    def __init__(self):
        super().__init__(3)

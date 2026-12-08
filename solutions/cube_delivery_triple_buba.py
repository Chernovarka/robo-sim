from solutions.scoop_route import ScoopRoute

ROBOSIM_API_VERSION = 1


class Program(ScoopRoute):
    def __init__(self):
        super().__init__(3)

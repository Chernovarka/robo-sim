from solutions.box_reference import BoxReader

ROBOSIM_API_VERSION = 1


class Program(BoxReader):
    def answer(self, a, b):
        return (a + b) % 32

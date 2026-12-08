from solutions.box_reference import BoxReader

ROBOSIM_API_VERSION = 1
LINES = ("123", "456", "789", "147", "258", "369", "159", "357")


class Program(BoxReader):
    def decode(self, bits):
        occupied = {str(i+1) for i in range(9) if bits[i] == "1"}
        return next(line for line in LINES if not occupied.intersection(line))

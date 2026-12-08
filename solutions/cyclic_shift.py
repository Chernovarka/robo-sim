from solutions.box_reference import BoxReader

ROBOSIM_API_VERSION = 1


class Program(BoxReader):
    def decode(self, bits):
        rows = [int(bits[i:i+2], 2) for i in range(0, 10, 2)]
        shift = rows.index(0)
        return "".join("-" if r == 0 else str((r - shift) % 4) for r in rows)

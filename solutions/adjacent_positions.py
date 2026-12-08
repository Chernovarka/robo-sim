from solutions.box_reference import BoxReader

ROBOSIM_API_VERSION = 1


class Program(BoxReader):
    def decode(self, bits):
        groups = [sorted((i+j) % 7 for j in range(3)) for i in range(7)]
        best = max(groups, key=lambda group: sum(bits[i] == "1" for i in group))
        return "".join(str(i+1) for i in best)

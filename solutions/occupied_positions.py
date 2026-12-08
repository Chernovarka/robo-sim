from solutions.box_reference import BoxReader

ROBOSIM_API_VERSION = 1


class Program(BoxReader):
    def decode(self, bits):
        return "".join(str(i+1) for i, bit in enumerate(bits[:7]) if bit == "1")

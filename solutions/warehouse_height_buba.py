from solutions.warehouse_reference import WarehouseReference

ROBOSIM_API_VERSION = 1


class Program(WarehouseReference):
    def __init__(self):
        super().__init__(10)

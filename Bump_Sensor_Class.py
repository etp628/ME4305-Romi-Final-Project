class BumpSensor:
    def __init__(self, bmp):
        self.bmp = bmp

    def check(self):
        for sensor in self.bmp:
            if sensor.value() == 0:
                return True
        return False
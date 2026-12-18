import json
import array
from pyb import ADC


class LineSensor:
    def __init__(self, qtr_adc, qtr_odds, qtr_evens, qtr_tim):
        self.qtr_adc = qtr_adc
        self.qtr_odds = qtr_odds
        self.qtr_evens = qtr_evens
        self.qtr_tim = qtr_tim
        self.samples = 5
        self.buffers = [array.array('H', [0]*self.samples) for _ in range(13)]
        self.black_avg = [0] * 13
        self.white_avg = [0] * 13

    def read_sensors(self):
        tim_ok = ADC.read_timed_multi(self.qtr_adc, self.buffers, self.qtr_tim)

        readings = []
        if not tim_ok:
            raise RuntimeError("ADC Readings Failed")

        for buffer in self.buffers:
            readings.append(sum(buffer)/self.samples)

        return readings

    def validate_calibration(self, calibration, channels, min_span, adc_max=4095):
        white, black = calibration["white"], calibration["black"]
        if len(channels) != 13 or list(calibration["channels"]) != list(channels):
            raise ValueError("Calibration must match all 13 configured channels")
        if len(white) != 13 or len(black) != 13 or not 0 < min_span <= adc_max:
            raise ValueError("Invalid calibration lengths or minimum span")
        for w, b in zip(white, black):
            if not 0 <= w < b <= adc_max or b - w < min_span:
                raise ValueError("Invalid black/white values or insufficient contrast")
        return calibration

    def save_calibration(self, filename, calibration, channels, min_span, adc_max=4095):
        self.validate_calibration(calibration, channels, min_span, adc_max)
        with open(filename, "w") as file:
            json.dump(calibration, file)

    def load_calibration(self, filename, channels, min_span, adc_max=4095):
        with open(filename, "r") as file:
            calibration = json.load(file)
        self.validate_calibration(calibration, channels, min_span, adc_max)
        return calibration

    def normalize_sensors(self, readings):
        weights = []

        for i in range(13):
            weight = (readings[i] - self.white_avg[i]) / (self.black_avg[i] - self.white_avg[i])

            if weight > 1:
                weight = 1
            elif weight < 0:
                weight = 0

            weights.append(weight)

        return weights

    def calculate_centroid(self, weights):
        total_weight = sum(weights)

        if total_weight == 0:
            return None

        weighted_sum = 0

        for i in range(13):
            position = (6-i)*4
            weighted_sum += position * weights[i]

        centroid = weighted_sum / total_weight

        return centroid

    def calibrate(self):
        self.qtr_evens.high()
        self.qtr_odds.high()
        input("Place all 13 sensors over BLACK. Press Enter to continue.")
        totals = [0] * 13

        for i in range(self.samples):
            readings = self.read_sensors()

            for j in range(13):
                totals[j] += readings[j]

        self.black_avg = [total / self.samples for total in totals]

        input("Place all 13 sensors over WHITE. Press Enter to continue.")
        totals = [0] * 13

        for i in range(self.samples):
            readings = self.read_sensors()

            for j in range(13):
                totals[j] += readings[j]

        self.white_avg = [total / self.samples for total in totals]

        print("Black Calibration:", self.black_avg)
        print("White Calibration:", self.white_avg)

        calibration = {
            "channels": list(range(1, 14)),
            "white": self.white_avg,
            "black": self.black_avg
        }

        self.qtr_evens.low()
        self.qtr_odds.low()

        self.validate_calibration(calibration, list(range(1, 14)), 500)
        print("Calibration Validated")

        print("Starting JSON Save")
        self.save_calibration("line_calibration.json", calibration, list(range(1, 14)), 500)
        print("Calibration Saved")
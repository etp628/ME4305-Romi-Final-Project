from ulab import numpy as np

class Observer:
    def __init__(self, EncObj):
        self.EncObj = EncObj

        self.Ao = np.array([
            [0.64556023261244977, -6.9634704527526043, 0.016197897369611042],
            [0.016197897369611049, 0.057657816287582708, 0.00017375609020877519],
            [0, -210.20608268629536, 1],
        ])
        self.Bo = np.array([
            [1.1909176184221686, 6.9634704527526043],
            [0.012775064838106883, 0.94234218371241729],
            [0, 210.20608268629536],
        ])
        self.Co = np.array([
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
        ])
        self.Do = np.array([
            [0, 0],
            [0, 0],
            [0, 0],
        ])

        self.displacement = 0.0
        self.xhat = np.array([0.0, 0.0, 0.0])
        self.w = np.array([0.0, 0.0])

        
    def check(self):

        x_check = np.array([1, 0.2, -0.5])
        w_check = np.array([2, 0.21])

        # Current output
        y_check = np.dot(self.Co, x_check) + np.dot(self.Do, w_check)

        # Next state
        x_next_check = np.dot(self.Ao, x_check) + np.dot(self.Bo, w_check)

        print("Current output:")
        print(y_check)

        print("Next state:")
        print(x_next_check)

    def reset(self):
        self.displacement = self.EncObj.get_position()
        self.xhat[:] = 0.0
        self.xhat[1] = self.displacement
        self.w[:] = 0.0
        self.w[1] = self.displacement

    def update(self, voltage):
        # Get accumulated displacement (rad)
        self.displacement = self.EncObj.get_position()

        # Observer input: [voltage, displacement]
        self.w[0] = voltage
        self.w[1] = self.displacement

        # Current output
        y = np.dot(self.Co, self.xhat) + np.dot(self.Do, self.w)

        # Calculate complete next state
        x_next = np.dot(self.Ao, self.xhat) + np.dot(self.Bo, self.w)

        # Replace current state
        self.xhat[:] = x_next

        return y
    
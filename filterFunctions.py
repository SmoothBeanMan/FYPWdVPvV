class LowPassFilter:
    def __init__(self, alpha=0.1, initial_value=0.0):
        self.alpha = alpha
        self.filtered = initial_value

    def update(self, new_value):
        self.filtered = self.alpha * new_value + (1 - self.alpha) * self.filtered
        return self.filtered

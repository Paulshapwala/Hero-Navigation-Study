"""Replace this stationary baseline with the paper's decision rule or model."""

class Policy:
    def act(self, readings):
        """Map P0–P7 readings to forward speed (m/s) and yaw rate (rad/s)."""
        return 0.0, 0.0

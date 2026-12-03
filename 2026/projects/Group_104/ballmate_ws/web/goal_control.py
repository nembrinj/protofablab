"""Virtual gate hardware. Replace these methods after physical testing."""
class GateControl:
    def __init__(self):
        self.attached = True
        self.closed = True
        self.ball = False

    def deploy(self):
        if not self.attached:
            raise ValueError('Virtual gate already detached')
        self.closed = False
        self.attached = False

    def retrieve(self):
        if self.attached:
            raise ValueError('Virtual gate already attached')
        self.attached = True
        self.closed = True

    def capture(self):
        if not self.attached or not self.closed or self.ball:
            raise ValueError('Retrieve and close virtual gate first')
        # Simulation only: no actuator or physical ball confirmation.
        self.closed = False
        self.ball = True
        self.closed = True

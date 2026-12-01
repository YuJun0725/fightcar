"""支撑爪仅保留最新姿态，交给共用总线调度器逐条发送。"""


class SupportController:
    def __init__(self, config, bus):
        self.config, self.bus = config, bus
        self.commands = ()

    def request(self, pose):
        self.commands = () if pose is None else tuple(
            ("CDS_SetAngle", (servo_id, position, self.config["speed"]))
            for servo_id, position in zip(self.config["ids"], self.config["poses"][pose]))
        self.bus.replace("support", (cmd for cmd in self.commands if not self.bus.matches(cmd)))

    @property
    def ready(self):
        return (not self.bus.pending["support"]
                and all(self.bus.matches(cmd) for cmd in self.commands))

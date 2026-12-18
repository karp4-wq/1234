class Robot:
    """Последнее известное состояние робота. Обновляется RobotSys на каждом /tick."""

    def __init__(self, context):
        self.context = context
        self.position_x = 0.0
        self.position_y = 0.0
        self.position_quality = 0.0
        self.current_zone = 0
        self.rotation = 0.0  # градусы, -180..180 (как приходит из симулятора)

        # Состояние электромагнита по последнему тику.
        self.magnet = False

        self.messages = []

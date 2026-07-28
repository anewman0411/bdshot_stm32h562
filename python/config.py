import configparser

class Config:
    def __init__(self, file='config.cfg'):
        self.config = configparser.ConfigParser()
        self.config.read(file)
        settings = self.config['Settings']

        self.time_window = int(settings.get('time_window', '10'))
        self.motor_min = int(settings.get('motor_min', '0'))
        self.motor_max = int(settings.get('motor_max', '2047'))
        self.default_value = int(settings.get('default_value', '100'))
        self.serial_port = settings.get('serial_port', '/dev/ttyUSB0')
        self.baud_rate = int(settings.get('baud_rate', '921600'))
        self.arm_value = int(settings.get('arm_motor', '0'))
        self.disarm_value = int(settings.get('disarm_motor', '47'))
        self.enable_timer = settings.getboolean('enable_timer', fallback=False)
        self.timer_seconds = int(settings.get('timer_seconds', '6'))
        self.starting_arm = settings.getboolean('starting_arm', fallback=True)
        self.quitting_disarm = settings.getboolean('quitting_disarm', fallback=True)
        self.enable_ramp = settings.getboolean('enable_ramp', fallback=False)
        self.ramp_time_full = float(settings.get('ramp_time_full', '10.0'))
        self.poles = int(settings.get('poles', '14'))
        self.mode = settings.get('mode', 'GUI')
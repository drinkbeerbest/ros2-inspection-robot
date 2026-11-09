import yaml


class InspectionTask:

    def __init__(self, data):
        self.task_id = str(data['id'])
        self.x = float(data['x'])
        self.y = float(data['y'])
        self.yaw = float(data.get('yaw', 0.0))
        self.priority = float(data.get('priority', 1.0))
        self.name = str(data.get('name', self.task_id))
        self.state = 'pending'
        self.attempts = 0
        self.blocked_total = 0.0
        self.last_score = None
        self.last_passability = None
        self.defer_until = 0.0

    @property
    def position(self):
        return (self.x, self.y)

    def reset(self):
        self.state = 'pending'
        self.attempts = 0
        self.blocked_total = 0.0
        self.last_score = None
        self.last_passability = None
        self.defer_until = 0.0


def load_task_config(path):
    with open(path, 'r') as handle:
        data = yaml.safe_load(handle)
    tasks = [InspectionTask(item) for item in data['tasks']]
    options = data.get('scheduler', {})
    return tasks, options

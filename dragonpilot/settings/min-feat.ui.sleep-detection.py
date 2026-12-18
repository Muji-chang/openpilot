from dragonpilot.settings import tr

ITEMS = [
  {
    "section": "UI",
    "key": "dp_ui_sleep_detection",
    "type": "toggle_item",
    "title": lambda: tr("Sleep Detection"),
    "description": lambda: tr("Use the driver camera to detect signs of sleep and warn you while driving, even when openpilot is disengaged."),
    "default": "1",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
  },
]

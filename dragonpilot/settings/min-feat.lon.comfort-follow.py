from dragonpilot.settings import tr

ITEMS = [
  {
    "section": "Longitudinal",
    "key": "dp_lon_comfort_follow",
    "type": "toggle_item",
    "title": lambda: tr("Comfort Following"),
    "description": lambda: tr("Smooth speed changes while following. Longer gaps give gentler acceleration and longer coasting when the lead leaves."),
    "condition": "openpilotLongitudinalControl",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
    "default": "1",
  },
]

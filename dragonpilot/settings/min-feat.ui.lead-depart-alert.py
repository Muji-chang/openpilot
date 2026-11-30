from dragonpilot.settings import tr

ITEMS = [
  {
    "section": "UI",
    "key": "dp_ui_lead_depart_alert",
    "type": "toggle_item",
    "title": lambda: tr("Lead Departure Alert"),
    "description": lambda: tr("Play a chime when the lead vehicle drives away. Remind once more after 2 seconds if your vehicle remains stopped."),
    "default": "1",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
  },
]

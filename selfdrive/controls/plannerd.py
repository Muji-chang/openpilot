#!/usr/bin/env python3
from cereal import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, DPFlags
import cereal.messaging as messaging


def main():
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'liveParameters', 'radarState', 'modelV2', 'selfdriveState'],
                           poll='modelV2')

  dp_flags = 0

  if params.get_bool("dp_lon_acm"):
    dp_flags |= DPFlags.ACM
  if params.get_bool("dp_lon_aem"):
    dp_flags |= DPFlags.AEM
  if params.get_bool("dp_lon_apm"):
    dp_flags |= DPFlags.APM
  if params.get_bool("dp_lon_ocm"):
    dp_flags |= DPFlags.OCM
  if params.get_bool("dp_lon_early_coast"):
    dp_flags |= DPFlags.EARLY_COAST
  if params.get_bool("dp_lon_low_speed_coast"):
    dp_flags |= DPFlags.LOW_SPEED_COAST

  comfort_follow = None
  while True:
    sm.update()
    if sm.updated['modelV2']:
      # Refresh the independent comfort toggle once per second at 20 Hz.
      if comfort_follow is None or sm.frame % 20 == 0:
        comfort_follow = params.get("dp_lon_comfort_follow", return_default=True)
      longitudinal_planner.update(sm, dp_flags | (DPFlags.COMFORT_FOLLOW if comfort_follow else 0))
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks(['carState', 'carControl', 'modelV2', 'liveParameters'])
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()

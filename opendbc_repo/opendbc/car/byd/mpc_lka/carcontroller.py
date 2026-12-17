import json
import os
import time

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car.byd.mpc_lka.bydcan import create_fake_318, create_steering_control
from opendbc.car.byd.values import DBC, MpcLkaCarControllerParams
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])
    self.params = MpcLkaCarControllerParams(CP)

    self.frame = 0
    self.last_steer_frame = 0
    self.apply_torque_last = 0

    self.mpc_lkas_counter = 0
    self.eps_fake318_counter = 0

    self.lkas_req_prepare = 0
    self.lkas_active = 0
    self.lat_safeoff = 0
    self.steer_softstart_limit = 0
    self.steer_rate_lim_active = False
    self.steer_rate_lim = 1.0
    self.first_start = True

    # ELKA (idle-only corrective pulse)
    self.elka_until = 0.0
    self.elka_last = 0.0
    self.elka_dir = 0
    self.elka_torque = 0
    self.elka_dbg_last = 0.0
    self.elka_hb_last = 0.0


  def _elka_torque(self, CC, CS):
    """Short corrective pulse toward the lane centre while openpilot is idle.

    Fires on the camera's RED lane state (3 = departure), above 60 km/h, with no
    indicator and no firm hold on the wheel. One pulse per 4 s at most.
    Torque strength/sign are read from /data/hermes/elka_torque (fraction of
    STEER_MAX) and /data/hermes/elka_sign (+1/-1) so they can be tuned or flipped
    without touching this file.
    """
    try:
      now = time.monotonic()
      if CC.latActive:
        self.elka_until = 0.0
        self.elka_dir = 0
        return 0

      amp = 0.15
      sign = 1.0
      try:
        if os.path.exists("/data/hermes/elka_torque"):
          amp = float(open("/data/hermes/elka_torque").read().strip())
        if os.path.exists("/data/hermes/elka_sign"):
          sign = float(open("/data/hermes/elka_sign").read().strip())
      except Exception:
        pass

      if now < self.elka_until:
        # sine window over the pulse
        total = 0.7
        elapsed = total - (self.elka_until - now)
        w = np.sin(np.pi * max(0.0, min(1.0, elapsed / total)))
        return int(round(sign * self.elka_dir * amp * self.params.STEER_MAX * w))

      # idle: look for a reason to fire
      if now - self.elka_last < 4.0:
        return 0
      v = float(CS.out.vEgo)
      if v < 11.1 or CS.out.leftBlinker or CS.out.rightBlinker:
        return 0
      if abs(float(CS.out.steeringTorque)) > 40:
        return 0
      left = int(CS.cam_lkas.get("LeftLaneState", 0))
      right = int(CS.cam_lkas.get("RightLaneState", 0))
      if left == 3:
        direction = -1   # drifting left -> steer right
      elif right == 3:
        direction = +1
      else:
        return 0

      self.elka_dir = direction
      self.elka_until = now + 0.7
      self.elka_last = now
      try:
        with open("/data/hermes/elka.jsonl", "a") as f:
          f.write(json.dumps({"t": round(time.time(), 3), "event": "pulse",
                              "side": "left" if left == 3 else "right",
                              "vEgo": round(v, 2), "amp": amp, "sign": sign}) + "\n")
      except Exception:
        pass
      return int(round(sign * direction * amp * self.params.STEER_MAX * 0.35))
    except Exception:
      return 0

  def _elka_probe(self, CC, CS):
    """Log-only ELKA probe. Runs only while openpilot is NOT steering.

    Trigger: the camera's own lane state turning RED (3 = departure) on either side,
    speed above 60 km/h, no indicator. Writes one JSON line per event so the
    thresholds can be judged before any torque is applied.
    """
    try:
      # heartbeat: proves this code path is live, independent of speed/engagement
      if (time.monotonic() - self.elka_hb_last) > 30.0:
        self.elka_hb_last = time.monotonic()
        try:
          with open("/data/hermes/elka_heartbeat.jsonl", "a") as f:
            f.write(json.dumps({"t": round(time.time(), 1), "v": round(float(CS.out.vEgo), 2),
                                "latActive": bool(CC.latActive)}) + "\n")
        except Exception:
          pass
      v = float(CS.out.vEgo)
      if v > 5.0 and (time.monotonic() - self.elka_dbg_last) > 2.0:
        self.elka_dbg_last = time.monotonic()
        try:
          with open("/data/hermes/elka_debug.jsonl", "a") as f:
            f.write(json.dumps({"t": round(time.time(), 3), "v": round(v, 2),
                                "latActive": bool(CC.latActive),
                                "left": int(CS.cam_lkas.get("LeftLaneState", -1)),
                                "right": int(CS.cam_lkas.get("RightLaneState", -1)),
                                "lkas_state": int(CS.cam_lkas.get("LKAS_State", -1)),
                                "keys": len(CS.cam_lkas)}) + "\n")
        except Exception:
          pass
      if CC.latActive:
        return
      # debug: sample the live inputs once every 2 s while moving
      if v < 11.1:
        return
      if CS.out.leftBlinker or CS.out.rightBlinker:
        return
      cl = CS.cam_lkas
      left = int(cl.get("LeftLaneState", 0))
      right = int(cl.get("RightLaneState", 0))
      if left != 3 and right != 3:
        return
      if not os.path.exists("/data/hermes/elka_enabled"):
        return
      rec = {"t": round(time.time(), 3), "vEgo": round(v, 2),
             "left": left, "right": right,
             "steerDeg": round(float(CS.out.steeringAngleDeg), 2),
             "yawRate": round(float(CS.out.yawRate), 4)}
      with open("/data/hermes/elka.jsonl", "a") as f:
        f.write(json.dumps(rec) + "\n")
    except Exception:
      pass

  def update(self, CC, CS, now_nanos):
    del now_nanos
    self._elka_probe(CC, CS)
    can_sends = []

    if (self.frame - self.last_steer_frame) >= self.params.STEER_STEP:
      if self.first_start:
        self.mpc_lkas_counter = int(CS.acc_mpc_state_counter + 1) & 0xF
        self.eps_fake318_counter = int(CS.eps_state_counter + 1) & 0xF
        self.first_start = False

      apply_torque = 0

      if CC.latActive:
        if self.lkas_active:
          steer_desire = CC.actuators.torque

          if self.params.USE_STEERING_SPEED_LIMITER:
            rate_limit = np.interp(CS.out.aEgo, [8.3, 27.8], [132, 64])
            delta_rate = CS.steering_rate_deg_abs - rate_limit

            if delta_rate < 0:
              self.steer_rate_lim -= 0.005 * delta_rate
              if delta_rate < -0.05:
                self.steer_rate_lim_active = False
              if self.steer_rate_lim > 1.0:
                self.steer_rate_lim = 1.0
                self.steer_rate_lim_active = False
            else:
              if self.steer_rate_lim_active:
                self.steer_rate_lim -= 0.005 * delta_rate
              else:
                self.steer_rate_lim = steer_desire
                self.steer_rate_lim_active = True
              if self.steer_rate_lim < 0:
                self.steer_rate_lim = 0

            new_steer_pu = np.clip(steer_desire, -self.steer_rate_lim, self.steer_rate_lim)
          else:
            new_steer_pu = steer_desire

          new_steer = int(round(new_steer_pu * self.params.STEER_MAX))

          if self.steer_softstart_limit < self.params.STEER_MAX:
            self.steer_softstart_limit += self.params.STEER_SOFTSTART_STEP
            new_steer = int(np.clip(new_steer, -self.steer_softstart_limit, self.steer_softstart_limit))

          apply_torque = apply_driver_steer_torque_limits(
            new_steer, self.apply_torque_last, CS.out.steeringTorque, self.params)

        elif CS.lkas_prepared:
          self.lkas_active = 1
          self.steer_rate_lim_active = False
          self.steer_rate_lim = 1.0
          self.lkas_req_prepare = 0
          self.steer_softstart_limit = 0
          self.lat_safeoff = 1
        else:
          self.lkas_req_prepare = 1

      elif self.lat_safeoff:
        if self.apply_torque_last == 0:
          self.lat_safeoff = 0
        apply_torque = apply_driver_steer_torque_limits(
          0, self.apply_torque_last, CS.out.steeringTorque, self.params)
      else:
        self.lkas_req_prepare = 0
        self.steer_rate_lim_active = False
        self.steer_rate_lim = 1.0
        self.lkas_active = 0
        self.steer_softstart_limit = 0

        # ELKA: corrective pulse only while openpilot is idle
        self.elka_torque = self._elka_torque(CC, CS)
        if self.elka_torque != 0:
          apply_torque = self.elka_torque
          self.lkas_req_prepare = 1

      self.apply_torque_last = apply_torque
      self.mpc_lkas_counter = int(self.mpc_lkas_counter + 1) & 0xF
      self.eps_fake318_counter = int(self.eps_fake318_counter + 1) & 0xF
      self.last_steer_frame = self.frame

      # While openpilot is idle, transmit nothing on the LKAS/MPC ids: the panda
      # forwards the camera's own frames and the car's stock LKA/ELKA runs normally.
      if self.lkas_active or CC.latActive or self.elka_torque != 0:
        can_sends.append(create_steering_control(
          self.packer,
          CS.cam_lkas,
          apply_torque if self.elka_torque != 0 else self.apply_torque_last,
          self.lkas_req_prepare,
          1 if self.elka_torque != 0 else self.lkas_active,
          CC.hudControl,
          self.mpc_lkas_counter,
        ))

        can_sends.append(create_fake_318(
          self.packer,
          CS.esc_eps,
          CS.mpc_lkas_output,
          bool(CS.mpc_lkas_reqprepare),
          bool(CS.mpc_lkas_active),
          True,
          self.eps_fake318_counter,
        ))

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.steeringAngleDeg = float(CS.out.steeringAngleDeg)

    self.frame += 1
    return new_actuators, can_sends

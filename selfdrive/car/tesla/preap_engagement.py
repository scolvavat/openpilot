TESLA_MODEL_S_PREAP = "TESLA_MODEL_S_PREAP"
ALWAYS_ON_LATERAL = 32


def enforce_preap_stalk_only(CP, frogpilot_toggles):
  if CP.carFingerprint != TESLA_MODEL_S_PREAP:
    return

  CP.alternativeExperience &= ~ALWAYS_ON_LATERAL
  frogpilot_toggles.always_on_lateral = False
  frogpilot_toggles.always_on_lateral_set = False
  frogpilot_toggles.always_on_lateral_lkas = False
  frogpilot_toggles.always_on_lateral_main = False


class PreAPStalkController:
  IDLE = 0
  PUSH_CANCEL = 1
  PULL_ENGAGE = 2

  def __init__(self, double_pull_window=0.75, epas_active_timeout=0.75):
    self.double_pull_window = double_pull_window
    self.epas_active_timeout = epas_active_timeout
    self.enabled = False
    self.normal_cruise = False
    self.cancel_stock_cruise = False
    self.prev_button = self.IDLE
    self.last_pull_time = float("-inf")
    self.pull_in_progress = False
    self.stalk_ready = False
    self.steering_disengage_prev = False
    self.spoofed_cancel_counter = None
    self.spoofed_cancel_crc = None
    self.spoofed_cancel_deadline = 0.0
    self.ignore_cancel_release = False
    self.epas_inactive_since = None
    self.brake_pressed_prev = False

  def note_spoofed_cancel(self, counter, crc, deadline):
    self.spoofed_cancel_counter = counter
    self.spoofed_cancel_crc = crc
    self.spoofed_cancel_deadline = deadline

  def update(self, button, counter, crc, now, can_engage, can_stay_engaged,
             brake_pressed, steering_disengage, epas_active, epas_active_expected):
    events = []
    self.cancel_stock_cruise = False

    pull_pressed = button == self.PULL_ENGAGE
    push_pressed = button == self.PUSH_CANCEL
    pull_rising = pull_pressed and self.prev_button != self.PULL_ENGAGE
    pull_falling = not pull_pressed and self.prev_button == self.PULL_ENGAGE
    push_rising = push_pressed and self.prev_button != self.PUSH_CANCEL
    push_falling = not push_pressed and self.prev_button == self.PUSH_CANCEL
    brake_rising = brake_pressed and not self.brake_pressed_prev

    # Seeing the physical stalk at rest arms engagement after startup.
    if button == self.IDLE:
      self.stalk_ready = True

    if steering_disengage and not self.steering_disengage_prev and self.enabled:
      self._disable()
      events.append(("cancel", True))
    self.steering_disengage_prev = steering_disengage

    if brake_rising and self.enabled:
      self.normal_cruise = False
      self.cancel_stock_cruise = True
      self.last_pull_time = float("-inf")

    if pull_rising and self.stalk_ready and can_engage:
      double_pull = self.enabled and (now - self.last_pull_time) < self.double_pull_window
      self.enabled = True
      self.normal_cruise = double_pull
      self.cancel_stock_cruise = not double_pull
      self.pull_in_progress = True
      self.last_pull_time = now
      if not double_pull:
        self.epas_inactive_since = None if epas_active else now
      events.append(("enable", True))

    if pull_falling and self.pull_in_progress:
      events.append(("enable", False))
      self.pull_in_progress = False

    if push_rising:
      spoof_echo = (
        self.spoofed_cancel_counter == counter
        and self.spoofed_cancel_crc == crc
        and now <= self.spoofed_cancel_deadline
      )
      if spoof_echo:
        self.spoofed_cancel_counter = None
        self.spoofed_cancel_crc = None
        self.ignore_cancel_release = True
      else:
        self._disable()
        events.append(("cancel", True))

    if push_falling:
      if self.ignore_cancel_release:
        self.ignore_cancel_release = False
      else:
        events.append(("cancel", False))

    if not can_stay_engaged and self.enabled:
      self._disable()

    if self.enabled:
      if epas_active or not epas_active_expected:
        self.epas_inactive_since = None
      elif self.epas_inactive_since is None:
        self.epas_inactive_since = now
      elif now - self.epas_inactive_since >= self.epas_active_timeout:
        self._disable()
        events.append(("cancel", True))

    self.prev_button = button
    self.brake_pressed_prev = brake_pressed
    return events

  def _disable(self):
    self.enabled = False
    self.normal_cruise = False
    self.cancel_stock_cruise = False
    self.pull_in_progress = False
    self.last_pull_time = float("-inf")
    self.epas_inactive_since = None

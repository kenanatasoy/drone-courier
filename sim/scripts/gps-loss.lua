-- Onboard GPS-loss handler (ArduPilot Lua script).
-- Runs on the flight controller itself: in SITL from ./scripts, on the real
-- drone from APM/scripts on the SD card. Needs SCR_ENABLE 1.
--
-- While armed, if the GPS has had no 3D fix for LOSS_MS, switch the EKF to
-- source set 2 (optical flow + baro + compass, see courier.parm) and return
-- home. Already landing -> keep landing. Reset when disarmed.

local LOSS_MS = 500
local MODE_RTL = 6
local MODE_LAND = 9
local SEV_WARNING = 4

local triggered = false
local lost_since = nil

local function update()
  if not arming:is_armed() then
    if triggered then
      ahrs:set_posvelyaw_source_set(0)
      triggered = false
    end
    lost_since = nil
    return update, 200
  end

  local fix = gps:status(gps:primary_sensor())
  local now = millis()
  if fix >= gps.GPS_OK_FIX_3D then
    lost_since = nil
  elseif not triggered then
    lost_since = lost_since or now
    if now - lost_since >= LOSS_MS then
      triggered = true
      ahrs:set_posvelyaw_source_set(1)
      if vehicle:get_mode() ~= MODE_LAND then
        vehicle:set_mode(MODE_RTL)
      end
      gcs:send_text(SEV_WARNING, "GPS lost: optical flow navigation, returning home")
    end
  end
  return update, 200
end

gcs:send_text(6, "gps-loss.lua loaded")
return update, 1000

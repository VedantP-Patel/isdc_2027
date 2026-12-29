-- ArduPilot RPi I2C1 Atmospheric Bridge (Lua)
-- Listens for RPi NAMED_VALUE_FLOAT (#251: temp_c, press_hpa, hum_pct) on any MAVLink channel
-- and emits SCALED_PRESSURE2 (#137 -> _2) and HYGROMETER_SENSOR (#12920 -> hygrohumi1/hygrotemp1)
-- out of all Pixhawk MAVLink ports (USB COM, SiK Telemetry, etc.), alongside native Baro1 (#29 -> _1).

local MSG_NAMED_VALUE_FLOAT = 251
local MSG_SCALED_PRESSURE2 = 137
local MSG_HYGROMETER_SENSOR = 12920
local EMIT_PERIOD_MS = 500
local STALE_MS = 6000

local temp_c = nil
local press_hpa = nil
local hum_pct = nil
local last_rx_ms = 0
local last_emit_ms = 0
local announced = false
local mav_ready = false

local function now_ms()
    if millis then
        local ok, ms = pcall(function() return math.floor(millis():tofloat()) end)
        if ok and ms then return ms end
    end
    return 0
end

local function ensure_mav()
    if mav_ready then return true end
    if not (mavlink and mavlink.init and mavlink.register_rx_msgid) then
        return false
    end
    local ok = pcall(mavlink.init, mavlink, 16, 16)
    if ok then
        pcall(mavlink.register_rx_msgid, mavlink, MSG_NAMED_VALUE_FLOAT)
        mav_ready = true
    end
    return mav_ready
end

local function parse_nvf_packet(msg)
    if not msg or #msg < 16 then return nil, nil end
    local magic_off = nil
    local b3 = string.byte(msg, 3)
    local b1 = string.byte(msg, 1)
    if b3 == 0xFD or b3 == 0xFE then
        magic_off = 3
    elseif b1 == 0xFD or b1 == 0xFE then
        magic_off = 1
    else
        return nil, nil
    end

    local magic = string.byte(msg, magic_off)
    local len = string.byte(msg, magic_off + 1) or 0
    local msgid = 0
    local pay_off = 0
    if magic == 0xFD then
        if #msg < magic_off + 9 then return nil, nil end
        local m0, m1, m2 = string.byte(msg, magic_off + 7, magic_off + 9)
        msgid = m0 + m1 * 256 + m2 * 65536
        pay_off = magic_off + 10
    else
        if #msg < magic_off + 5 then return nil, nil end
        msgid = string.byte(msg, magic_off + 5) or 0
        pay_off = magic_off + 6
    end

    if msgid ~= MSG_NAMED_VALUE_FLOAT then
        return nil, nil
    end
    local raw_pay = msg:sub(pay_off, pay_off + len - 1)
    if #raw_pay < 9 then return nil, nil end
    local padded = raw_pay .. string.rep("\0", 18)
    local _, val = string.unpack("<I4f", padded)
    local raw_name = padded:sub(9, 18)
    local nul = raw_name:find("\0", 1, true)
    local name = nul and raw_name:sub(1, nul - 1) or raw_name
    return name, val
end

local function send_scaled_pressure2(p_hpa, t_c, t_ms)
    if not (mavlink and mavlink.send_chan and string and string.pack) then return end
    if not p_hpa or p_hpa < 200.0 or p_hpa > 1200.0 then return end
    local t_cdeg = math.floor((t_c or 0.0) * 100.0 + 0.5)
    if t_cdeg < -32768 then t_cdeg = -32768 elseif t_cdeg > 32767 then t_cdeg = 32767 end
    local payload = string.pack("<I4ffi2", t_ms, p_hpa, 0.0, t_cdeg)
    for ch = 0, 3 do
        pcall(mavlink.send_chan, mavlink, ch, MSG_SCALED_PRESSURE2, payload)
    end
end

local function send_hygrometer(t_c, h_pct, t_ms)
    if not (mavlink and mavlink.send_chan and string and string.pack) then return end
    if not h_pct or h_pct < 0.0 or h_pct > 100.0 then return end
    local t_cdeg = math.floor((t_c or 0.0) * 100.0 + 0.5)
    local h_cper = math.floor(h_pct * 100.0 + 0.5)
    if t_cdeg < -32768 then t_cdeg = -32768 elseif t_cdeg > 32767 then t_cdeg = 32767 end
    if h_cper < 0 then h_cper = 0 elseif h_cper > 10000 then h_cper = 10000 end
    local payload = string.pack("<i2I2B", t_cdeg, h_cper, 0)
    for ch = 0, 3 do
        pcall(mavlink.send_chan, mavlink, ch, MSG_HYGROMETER_SENSOR, payload)
    end
end

local function update()
    if not ensure_mav() then
        return update, 1000
    end

    local t_ms = now_ms()
    for _ = 1, 16 do
        local ok, msg = pcall(mavlink.receive_chan, mavlink)
        if not ok or not msg then
            break
        end
        local name, val = parse_nvf_packet(msg)
        if name and val then
            if name == "temp_c" then
                temp_c = val
                last_rx_ms = t_ms
            elseif name == "press_hpa" then
                press_hpa = val
                last_rx_ms = t_ms
            elseif name == "hum_pct" then
                hum_pct = val
                last_rx_ms = t_ms
            end
        end
    end

    if last_rx_ms > 0 and (t_ms - last_rx_ms) <= STALE_MS and (t_ms - last_emit_ms) >= EMIT_PERIOD_MS then
        last_emit_ms = t_ms
        if not announced then
            announced = true
            gcs:send_text(6, "RPi I2C1 Atmo Bridge active (#137 + #12920)")
        end
        if press_hpa and temp_c then
            send_scaled_pressure2(press_hpa, temp_c, t_ms)
        end
        if hum_pct and temp_c then
            send_hygrometer(temp_c, hum_pct, t_ms)
        end
    end

    return update, 100
end

return update()

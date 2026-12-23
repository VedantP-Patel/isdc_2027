-- ArduPilot Humidity-Only Coexistence Lua Driver for Bosch BME280 (External I2C)
-- Keeps native Barometer 1 (#29) and Barometer 2 (#137 via BARO_PROBE_EXT=2) active in ArduPilot
-- for Pressure and Temperature, while Lua reads Humidity + t_fine and broadcasts:
--   1) Native MAVLink HYGROMETER_SENSOR (#12920, id=0 -> Mission Planner hygrohumi1/hygrotemp1)
--   2) NAMED_VALUE_FLOAT hum_pct & bme_chip (0x60=BME280, 0x58=BMP280 -> 100%, 0=not found)
-- Uses 1 cached I2C handle per bus (<= 4 total, respecting SCRIPTING_MAX_NUM_I2C_DEVICE=4) + set_address().

local POLL_MS = 1000
local SCAN_BUSES = { 0, 1, 2, 3 }
local SCAN_ADDRS = { 0x76, 0x77 }
local MSG_HYGROMETER_SENSOR = 12920

local bus_handles = {}
local dev = nil
local chip_id = 0
local cal = {}
local mav_inited = false

local function to_s8(v)
    return (v >= 128) and (v - 256) or v
end

local function to_s12(v)
    return (v >= 2048) and (v - 4096) or v
end

local function to_s16(v)
    return (v >= 32768) and (v - 65536) or v
end

local function read_u8(reg)
    return dev:read_registers(reg)
end

local function read_u16_le(reg)
    local lo = read_u8(reg)
    local hi = read_u8(reg + 1)
    if not lo or not hi then return nil end
    return lo + hi * 256
end

local function read_s16_le(reg)
    local u = read_u16_le(reg)
    if not u then return nil end
    return to_s16(u)
end

local function read_humidity_calibration()
    -- T1..T3 needed solely for Bosch t_fine temperature-compensation of humidity
    cal.T1 = read_u16_le(0x88)
    cal.T2 = read_s16_le(0x8A)
    cal.T3 = read_s16_le(0x8C)
    if not (cal.T1 and cal.T2 and cal.T3) then
        return false
    end

    if chip_id == 0x60 then
        cal.H1 = read_u8(0xA1)
        cal.H2 = read_s16_le(0xE1)
        cal.H3 = read_u8(0xE3)
        local e4 = read_u8(0xE4)
        local e5 = read_u8(0xE5)
        local e6 = read_u8(0xE6)
        local e7 = read_u8(0xE7)
        if not (cal.H1 and cal.H2 and cal.H3 and e4 and e5 and e6 and e7) then
            return false
        end
        cal.H4 = to_s12(e4 * 16 + (e5 % 16))
        cal.H5 = to_s12(e6 * 16 + math.floor(e5 / 16))
        cal.H6 = to_s8(e7)
    end
    return true
end

local function ensure_humidity_enabled()
    if chip_id ~= 0x60 then
        return
    end
    local ctrl_h = read_u8(0xF2)
    if ctrl_h and (ctrl_h % 8) == 0 then
        local ctrl_m = read_u8(0xF4) or 0x27
        if (ctrl_m % 4) == 0 then
            ctrl_m = 0x27
        end
        dev:write_register(0xF2, 0x01)
        -- Writing ctrl_meas back (unchanged from AP_Baro_BMP280) latches ctrl_hum
        dev:write_register(0xF4, ctrl_m)
    end
end

local function send_hygrometer(temp_c, hum_pct)
    if not (mavlink and mavlink.send_chan and string and string.pack) then
        return
    end
    if not mav_inited then
        mav_inited = true
        if mavlink.init then
            pcall(mavlink.init, mavlink, 1, 1)
        end
    end
    local t_cdeg = math.floor(temp_c * 100.0 + 0.5)
    local h_cper = math.floor(hum_pct * 100.0 + 0.5)
    if t_cdeg < -32768 then t_cdeg = -32768 elseif t_cdeg > 32767 then t_cdeg = 32767 end
    if h_cper < 0 then h_cper = 0 elseif h_cper > 10000 then h_cper = 10000 end
    -- HYGROMETER_SENSOR (#12920): int16 temperature(cdegC), uint16 humidity(c%), uint8 id
    local payload = string.pack("<i2I2B", t_cdeg, h_cper, 0)
    for ch = 0, 3 do
        pcall(mavlink.send_chan, mavlink, ch, MSG_HYGROMETER_SENSOR, payload)
    end
end

local function get_cached_bus_dev(bus)
    if bus_handles[bus] == false then
        return nil
    end
    if bus_handles[bus] ~= nil then
        return bus_handles[bus]
    end
    local ok, handle = pcall(function()
        return i2c:get_device(bus, 0x76)
    end)
    if ok and handle then
        handle:set_retries(3)
        bus_handles[bus] = handle
        return handle
    end
    bus_handles[bus] = false
    return nil
end

local function probe_bme280()
    for _, bus in ipairs(SCAN_BUSES) do
        local d = get_cached_bus_dev(bus)
        if d then
            for _, addr in ipairs(SCAN_ADDRS) do
                d:set_address(addr)
                local id = d:read_registers(0xD0)
                if id == 0x60 or id == 0x58 then
                    dev = d
                    chip_id = id
                    if read_humidity_calibration() then
                        ensure_humidity_enabled()
                        gcs:send_named_float("bme_chip", chip_id)
                        if chip_id == 0x60 then
                            gcs:send_text(6, string.format("BME280 (0x60) RH + #12920 active bus %d 0x%02X", bus, addr))
                        else
                            gcs:send_text(4, string.format("BMP280 (0x58) bus %d 0x%02X - NO RH hardware, sending 100%%", bus, addr))
                        end
                        return true
                    end
                    dev = nil
                end
            end
        end
    end
    gcs:send_named_float("bme_chip", 0.0)
    gcs:send_text(4, "BME280/BMP280 not found on I2C buses 0..3 (0x76/0x77)")
    return false
end

local function update()
    if not dev then
        if not probe_bme280() then
            return update, 5000
        end
        return update, POLL_MS
    end

    gcs:send_named_float("bme_chip", chip_id)
    if chip_id ~= 0x60 then
        -- BMP280 (0x58) has no humidity sensor silicon: publish 100% sentinel
        local bt = (baro and baro.get_temperature) and (baro:get_temperature(1) or baro:get_temperature(0) or 25.0) or 25.0
        gcs:send_named_float("hum_pct", 100.0)
        send_hygrometer(bt, 100.0)
        return update, POLL_MS
    end

    ensure_humidity_enabled()

    local t_msb = read_u8(0xFA)
    local t_lsb = read_u8(0xFB)
    local t_xlsb = read_u8(0xFC)
    local h_msb = read_u8(0xFD)
    local h_lsb = read_u8(0xFE)
    if not (t_msb and t_lsb and t_xlsb and h_msb and h_lsb) then
        return update, POLL_MS
    end

    local adc_T = t_msb * 4096 + t_lsb * 16 + math.floor(t_xlsb / 16)
    local var1 = (adc_T / 16384.0 - cal.T1 / 1024.0) * cal.T2
    local d_t = (adc_T / 131072.0 - cal.T1 / 8192.0)
    local t_fine = var1 + (d_t * d_t) * cal.T3
    local temp_c = t_fine / 5120.0

    local adc_H = h_msb * 256 + h_lsb
    local h = t_fine - 76800.0
    h = (adc_H - (cal.H4 * 64.0 + cal.H5 / 16384.0 * h))
        * (cal.H2 / 65536.0 * (1.0 + cal.H6 / 67108864.0 * h * (1.0 + cal.H3 / 67108864.0 * h)))
    h = h * (1.0 - cal.H1 * h / 524288.0)
    if h < 0.0 then h = 0.0 end
    if h > 99.9 then h = 99.9 end

    gcs:send_named_float("hum_pct", h)
    send_hygrometer(temp_c, h)

    return update, POLL_MS
end

return update()

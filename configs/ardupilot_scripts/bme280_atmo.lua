-- ArduPilot Unified Bosch BME280 / BMP280 Lua Driver (External I2C)
-- Works cleanly with BARO_PROBE_EXT=0 (zero I2C contention) OR alongside native Baro2 if active.
-- Reads Pressure + Temperature + Humidity in one burst at 2 Hz (500 ms) and broadcasts:
--   1) MAVLink SCALED_PRESSURE2 (#137 -> Mission Planner press_abs2/temp2, when Baro2 absent)
--   2) MAVLink HYGROMETER_SENSOR (#12920 -> Mission Planner hygrohumi1/hygrotemp1)
--   3) NAMED_VALUE_FLOAT bme_chip, temp_c, press_hpa, hum_pct (for ISDC GCS)

local POLL_MS = 500
local SCAN_BUSES = { 0, 1, 2, 3 }
local SCAN_ADDRS = { 0x76, 0x77 }
local MSG_SCALED_PRESSURE2 = 137
local MSG_HYGROMETER_SENSOR = 12920

local bus_handles = {}
local dev = nil
local chip_id = 0
local cal = {}
local mav_inited = false
local bad_reads = 0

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

local function read_calibration()
    cal.T1 = read_u16_le(0x88)
    cal.T2 = read_s16_le(0x8A)
    cal.T3 = read_s16_le(0x8C)
    cal.P1 = read_u16_le(0x8E)
    cal.P2 = read_s16_le(0x90)
    cal.P3 = read_s16_le(0x92)
    cal.P4 = read_s16_le(0x94)
    cal.P5 = read_s16_le(0x96)
    cal.P6 = read_s16_le(0x98)
    cal.P7 = read_s16_le(0x9A)
    cal.P8 = read_s16_le(0x9C)
    cal.P9 = read_s16_le(0x9E)
    if not (cal.T1 and cal.T2 and cal.T3 and cal.P1 and cal.P2 and cal.P3
            and cal.P4 and cal.P5 and cal.P6 and cal.P7 and cal.P8 and cal.P9) then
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

local function ensure_sensor_configured()
    local ctrl_m = read_u8(0xF4) or 0
    if chip_id == 0x60 then
        local ctrl_h = read_u8(0xF2)
        if not ctrl_h or (ctrl_h % 8) == 0 then
            dev:write_register(0xF2, 0x01)
            ctrl_m = 0x27
        end
    end
    -- Normal mode (bits 1:0 == 3) + 1x temp/press oversampling if sleeping or unconfigured
    if (ctrl_m % 4) ~= 3 then
        dev:write_register(0xF5, 0xA0)
        dev:write_register(0xF4, 0x27)
    end
end

local function init_mav()
    if not mav_inited then
        mav_inited = true
        if mavlink and mavlink.init then
            pcall(mavlink.init, mavlink, 1, 1)
        end
    end
end

local function send_hygrometer(temp_c, hum_pct)
    if not (mavlink and mavlink.send_chan and string and string.pack) then
        return
    end
    init_mav()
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

local function send_scaled_pressure2(press_hpa, temp_c)
    if not (mavlink and mavlink.send_chan and string and string.pack) then
        return
    end
    if not press_hpa or press_hpa < 200.0 or press_hpa > 1200.0 then
        return
    end
    init_mav()
    local boot_ms = 0
    if millis then
        local ok, ms = pcall(function() return math.floor(millis():tofloat()) end)
        if ok and ms then boot_ms = ms end
    end
    local t_cdeg = math.floor(temp_c * 100.0 + 0.5)
    if t_cdeg < -32768 then t_cdeg = -32768 elseif t_cdeg > 32767 then t_cdeg = 32767 end
    -- SCALED_PRESSURE2 (#137): uint32 time_boot_ms, float press_abs(hPa), float press_diff(hPa), int16 temperature(cdegC)
    local payload = string.pack("<I4ffi2", boot_ms, press_hpa, 0.0, t_cdeg)
    for ch = 0, 3 do
        pcall(mavlink.send_chan, mavlink, ch, MSG_SCALED_PRESSURE2, payload)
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
                    if read_calibration() then
                        ensure_sensor_configured()
                        gcs:send_named_float("bme_chip", chip_id)
                        if chip_id == 0x60 then
                            gcs:send_text(6, string.format("BME280 (0x60) P+T+RH (#137+#12920) bus %d 0x%02X", bus, addr))
                        else
                            gcs:send_text(4, string.format("BMP280 (0x58) P+T bus %d 0x%02X - NO RH hardware", bus, addr))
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
        bad_reads = 0
        return update, POLL_MS
    end

    ensure_sensor_configured()

    local p_msb = read_u8(0xF7)
    local p_lsb = read_u8(0xF8)
    local p_xlsb = read_u8(0xF9)
    local t_msb = read_u8(0xFA)
    local t_lsb = read_u8(0xFB)
    local t_xlsb = read_u8(0xFC)
    if not (p_msb and p_lsb and p_xlsb and t_msb and t_lsb and t_xlsb) then
        bad_reads = bad_reads + 1
        if bad_reads >= 5 then
            dev = nil
            chip_id = 0
            bad_reads = 0
            return update, 2000
        end
        return update, POLL_MS
    end

    local adc_T = t_msb * 4096 + t_lsb * 16 + math.floor(t_xlsb / 16)
    local var1 = (adc_T / 16384.0 - cal.T1 / 1024.0) * cal.T2
    local d_t = (adc_T / 131072.0 - cal.T1 / 8192.0)
    local t_fine = var1 + (d_t * d_t) * cal.T3
    local temp_c = t_fine / 5120.0

    local adc_P = p_msb * 4096 + p_lsb * 16 + math.floor(p_xlsb / 16)
    local pv1 = (t_fine / 2.0) - 64000.0
    local pv2 = pv1 * pv1 * cal.P6 / 32768.0
    pv2 = pv2 + pv1 * cal.P5 * 2.0
    pv2 = (pv2 / 4.0) + (cal.P4 * 65536.0)
    pv1 = (cal.P3 * pv1 * pv1 / 524288.0 + cal.P2 * pv1) / 524288.0
    pv1 = (1.0 + pv1 / 32768.0) * cal.P1
    local press_hpa = nil
    if pv1 ~= 0.0 then
        local p = 1048576.0 - adc_P
        p = (p - (pv2 / 4096.0)) * 6250.0 / pv1
        pv1 = cal.P9 * (p / 32768.0) * (p / 65536.0)
        pv2 = p * cal.P8 / 32768.0
        p = p + (pv1 + pv2 + cal.P7) / 16.0
        press_hpa = p / 100.0
    end

    local h = 100.0
    if chip_id == 0x60 then
        local h_msb = read_u8(0xFD)
        local h_lsb = read_u8(0xFE)
        if not (h_msb and h_lsb) then
            bad_reads = bad_reads + 1
            if bad_reads >= 5 then
                dev = nil
                chip_id = 0
                bad_reads = 0
                return update, 2000
            end
            return update, POLL_MS
        end
        local adc_H = h_msb * 256 + h_lsb
        h = t_fine - 76800.0
        h = (adc_H - (cal.H4 * 64.0 + cal.H5 / 16384.0 * h))
            * (cal.H2 / 65536.0 * (1.0 + cal.H6 / 67108864.0 * h * (1.0 + cal.H3 / 67108864.0 * h)))
        h = h * (1.0 - cal.H1 * h / 524288.0)
        if h < 0.0 then h = 0.0 end
        if h > 99.9 then h = 99.9 end
    end
    bad_reads = 0

    gcs:send_named_float("bme_chip", chip_id)
    gcs:send_named_float("temp_c", temp_c)
    if press_hpa then
        gcs:send_named_float("press_hpa", press_hpa)
    end
    gcs:send_named_float("hum_pct", h)

    local native_baro2_ok = baro and baro.num_instances and baro:num_instances() >= 2 and baro:get_pressure(1)
    if not native_baro2_ok and press_hpa then
        send_scaled_pressure2(press_hpa, temp_c)
    end
    send_hygrometer(temp_c, h)

    return update, POLL_MS
end

return update()

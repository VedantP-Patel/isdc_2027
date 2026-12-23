-- ArduPilot Lua Driver for Bosch BME280 / BMP280 on Pixhawk External I2C
-- Streams compensated Temperature (temp_c), Pressure (press_hpa), Relative Humidity (hum_pct),
-- and Chip ID diagnostic (bme_chip: 0x60=BME280, 0x58=BMP280, 0=not found) over MAVLink NAMED_VALUE_FLOAT (#251).
-- When Chip ID is 0x58 (BMP280 without humidity hardware), publishes hum_pct = 100.0% as explicit sentinel.
-- Uses 1 cached I2C handle per bus (<= 4 total, respecting ArduPilot SCRIPTING_MAX_NUM_I2C_DEVICE=4) + set_address().

local POLL_MS = 1000
local SCAN_BUSES = { 0, 1, 2, 3 }
local SCAN_ADDRS = { 0x76, 0x77 }

local bus_handles = {}
local dev = nil
local chip_id = 0
local cal = {}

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
    if not (cal.T1 and cal.T2 and cal.T3 and cal.P1 and cal.P9) then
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
                        if chip_id == 0x60 then
                            dev:write_register(0xF2, 0x01) -- ctrl_hum: 1x humidity before ctrl_meas
                        end
                        dev:write_register(0xF5, 0xA0) -- config: 1000ms standby, filter off
                        dev:write_register(0xF4, 0x27) -- ctrl_meas: 1x T, 1x P, normal mode
                        gcs:send_named_float("bme_chip", chip_id)
                        if chip_id == 0x60 then
                            gcs:send_text(6, string.format("BME280 (0x60) T+P+RH active on bus %d 0x%02X", bus, addr))
                        else
                            gcs:send_text(4, string.format("BMP280 (0x58) on bus %d 0x%02X - NO RH, sending 100%%", bus, addr))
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

    local p_msb = read_u8(0xF7)
    local p_lsb = read_u8(0xF8)
    local p_xlsb = read_u8(0xF9)
    local t_msb = read_u8(0xFA)
    local t_lsb = read_u8(0xFB)
    local t_xlsb = read_u8(0xFC)
    if not (p_msb and p_lsb and p_xlsb and t_msb and t_lsb and t_xlsb) then
        gcs:send_named_float("bme_chip", chip_id)
        return update, POLL_MS
    end

    local adc_P = p_msb * 4096 + p_lsb * 16 + math.floor(p_xlsb / 16)
    local adc_T = t_msb * 4096 + t_lsb * 16 + math.floor(t_xlsb / 16)

    -- Temperature compensation (Bosch BME280 Datasheet §8.1 floating-point)
    local var1 = (adc_T / 16384.0 - cal.T1 / 1024.0) * cal.T2
    local d_t = (adc_T / 131072.0 - cal.T1 / 8192.0)
    local var2 = (d_t * d_t) * cal.T3
    local t_fine = var1 + var2
    local temp_c = t_fine / 5120.0

    -- Pressure compensation (hPa)
    local press_hpa = nil
    local pv1 = (t_fine / 2.0) - 64000.0
    local pv2 = pv1 * pv1 * cal.P6 / 32768.0
    pv2 = pv2 + pv1 * cal.P5 * 2.0
    pv2 = (pv2 / 4.0) + (cal.P4 * 65536.0)
    pv1 = (cal.P3 * pv1 * pv1 / 524288.0 + cal.P2 * pv1) / 524288.0
    pv1 = (1.0 + pv1 / 32768.0) * cal.P1
    if pv1 ~= 0.0 then
        local p = 1048576.0 - adc_P
        p = (p - (pv2 / 4096.0)) * 6250.0 / pv1
        pv1 = cal.P9 * p * p / 2147483648.0
        pv2 = p * cal.P8 / 32768.0
        press_hpa = (p + (pv1 + pv2 + cal.P7) / 16.0) / 100.0
    end

    gcs:send_named_float("bme_chip", chip_id)
    if temp_c > -55.0 and temp_c < 90.0 then
        gcs:send_named_float("temp_c", temp_c)
    end
    if press_hpa and press_hpa > 200.0 and press_hpa < 1200.0 then
        gcs:send_named_float("press_hpa", press_hpa)
    end

    if chip_id == 0x60 then
        local h_msb = read_u8(0xFD)
        local h_lsb = read_u8(0xFE)
        if h_msb and h_lsb then
            local adc_H = h_msb * 256 + h_lsb
            local h = t_fine - 76800.0
            h = (adc_H - (cal.H4 * 64.0 + cal.H5 / 16384.0 * h))
                * (cal.H2 / 65536.0 * (1.0 + cal.H6 / 67108864.0 * h * (1.0 + cal.H3 / 67108864.0 * h)))
            h = h * (1.0 - cal.H1 * h / 524288.0)
            if h < 0.0 then h = 0.0 end
            if h > 99.9 then h = 99.9 end
            gcs:send_named_float("hum_pct", h)
        end
    else
        -- BMP280 (0x58) lacks humidity sensor silicon: publish 100% sentinel
        gcs:send_named_float("hum_pct", 100.0)
    end

    return update, POLL_MS
end

return update()

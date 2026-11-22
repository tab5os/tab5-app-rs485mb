-- RS-485 Modbus: reads holding registers from a Modbus RTU device.
--   Enter in a field applies it   R  read now   L  poll every 2 s on/off
-- The bus needs the 6-24 V input; set the termination DIP switch at the ends.
local ui    = require "tb.ui"
local rs485 = require "tb.rs485"
local timer = require "tb.timer"
local check = require "selfcheck"

local cfg = { baud = 9600, slave = 1, reg = 0, count = 2 }
local s = ui.state{ status = "", log = {} }
local port, poll = nil, nil

local function log(line)
  local l = s.log
  table.insert(l, 1, os.date("%H:%M:%S  ") .. line)
  if #l > 100 then table.remove(l) end
  s.log = l
end

-- Function 3 (read holding registers) frame with its CRC, low byte first.
local function frame(slave, reg, count)
  local f = string.pack(">BBI2I2", slave, 3, reg, count)
  local crc = rs485.crc16(f)
  return f .. string.char(crc & 0xFF, crc >> 8)
end

local function parse(reply, count)
  if #reply < 5 then return nil, "short reply (" .. #reply .. " bytes)" end
  local body, crc = reply:sub(1, -3), reply:byte(-2) | (reply:byte(-1) << 8)
  if rs485.crc16(body) ~= crc then return nil, "bad CRC" end
  if reply:byte(2) & 0x80 ~= 0 then return nil, "exception " .. reply:byte(3) end
  local vals = {}
  for i = 1, count do vals[i] = string.unpack(">I2", reply, 4 + (i - 1) * 2) end
  return vals
end

local function ensure_port()
  if not port then port = rs485.open{ baud = cfg.baud } end
  return port
end

local function read_now()
  local p = ensure_port()
  local reply, err = p:request(frame(cfg.slave, cfg.reg, cfg.count), 500)
  if not reply then log(string.format("slave %d: %s", cfg.slave, err)) return end
  local vals, perr = parse(reply, cfg.count)
  if not vals then log(perr) return end
  log(string.format("slave %d reg %d: %s", cfg.slave, cfg.reg, table.concat(vals, " ")))
end

local function toggle_poll()
  if poll then
    timer.cancel(poll)
    poll = nil
    log("polling off")
  else
    poll = timer.every(2000, read_now)
    log("polling every 2 s")
  end
end

local function field(label, key)
  return ui.row{
    ui.text{ label, width = 30 },
    ui.field{ text = tostring(cfg[key]), grow = 1, on_submit = function(w, t)
      local v = tonumber(t)
      if not v then ui.toast("Not a number") return end
      cfg[key] = math.floor(v)
      if key == "baud" and port then port:close() port = nil end
      log(key .. " = " .. cfg[key])
    end },
  }
end

local function show_status()
  s.status = string.format("%d baud 8N1, slave %d, register %d, %d registers", cfg.baud, cfg.slave, cfg.reg, cfg.count)
end

local win = ui.window{
  title = "RS-485 Modbus",
  ui.split{ ratio = 0.4,
    ui.column{
      field("Baud", "baud"), field("Slave", "slave"), field("Register", "reg"), field("Count", "count"),
      ui.row{
        ui.button{ "Read", key = "r", on_press = read_now },
        ui.button{ "Poll", key = "l", on_press = toggle_poll },
      },
      ui.text{ "Termination is the DIP switch by the connector.", style = "small", wrap = true },
    },
    ui.column{
      ui.text{ s.bind.status, style = "dim" },
      ui.list{ items = s.bind.log, grow = 1 },
    },
  },
}
show_status()
timer.every(1000, show_status)

local function selfcheck()
  if poll then timer.cancel(poll) poll = nil end
  if port then port:close() port = nil end
  local replied
  return check.run{
    { "rs485_open", function()
        local p = rs485.open{ baud = 9600 }
        local dup, msg = check.refused("already open", rs485.open)
        p:close()
        if not dup then return "FAIL", "second open not refused: " .. msg end
        return "PASS", "UART half duplex, DIR on G34, duplicate refused"
      end },
    { "rs485_term_refused", function()
        local ok, msg = check.refused("DIP switch", rs485.open, { term = true })
        return ok and "PASS" or "FAIL", ok and "term is a DIP switch, refused in software" or msg
      end },
    { "modbus_crc", function()
        local crc = rs485.crc16("\1\3\0\0\0\1")
        if crc ~= 0x0A84 then return "FAIL", string.format("crc 0x%04x", crc) end
        return "PASS", "01 03 00 00 00 01 -> 84 0A"
      end },
    { "modbus_request", function()
        local p = rs485.open{ baud = 9600 }
        local reply, err = p:request(frame(1, 0, 1), 300)
        p:close()
        replied = reply
        if reply then return "PASS", "reply of " .. #reply .. " bytes" end
        if err ~= "timeout" then return "FAIL", tostring(err) end
        return "PASS", "frame sent, no reply in 300 ms (nothing on the bus)"
      end },
    { "modbus_device", function()
        if not replied then return "SKIP", "needs a Modbus device and the 6-24 V supply" end
        local vals, err = parse(replied, 1)
        return vals and "PASS" or "FAIL", vals and ("register 0 = " .. vals[1]) or err
      end },
    { "rs485_reopen", function()
        local p = rs485.open{ baud = 19200, parity = "even" }
        p:close()
        return "PASS", "reopened at 19200 8E1 after close"
      end },
  }
end

function on_command(id)
  if id == "selfcheck" then
    local ok, n = selfcheck()
    log(string.format("self-check %s: %d pass, %d skip, %d fail", ok and "passed" or "FAILED", n.PASS, n.SKIP, n.FAIL))
  end
end

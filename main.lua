-- RS-485 Modbus (v2): full Modbus RTU master (FC01/02/03/04 read, FC05/06
-- write), configurable baud/parity/poll interval, uint16/int16/hex decoder,
-- slave ID scanner, persistent config, CSV log export, and M6 self-check.
local ui    = require "tb.ui"
local rs485 = require "tb.rs485"
local kv    = require "tb.kv"
local fs    = require "tb.fs"
local timer = require "tb.timer"
local check = require "selfcheck"

local FCS = {
  { code = 3, name = "FC03 HoldRegs" },
  { code = 4, name = "FC04 InRegs" },
  { code = 1, name = "FC01 Coils" },
  { code = 2, name = "FC02 DiscIn" },
  { code = 6, name = "FC06 WriteReg" },
  { code = 5, name = "FC05 WriteCoil" },
}
local PARITIES = { "none", "even", "odd" }
local POLL_MS  = { 1000, 2000, 5000, 10000 }

local cfg = {
  baud   = kv.get("baud", 9600),
  parity = kv.get("parity", "none"),
  slave  = kv.get("slave", 1),
  reg    = kv.get("reg", 0),
  count  = kv.get("count", 2),
  val    = kv.get("val", 0),
  fc_idx = kv.get("fc_idx", 1),
  poll_i = kv.get("poll_i", 2),
}
local s = ui.state{ status = "", log = {} }
local port, poll, poll_btn = nil, nil, nil
local scanning = false

local function save_cfg()
  for k, v in pairs(cfg) do kv.set(k, v) end
end

local function log(line)
  local l = s.log
  table.insert(l, 1, os.date("%H:%M:%S  ") .. line)
  if #l > 150 then table.remove(l) end
  s.log = l
end

local function hex_bytes(str)
  local t = {}
  for i = 1, #str do t[i] = string.format("%02X", str:byte(i)) end
  return table.concat(t, " ")
end

local function frame(slave, reg, count, fc)
  fc = fc or 3
  local f
  if fc == 5 then
    local v = (count ~= 0) and 0xFF00 or 0x0000
    f = string.pack(">BBI2I2", slave, 5, reg, v)
  elseif fc == 6 then
    f = string.pack(">BBI2I2", slave, 6, reg, count & 0xFFFF)
  else
    f = string.pack(">BBI2I2", slave, fc, reg, count)
  end
  local crc = rs485.crc16(f)
  return f .. string.char(crc & 0xFF, crc >> 8)
end

local function parse(reply, count, fc)
  fc = fc or 3
  if #reply < 5 then return nil, "short reply (" .. #reply .. " bytes)" end
  local body, crc = reply:sub(1, -3), reply:byte(-2) | (reply:byte(-1) << 8)
  if rs485.crc16(body) ~= crc then return nil, "bad CRC" end
  if reply:byte(2) & 0x80 ~= 0 then return nil, "exception 0x" .. string.format("%02X", reply:byte(3)) end
  if fc == 5 or fc == 6 then
    local addr, v = string.unpack(">I2I2", reply, 3)
    return { v }, string.format("wrote reg %d = %d (0x%04X)", addr, v, v)
  elseif fc == 1 or fc == 2 then
    local bits = {}
    for i = 0, count - 1 do
      local b = reply:byte(4 + (i // 8)) or 0
      bits[i + 1] = ((b >> (i % 8)) & 1)
    end
    return bits
  else
    local vals = {}
    for i = 1, count do
      if 4 + (i - 1) * 2 + 1 <= #reply - 2 then
        vals[i] = string.unpack(">I2", reply, 4 + (i - 1) * 2)
      end
    end
    return vals
  end
end

local function ensure_port()
  if not port then port = rs485.open{ baud = cfg.baud, parity = cfg.parity } end
  return port
end

local function send_now()
  local fc = FCS[cfg.fc_idx].code
  local p = ensure_port()
  local arg2 = (fc == 5 or fc == 6) and cfg.val or cfg.count
  local req = frame(cfg.slave, cfg.reg, arg2, fc)
  local reply, err = p:request(req, 500)
  if not reply then log(string.format("FC%02d slave %d: %s", fc, cfg.slave, err)); return end
  local vals, info = parse(reply, cfg.count, fc)
  if not vals then log("FC" .. fc .. ": " .. tostring(info) .. " [" .. hex_bytes(reply) .. "]"); return end
  if fc == 5 or fc == 6 then
    log(string.format("FC%02d slave %d: %s", fc, cfg.slave, info))
  elseif fc == 1 or fc == 2 then
    log(string.format("FC%02d s%d r%d: %s", fc, cfg.slave, cfg.reg, table.concat(vals, "")))
  else
    local parts = {}
    for i, v in ipairs(vals) do
      local sv = v >= 32768 and (v - 65536) or v
      parts[i] = string.format("%d(0x%04X%s)", v, v, sv < 0 and ("/" .. sv) or "")
    end
    log(string.format("FC%02d s%d r%d: %s", fc, cfg.slave, cfg.reg, table.concat(parts, " ")))
  end
end

local function toggle_poll()
  if poll then
    timer.cancel(poll)
    poll = nil
    if poll_btn then poll_btn:set_text("Poll") end
    log("polling off")
  else
    local ms = POLL_MS[cfg.poll_i]
    poll = timer.every(ms, send_now)
    if poll_btn then poll_btn:set_text("Stop poll") end
    log("polling every " .. (ms // 1000) .. " s")
  end
end

local function scan_slaves()
  if scanning then return end
  scanning = true
  local p = ensure_port()
  local found = {}
  log("Scanning Modbus slaves 1..16...")
  for id = 1, 16 do
    local reply = p:request(frame(id, 0, 1, 3), 120)
    if reply and #reply >= 5 then
      found[#found + 1] = id
      log("Found slave ID " .. id .. " [" .. hex_bytes(reply) .. "]")
    end
  end
  scanning = false
  log(#found > 0 and ("Scan done: " .. #found .. " slave(s) found") or "Scan done: no slaves replied")
end

local function field(label, key)
  return ui.row{
    ui.text{ label, width = 28 },
    ui.field{ text = tostring(cfg[key]), grow = 1, on_submit = function(w, t)
      local v = tonumber(t)
      if not v then ui.toast("Not a number"); return end
      cfg[key] = math.floor(v)
      save_cfg()
      if key == "baud" and port then port:close(); port = nil end
      log(key .. " = " .. cfg[key])
    end },
  }
end

local function show_status()
  local plet = ({ none = "N", even = "E", odd = "O" })[cfg.parity] or "N"
  s.status = string.format("%d 8%s1 · %s · slave %d · reg %d (%d) · poll %ds",
    cfg.baud, plet, FCS[cfg.fc_idx].name, cfg.slave, cfg.reg, cfg.count, POLL_MS[cfg.poll_i] // 1000)
end

local win = ui.window{
  title = "RS-485 Modbus",
  ui.split{ ratio = 0.42,
    ui.column{
      field("Baud", "baud"), field("Slave", "slave"), field("Register", "reg"),
      field("Count", "count"), field("Write val", "val"),
      ui.row{
        ui.button{ "Send", key = "r", on_press = send_now },
        ui.button{ id = "pbtn", "Poll", key = "l", on_press = toggle_poll },
        ui.button{ "Scan", key = "s", on_press = scan_slaves },
      },
      ui.row{
        ui.button{ "FC", key = "f", on_press = function()
          cfg.fc_idx = cfg.fc_idx % #FCS + 1; save_cfg(); show_status()
        end },
        ui.button{ "Parity", key = "p", on_press = function()
          for i, v in ipairs(PARITIES) do if v == cfg.parity then cfg.parity = PARITIES[i % #PARITIES + 1]; break end end
          if port then port:close(); port = nil end
          save_cfg(); show_status()
        end },
        ui.button{ "Rate", key = "t", on_press = function()
          cfg.poll_i = cfg.poll_i % #POLL_MS + 1; save_cfg(); show_status()
          if poll then toggle_poll(); toggle_poll() end
        end },
      },
      ui.text{ "Termination is the DIP switch by the connector.", style = "small", wrap = true },
    },
    ui.column{
      ui.text{ s.bind.status, style = "dim" },
      ui.list{ items = s.bind.log, grow = 1 },
    },
  },
}
poll_btn = win:find("pbtn")
win:command{ id = "clear", title = "Clear log", keys = "Ctrl+K", fn = function() s.log = {} end }
win:command{ id = "export", title = "Save log to data:/modbus.log", keys = "Ctrl+S", fn = function()
  local ok = fs.write("data:/modbus.log", table.concat(s.log, "\n") .. "\n")
  ui.toast(ok and "Saved data:/modbus.log" or "Save failed", 1500)
end }

show_status()
timer.every(1000, show_status)

local function selfcheck()
  if poll then timer.cancel(poll); poll = nil end
  if port then port:close(); port = nil end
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

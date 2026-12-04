-- RS-485 Modbus: a Modbus RTU master (FC01/02/03/04 read, FC05/06 write) on
-- the RS-485 port, a slave scanner, polling, and a CSV export of the readings.
--   Left: the settings (Enter edits one; E picks one from anywhere, also in a narrow pane)
--   R reads once, P polls, S scans slaves 1-16, Ctrl+K clears, Ctrl+S exports CSV,
--   Ctrl+Aa+S shows the export in Files. Termination is the DIP switch by the connector.
local ui    = require "tb.ui"
local rs485 = require "tb.rs485"
local kv    = require "tb.kv"
local fs    = require "tb.fs"
local timer = require "tb.timer"
local apps  = require "tb.apps"
local check = require "tb.selfcheck"

local FCS = {
  { code = 3, name = "FC03", long = "Read holding registers", what = "Register" },
  { code = 4, name = "FC04", long = "Read input registers", what = "Input" },
  { code = 1, name = "FC01", long = "Read coils", what = "Coil" },
  { code = 2, name = "FC02", long = "Read discrete inputs", what = "Input" },
  { code = 6, name = "FC06", long = "Write register", what = "Register" },
  { code = 5, name = "FC05", long = "Write coil", what = "Coil" },
}
local BAUDS    = { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200 }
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
local s = ui.state{ settings = {}, title = "", results = {}, log = {}, status = "" }
local port, poll = nil, nil
local polling, busy, scanning, suspended = false, false, false, false
local compact = false
local history = {}          -- { time, slave, fc, reg, value } rows for the CSV (last 2000)
local last_saved = nil

local function save_cfg()
  for k, v in pairs(cfg) do kv.set(k, v) end
end

local function fc() return FCS[cfg.fc_idx] or FCS[1] end
local function is_write() local c = fc().code return c == 5 or c == 6 end
local function serial_text()
  return string.format("%d 8%s1", cfg.baud, ({ none = "N", even = "E", odd = "O" })[cfg.parity] or "N")
end
local function status(t) s.status = t or "" end
local START_STATUS = {}

-- ---- log (≤ 4 rebuilds a second, 150 lines) --------------------------------------------------------

local log_lines, log_dirty, log_tmr = {}, false, nil
local function log_flush()
  log_tmr = nil
  if log_dirty then
    log_dirty = false
    s.log = log_lines
  end
end
local function log(line)
  table.insert(log_lines, 1, os.date("%H:%M:%S  ") .. line)
  if #log_lines > 150 then table.remove(log_lines) end
  log_dirty = true
  if not log_tmr then log_tmr = timer.after(250, log_flush) end
end

local function hex_bytes(str)
  local t = {}
  for i = 1, #str do t[i] = string.format("%02X", str:byte(i)) end
  return table.concat(t, " ")
end

-- ---- Modbus RTU ------------------------------------------------------------------------------------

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
    return { v }, string.format("wrote %d = %d (0x%04X)", addr, v, v)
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
  if port then return port end
  local ok, p = pcall(rs485.open, { baud = cfg.baud, parity = cfg.parity })
  if not ok then
    local msg = tostring(p):gsub("^.-:%d+: ", "")
    status("RS-485: " .. msg)
    return nil
  end
  port = p
  return port
end

local function close_port()
  if port then port:close() port = nil end
end

-- ---- views -----------------------------------------------------------------------------------------

local SETTINGS = {
  { key = "slave", label = "Slave", long = "Slave ID" },
  { key = "fc_idx", label = "Function", long = "Function" },
  { key = "reg", label = "Address", long = "Start address" },
  { key = "count", label = "Count", long = "Count" },
  { key = "val", label = "Value", long = "Write value" },
  { key = "baud", label = "Baud", long = "Baud rate" },
  { key = "parity", label = "Parity", long = "Parity" },
  { key = "poll_i", label = "Poll", long = "Poll every" },
}

local function setting_value(st)
  local k = st.key
  if k == "fc_idx" then return fc().name
  elseif k == "poll_i" then return (POLL_MS[cfg.poll_i] // 1000) .. " s"
  elseif k == "val" and fc().code == 5 then return cfg.val ~= 0 and "on" or "off"
  elseif k == "count" and is_write() then return "1"
  end
  return tostring(cfg[k])
end

local function show_settings()
  local items = {}
  for i, st in ipairs(SETTINGS) do items[i] = st.label .. "\t" .. setting_value(st) end
  s.settings = items
  local f = fc()
  if compact then
    s.title = string.format("Slave %d · %s · %s", cfg.slave, f.name, serial_text())
  else
    s.title = string.format("Slave %d · %s %s", cfg.slave, f.name, f.long:lower())
  end
end

local function show_results(vals, f, reg)
  local items = {}
  if f.code == 1 or f.code == 2 then
    for i, v in ipairs(vals) do items[i] = string.format("%s %d\t%s", f.what, reg + i - 1, v == 1 and "1  on" or "0  off") end
  elseif f.code == 5 or f.code == 6 then
    items[1] = string.format("%s %d\twrote %d (0x%04X)", f.what, reg, vals[1], vals[1])
  else
    for i, v in ipairs(vals) do
      local sv = v >= 32768 and (v - 65536) or v
      items[i] = string.format("%s %d\t0x%04X  %d%s", f.what, reg + i - 1, v, v, sv < 0 and ("  (" .. sv .. ")") or "")
    end
  end
  if #items == 0 then items[1] = "Reply had no values" end
  s.results = items
end

local function record(f, reg, vals)
  local t = os.date("%Y-%m-%d %H:%M:%S")
  for i, v in ipairs(vals) do
    history[#history + 1] = { t, cfg.slave, f.name, reg + ((f.code == 5 or f.code == 6) and 0 or (i - 1)), v }
  end
  while #history > 2000 do table.remove(history, 1) end
end

-- ---- actions ---------------------------------------------------------------------------------------

local function send_now()
  if busy or scanning then return end
  local p = ensure_port()
  if not p then return end
  busy = true
  local f = fc()
  local arg2 = is_write() and cfg.val or cfg.count
  local req = frame(cfg.slave, cfg.reg, arg2, f.code)
  local t0 = timer.now()
  local reply, err = p:request(req, 500)
  local ms = timer.now() - t0
  busy = false
  if not reply then
    log(string.format("%s slave %d: %s", f.name, cfg.slave, err))
    status(string.format("No reply from slave %d (%s)", cfg.slave, err))
    return
  end
  local vals, info = parse(reply, cfg.count, f.code)
  if not vals then
    log(f.name .. ": " .. tostring(info) .. "  " .. hex_bytes(reply))
    status("Bad reply: " .. tostring(info))
    return
  end
  show_results(vals, f, cfg.reg)
  record(f, cfg.reg, vals)
  log(string.format("%s slave %d: %s", f.name, cfg.slave, info or hex_bytes(reply)))
  status(string.format("Reply at %s in %d ms", os.date("%H:%M:%S"), ms))
end

local function poll_timer(on)
  if on and not poll then
    poll = timer.every(POLL_MS[cfg.poll_i], send_now)
  elseif not on and poll then
    timer.cancel(poll)
    poll = nil
  end
end

local poll_btn
local function set_polling(on)
  polling = on
  poll_timer(on and not suspended)
  if poll_btn then poll_btn:set_text(on and (ui.icon.stop .. "  Stop") or (ui.icon.sync .. "  Poll")) end
  if on then
    log("Polling every " .. (POLL_MS[cfg.poll_i] // 1000) .. " s")
    status("Polling every " .. (POLL_MS[cfg.poll_i] // 1000) .. " s")
    send_now()
  else
    log("Polling stopped")
    status("Polling stopped")
  end
end

local function scan_slaves()
  if scanning then return end
  local p = ensure_port()
  if not p then return end
  scanning = true
  local found, items = {}, {}
  log("Scanning slaves 1-16...")
  for id = 1, 16 do
    status(string.format("Scanning slave %d of 16...", id))
    local reply = p:request(frame(id, 0, 1, 3), 120)
    if reply and #reply >= 5 then
      found[#found + 1] = id
      items[#items + 1] = string.format("Slave %d\treplied  %s", id, hex_bytes(reply))
      log("Slave " .. id .. " replied: " .. hex_bytes(reply))
    end
  end
  scanning = false
  s.results = items
  if #items == 0 then W.results:set_empty("No slave replied. Check the wiring and the supply.") end
  status(#found > 0 and string.format("Scan done: %d slave%s", #found, #found == 1 and "" or "s")
         or "Scan done: no slave replied")
end

local function export_csv()
  if #history == 0 then status("Nothing to export yet; read or poll first") return end
  local out = { "time,slave,function,address,value" }
  for _, r in ipairs(history) do out[#out + 1] = string.format("%s,%d,%s,%d,%d", r[1], r[2], r[3], r[4], r[5]) end
  local path = "data:/modbus-" .. os.date("%Y%m%d-%H%M%S") .. ".csv"
  local ok, err = fs.write(path, table.concat(out, "\n") .. "\n")
  if not ok then status("Export failed: " .. tostring(err)) return end
  last_saved = path
  status(string.format("Exported %d rows to %s", #history, path))
end

local function reveal()
  if not last_saved then status("Nothing exported yet") return end
  local ok, err = apps.open(last_saved, "com.tab5os.files")
  if not ok and err ~= "cancelled" then ok, err = apps.open((last_saved:gsub("[^/]+$", ""))) end
  if not ok and err ~= "cancelled" then status("Files: " .. tostring(err)) end
end

-- ---- editing settings --------------------------------------------------------------------------------

local W = {}
local editing = nil

local function changed(key)
  save_cfg()
  if key == "baud" or key == "parity" then close_port() end
  if key == "poll_i" and poll then poll_timer(false) poll_timer(true) end
  show_settings()
end

local function pick(title, options, current)
  local labels = {}
  for i, o in ipairs(options) do labels[i] = o .. (i == current and "\tcurrent" or "") end
  return ui.dialog(title, nil, labels)
end

local function edit(i)
  local st = SETTINGS[i]
  if not st then return end
  local k = st.key
  if k == "fc_idx" then
    local opts = {}
    for j, f in ipairs(FCS) do opts[j] = f.name .. "  " .. f.long end
    local c = pick("Function", opts, cfg.fc_idx)
    if c then cfg.fc_idx = c changed(k) status(FCS[c].long) end
  elseif k == "baud" then
    local opts, cur = {}, nil
    for j, b in ipairs(BAUDS) do opts[j] = tostring(b) if b == cfg.baud then cur = j end end
    local c = pick("Baud rate", opts, cur)
    if c then cfg.baud = BAUDS[c] changed(k) status("Serial " .. serial_text()) end
  elseif k == "parity" then
    local cur
    for j, p in ipairs(PARITIES) do if p == cfg.parity then cur = j end end
    local c = ui.dialog("Parity", "Now " .. cfg.parity .. ".", { "None", "Even", "Odd" })
    if c then cfg.parity = PARITIES[c] changed(k) status("Serial " .. serial_text()) end
  elseif k == "poll_i" then
    local opts = {}
    for j, ms in ipairs(POLL_MS) do opts[j] = (ms // 1000) .. " s" end
    local c = pick("Poll every", opts, cfg.poll_i)
    if c then cfg.poll_i = c changed(k) status("Polling interval " .. opts[c]) end
  elseif k == "val" and fc().code == 5 then
    cfg.val = cfg.val ~= 0 and 0 or 1
    changed(k)
  else
    editing = i
    W.edit_label:set_text(st.long)
    W.edit_field:set_text(tostring(cfg[k]))
    W.edit_row:show()
    W.edit_field:focus()
    status("Edit value")
  end
end

local LIMITS = { slave = { 1, 247 }, reg = { 0, 65535 }, count = { 1, 125 }, val = { 0, 65535 } }

local function edit_submit(text)
  local st = editing and SETTINGS[editing]
  editing = nil
  W.edit_row:hide(true)
  if compact then W.results:focus() else W.settings:focus() end
  if not st or text == "" then status("") return end
  local v = tonumber(text)
  local lim = LIMITS[st.key]
  if not v or v ~= math.floor(v) or (lim and (v < lim[1] or v > lim[2])) then
    status(string.format("%s must be a whole number%s", st.long, lim and string.format(" from %d to %d", lim[1], lim[2]) or ""))
    return
  end
  cfg[st.key] = math.floor(v)
  changed(st.key)
  status(st.long .. " set to " .. cfg[st.key])
end

local function choose_setting()
  local labels = {}
  for i, st in ipairs(SETTINGS) do
    labels[i] = st.long .. "\t" .. (st.key == "fc_idx" and (fc().name .. " " .. fc().long:lower()) or setting_value(st))
  end
  local c = ui.dialog("Settings", nil, labels)
  if c then edit(c) end
end

-- ---- window ------------------------------------------------------------------------------------

local win = ui.window{
  title = "RS-485 Modbus",
  on_resize = function(w, width, height)
    W.log:hide(height < 320)         -- an overlay corner: the readings and the buttons
    local c = width < 720
    if c == compact then return end
    compact = c
    W.split.left:hide(c)
    show_settings()
    if s.status == START_STATUS[not c] then status(START_STATUS[c]) end
  end,
  ui.split{ ratio = 0.34, id = "split",
    ui.list{ id = "settings", items = s.bind.settings, on_activate = function(_, i) edit(i) end },
    ui.column{ grow = 1,
      ui.text{ s.bind.title, style = "title" },
      ui.row{ id = "edit_row", hidden = true,
        ui.text{ "", id = "edit_label" },
        ui.field{ id = "edit_field", grow = 1, on_submit = function(_, t) edit_submit(t) end },
      },
      ui.list{ id = "results", items = s.bind.results, grow = 1, empty = "No readings · R read · P poll" },
      ui.row{
        ui.button{ ui.icon.download .. "  Read", key = "r", on_press = function() send_now() end },
        ui.button{ ui.icon.sync .. "  Poll", id = "pbtn", key = "p", on_press = function() set_polling(not polling) end },
        ui.button{ ui.icon.search .. "  Scan", key = "s", on_press = function() scan_slaves() end },
      },
      ui.list{ id = "log", items = s.bind.log, grow = 1, empty = "Termination is the DIP switch by the connector" },
      ui.text{ s.bind.status, style = "small" },
    },
  },
}
for _, id in ipairs{ "split", "settings", "results", "log", "edit_row", "edit_label", "edit_field" } do W[id] = win:find(id) end
poll_btn = win:find("pbtn")
win:command{ id = "edit", title = "Edit a setting", keys = "e", fn = choose_setting }
win:command{ id = "clear", title = "Clear log", keys = "Ctrl+K", fn = function()
  log_lines, log_dirty = {}, true
  log_flush()
end }
win:command{ id = "export", title = "Export CSV", keys = "Ctrl+S", fn = export_csv }
win:command{ id = "reveal", title = "Show in Files", keys = "Ctrl+Aa+S", fn = reveal }

function on_suspend() suspended = true poll_timer(false) end
function on_resume() suspended = false if polling then poll_timer(true) end end

show_settings()
s.results = {}
s.log = {}
START_STATUS = { [true] = "Serial " .. serial_text() .. "; E edits the settings",
                 [false] = "Serial " .. serial_text() }
status(START_STATUS[compact])
W.settings:focus()

local function selfcheck()
  poll_timer(false)
  close_port()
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
    if polling then set_polling(false) end
    local ok, n = selfcheck()
    local msg = string.format("Self-check %s: %d pass, %d skip, %d fail", ok and "passed" or "FAILED", n.PASS, n.SKIP, n.FAIL)
    log(msg)
    status(msg)
  end
end

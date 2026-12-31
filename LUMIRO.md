# Lumiro Controller Integration

Implementation of the Lumiro LED-controller handoff for this WLED ESP8266 fork.

## Identity / setup AP

- `id`: 12 uppercase hex characters from the controller MAC (no separators), e.g. `A1B2C3D4E5F6`. Not WLED's 42-char `deviceId`.
- Setup AP SSID: `Lumiro-LED-XXXX`, where `XXXX` is the last 4 characters of `id` (uppercase).
- Setup AP password: `lumiro-setup` (WPA2).
- Setup AP IP: WLED's `4.3.2.1` with DHCP; discoverable via `WiFi.gatewayIP()`.
- The normal WLED web UI remains available at `/` while the setup AP is open.

## Setup / recovery AP lifecycle (`wled00/lumiro.cpp`)

- Unconfigured: setup AP opens immediately on first boot.
- Configured + unhealthy (not associated, no valid IP, or zero gateway): home connection is retried for 40 s before the setup AP is reopened in recovery mode.
- Open cycle: 30 minutes open, 60 seconds quiet (AP off), then auto-reopen and repeat while unconfigured or in recovery. A power cycle also reopens immediately when unconfigured.
- A connected AP client keeps the AP from timing out.
- After `POST /lumiro/provision` returns `200`, the AP stays up for 4 seconds (Lumiro requires at least 3 s), then the AP closes and WLED reconnects to the home network using the saved static IP/gateway/subnet/DNS.

## Endpoints

### `POST /lumiro/provision`
Allowed only from a client on the setup AP subnet and only while unconfigured, in recovery, or during a provision grace period.

Required JSON body:
```json
{
  "ssid": "HomeWiFi",
  "pass": "home-password",
  "ip": "192.168.1.101",
  "gateway": "192.168.1.1",
  "subnet": "255.255.255.0",
  "dns": "192.168.1.1",
  "hostname": "lumiro-led-a1b2",
  "name": "Lumiro LED"
}
```
- All fields are validated before anything is changed.
- `dns` must be a valid IPv4 string; an empty string falls back to `gateway`.
- Success: `200 {"ok":true}` (accepted/saved; home connection follows).
- Failure: `400`/`403` with `{"ok":false,"error":"..."}` and no partial writes.
- Credentials, static IP, gateway/subnet, DNS and mDNS hostname are saved to WLED config (`configNeedsWrite`).

### `POST /lumiro/config`
Allowed only from a client on the same subnet as the controller's normal home network interface (not setup-AP clients). No PIN or token.

```json
{ "led_count": 224 }
```
- `led_count` range: 10–512; single output bus only.
- Accepted while DDP is streaming. Applies via WLED's standard bus re-init path (`doInitBusses`) and persists the new count; output briefly reinitializes and auto-segment bounds may reset.
- Success: `200 {"ok":true}`; `/json/info` -> `leds.count` reflects the new count after the main loop applies it.
- Failure: `400`/`403`/`503` with `{"ok":false,"error":"..."}`.

### `GET /json/info` additions
```json
"lumiro": {
  "fw": "1.0.0",
  "id": "A1B2C3D4E5F6",
  "name": "Lumiro LED",
  "hostname": "lumiro-led-a1b2",
  "smooth": true,
  "ledConfig": true
}
```
- `fw`: `LUMIRO_FW_VERSION` (`"1.0.0"`, max 15 ASCII chars).
- `name`: active `serverDescription` (default `"Lumiro LED"`; reflects WLED UI renames).
- `hostname`: active `cmDNS` without `.local` (fresh default `lumiro-led-xxxx` lowercase from last 4 MAC hex).
- `smooth`: compile-time DDP smoothing API capability.
- `ledConfig`: `/lumiro/config` available.
- All standard WLED fields remain unchanged.

## Realtime fade transitions

When a realtime stream (DDP / E1.31 / UDP etc.) stops, WLED no longer snaps from the last
realtime picture back to the normal effect output:

1. The last realtime picture fades to black over the WLED transition duration
   (`strip.getTransition()`, default 750 ms; fallback 750 ms if 0).
2. Normal effects resume and fade back in from black over the same duration.
3. If realtime data arrives during a fade-out, the fade is cancelled and the output
   fades back up to full brightness from the current level.
4. A new realtime session fades in from black instead of snapping in.

The fade is implemented as an output multiplier (`outputFade`) applied by
`WS2812FX::show()` after gamma correction, driven from the main loop by
`handleRealtimeFade()` in `udp.cpp`. It does not change WLED brightness/BRI settings
and uses no extra frame buffer.

## DDP priority over realtime override

While DDP frames are actively arriving, DDP display takes priority over WLED's
`realtimeOverride` (`lor`): DDP data is still stored/displayed, effects aren't
serviced, and `show()` does not blend the effect frame. `ddpActive` reflects whether
DDP is actually being displayed (true for active direct DDP too, even when
smoothing is disabled). As soon as DDP stops and WLED's realtime timeout expires
(`exitRealtime()`), normal effects and `realtimeOverride` behavior return.
Factory default remains `realtimeOverride = REALTIME_OVERRIDE_NONE` (off).

## Factory defaults (shipped product image)

- Standard shipped image: `nodemcuv2_160` → `WLED_16.0.1_ESP8266_160.bin`.
  Alternate/spare builds: `WLED_16.0.1_ESP02_160.bin` (2 MB) and
  `WLED_16.0.1_ESP01_160.bin` (1 MB).
- LED type: WS2812B / 5 V addressable RGB (`TYPE_WS2812_RGB`, not RGBW).
- Colour order: GRB (`COL_ORDER_GRB`).
- Data pin: GPIO2 / D4 (`DEFAULT_LED_PIN 2` on ESP8266) — verify against the
  cased harness wiring before factory flashing.
- ABL: enabled at **4500 mA** (`ABL_MILLIAMPS_DEFAULT 4500`) for the S-25-5
  5 V 25 W supply.
- LED count default: WLED default safe count (30); Lumiro pushes the actual
  10–512 count through `/lumiro/config`.
- Name / mDNS defaults: `Lumiro LED` / `lumiro-led-xxxx`.

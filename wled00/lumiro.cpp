#include "wled.h"

/*
 * Lumiro controller integration
 * =============================
 * Provisioning/setup AP, /lumiro/provision, /lumiro/config and the /json/info
 * "lumiro" object, as defined by the Lumiro controller handoff.
 */

#define LUMIRO_FW_VERSION "1.0.0"
#define LUMIRO_AP_SSID_PREFIX "Lumiro-LED-"
#define LUMIRO_AP_PASSWORD "lumiro-setup"

// Setup AP open / quiet schedule while unconfigured or in recovery.
#define LUMIRO_AP_OPEN_MS          (30UL * 60UL * 1000UL) // 30 minutes
#define LUMIRO_AP_QUIET_MS          (60UL * 1000UL)       // 60 seconds quiet, then reopen
// Do not reopen the recovery setup AP before the home connection has had time
// to retry (Lumiro waits up to 30 s for /json/info after provisioning).
#define LUMIRO_RECOVERY_DELAY_MS    (40UL * 1000UL)
// Keep the setup AP up after a provision response; Lumiro waits 1.2 s before
// leaving the AP, and requires the AP to stay up >= 3 s after the response.
#define LUMIRO_PROVISION_GRACE_MS   (4UL * 1000UL)

#define LUMIRO_MIN_LEDS 10
#define LUMIRO_MAX_LEDS 512

#define LUMIRO_AP_PHASE_OFF   0
#define LUMIRO_AP_PHASE_OPEN  1
#define LUMIRO_AP_PHASE_QUIET 2

static char     lumiroId[13] = {0};                 // 12 uppercase MAC hex chars + NUL
static uint8_t  lumiroApPhase = LUMIRO_AP_PHASE_OFF;
static uint32_t lumiroApPhaseStart = 0;
static bool     lumiroFailureTracked = false;
static uint32_t lumiroFailureSince = 0;
static bool     lumiroRecoveryActive = false;
static volatile bool     lumiroProvisionPending = false;
static volatile uint32_t lumiroProvisionGraceEnd = 0;

// Build the Lumiro ID from the MAC address (uppercase, no separators).
static void lumiroBuildId() {
  const char* mac = escapedMac.c_str();
  size_t len = strlen(mac);
  for (int i = 0; i < 12; i++) {
    char c = (i < (int)len) ? mac[i] : '0';
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    lumiroId[i] = c;
  }
  lumiroId[12] = '\0';
}

// Set the global apSSID to Lumiro-LED-XXXX (last 4 MAC hex chars, uppercase).
void lumiroSetAPSSID() {
  char suffix[5] = {'0', '0', '0', '0', '\0'};
  size_t len = strlen(escapedMac.c_str());
  if (len >= 4) {
    for (int i = 0; i < 4; i++) {
      char c = escapedMac.c_str()[len - 4 + i];
      if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
      suffix[i] = c;
    }
  }
  snprintf_P(apSSID, sizeof(apSSID), PSTR(LUMIRO_AP_SSID_PREFIX "%s"), suffix);
}

static bool lumiroLinkHealthy() {
  if (!Network.isConnected()) return false;
  uint32_t gw = (uint32_t)Network.gatewayIP();
  return gw != 0U && gw != 0xFFFFFFFFU;
}

// Called from WLED::setup() after config load / before the first connection.
void lumiroSetup() {
  lumiroBuildId();
  lumiroSetAPSSID();
  strcpy_P(apPass, PSTR(LUMIRO_AP_PASSWORD));
  apHide = false; // setup AP must be discoverable
  lumiroApPhase = LUMIRO_AP_PHASE_OFF;
  lumiroApPhaseStart = 0;
  lumiroFailureTracked = false;
  lumiroFailureSince = 0;
  lumiroRecoveryActive = false;
  lumiroProvisionPending = false;
  lumiroProvisionGraceEnd = 0;
}

// Close the setup/recovery AP and stop its captive DNS helper.
void lumiroCloseSetupAP() {
  if (apActive) {
    dnsServer.stop();
    WiFi.softAPdisconnect(true);
    apActive = false;
  }
  lumiroApPhase = LUMIRO_AP_PHASE_OFF;
  lumiroApPhaseStart = millis();
}

// Open (or reopen) the setup AP with the Lumiro credentials.
static void lumiroOpenSetupAP() {
  lumiroSetAPSSID();
  strcpy_P(apPass, PSTR(LUMIRO_AP_PASSWORD));
  apHide = false;
  WLED::instance().initAP(true);
  lumiroApPhase = LUMIRO_AP_PHASE_OPEN;
  lumiroApPhaseStart = millis();
}

// True while a provisioning response grace period is active. While held,
// WLED::handleConnection() must not reconnect/tear down the setup AP.
bool lumiroHoldConnection() {
  return lumiroProvisionPending;
}

// Main-loop state machine for setup/recovery AP and link failure timing.
void lumiroLoop() {
  uint32_t now = millis();

  if (lumiroProvisionPending) {
    if ((int32_t)(now - lumiroProvisionGraceEnd) >= 0) {
      lumiroProvisionPending = false;
      lumiroCloseSetupAP();
      // Home connection is attempted now; give it the recovery delay before
      // reopening the setup AP if it cannot connect.
      lumiroFailureTracked = true;
      lumiroFailureSince = now;
      lumiroRecoveryActive = false;
      lastReconnectAttempt = now;
      forceReconnect = true;
    }
    return;
  }

  const bool configured = isWiFiConfigured();
  const bool healthy = configured && lumiroLinkHealthy();

  if (healthy) {
    lumiroFailureTracked = false;
    lumiroRecoveryActive = false;
    if (lumiroApPhase != LUMIRO_AP_PHASE_OFF) lumiroCloseSetupAP();
    return;
  }

  bool needSetupAP = !configured;
  if (configured) {
    if (!lumiroFailureTracked) {
      lumiroFailureTracked = true;
      lumiroFailureSince = now;
    }
    if (!lumiroRecoveryActive && (now - lumiroFailureSince >= LUMIRO_RECOVERY_DELAY_MS)) {
      lumiroRecoveryActive = true;
    }
    needSetupAP = lumiroRecoveryActive;
    if (!needSetupAP) {
      // A setup AP must be off while the home network is still being retried.
      if (lumiroApPhase != LUMIRO_AP_PHASE_OFF) lumiroCloseSetupAP();
      return;
    }
  } else {
    lumiroRecoveryActive = false;
  }

  if (!needSetupAP) return;

  // Adopt an AP opened by WLED::initConnection() (first boot / unconfigured).
  if (apActive && lumiroApPhase == LUMIRO_AP_PHASE_OFF) {
    lumiroApPhase = LUMIRO_AP_PHASE_OPEN;
    lumiroApPhaseStart = now;
  }

  switch (lumiroApPhase) {
    case LUMIRO_AP_PHASE_OFF:
      lumiroOpenSetupAP();
      break;
    case LUMIRO_AP_PHASE_OPEN:
      if (!apActive) { // ESP32 reconnect teardown, etc.: treat as closed
        lumiroApPhase = LUMIRO_AP_PHASE_QUIET;
        lumiroApPhaseStart = now;
      } else if (apClients > 0) {
        // Never time out the AP while a client is using it.
        lumiroApPhaseStart = now;
      } else if (now - lumiroApPhaseStart >= LUMIRO_AP_OPEN_MS) {
        lumiroCloseSetupAP();
        lumiroApPhase = LUMIRO_AP_PHASE_QUIET;
        lumiroApPhaseStart = now;
      }
      break;
    case LUMIRO_AP_PHASE_QUIET:
      if (now - lumiroApPhaseStart >= LUMIRO_AP_QUIET_MS) lumiroOpenSetupAP();
      break;
    default:
      lumiroApPhase = LUMIRO_AP_PHASE_OFF;
      break;
  }
}

// Populate the top-level "lumiro" object in /json/info.
void lumiroSerializeInfo(JsonObject root) {
  JsonObject lumiro = root.createNestedObject(F("lumiro"));
  lumiro[F("fw")] = F(LUMIRO_FW_VERSION);
  lumiro[F("id")] = lumiroId;
  lumiro[F("name")] = serverDescription;
  lumiro[F("hostname")] = cmDNS;
  lumiro[F("smooth")] = true;    // DDP smoothing API is compiled in
  lumiro[F("ledConfig")] = true; // POST /lumiro/config is available
}

// ---------------------------------------------------------------------------
// HTTP API helpers
// ---------------------------------------------------------------------------

static void lumiroSendOk(AsyncWebServerRequest* request) {
  request->send(200, FPSTR(CONTENT_TYPE_JSON), F("{\"ok\":true}"));
}

static void lumiroSendError(AsyncWebServerRequest* request, int code, const char* error) {
  String body = F("{\"ok\":false,\"error\":\"");
  body += error;
  body += F("\"}");
  request->send(code, FPSTR(CONTENT_TYPE_JSON), body);
}

static bool lumiroClientInAPSubnet(AsyncWebServerRequest* request) {
  if (!apActive) return false;
  IPAddress client = request->client()->remoteIP();
  IPAddress ap = WiFi.softAPIP();
  if (client[0] == 0 || ap[0] == 0) return false;
  return ((uint32_t)client & 0x00FFFFFFU) == ((uint32_t)ap & 0x00FFFFFFU);
}

static bool lumiroClientOnHomeSubnet(AsyncWebServerRequest* request) {
  if (!Network.isConnected()) return false;
  IPAddress client = request->client()->remoteIP();
  IPAddress local = Network.localIP();
  IPAddress mask = Network.subnetMask();
  if (client[0] == 0 || local[0] == 0 || (uint32_t)mask == 0U) return false;
  if (lumiroClientInAPSubnet(request)) return false;
  return ((uint32_t)client & (uint32_t)mask) == ((uint32_t)local & (uint32_t)mask);
}

static bool lumiroIsSetupMode() {
  return !isWiFiConfigured() || lumiroRecoveryActive || lumiroProvisionPending;
}

// Strict dotted-quad IPv4 parser.
static bool lumiroParseIPv4(const char* s, IPAddress& out) {
  if (!s || !*s) return false;
  uint8_t octets[4];
  const char* p = s;
  for (int i = 0; i < 4; i++) {
    if (*p < '0' || *p > '9') return false;
    unsigned val = 0;
    int digits = 0;
    while (*p >= '0' && *p <= '9') {
      if (++digits > 3) return false;
      val = val * 10U + (unsigned)(*p - '0');
      if (val > 255U) return false;
      p++;
    }
    octets[i] = (uint8_t)val;
    if (i < 3) {
      if (*p != '.') return false;
      p++;
    }
  }
  if (*p != '\0') return false;
  out = IPAddress(octets[0], octets[1], octets[2], octets[3]);
  return true;
}

static bool lumiroIsZeroOrBroadcastIP(const IPAddress& ip) {
  uint32_t v = (uint32_t)ip;
  return v == 0U || v == 0xFFFFFFFFU;
}

static bool lumiroValidateHostname(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n < 1 || n > 32) return false;
  if (s[0] == '-' || s[0] == '.' || s[n - 1] == '-' || s[n - 1] == '.') return false;
  char prev = 0;
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '.';
    if (!ok) return false;
    if (c == '.' && prev == '.') return false;
    prev = c;
  }
  return true;
}

static bool lumiroValidateName(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n < 1 || n > 32) return false;
  for (size_t i = 0; i < n; i++) {
    unsigned char c = (unsigned char)s[i];
    if (c < 0x20 || c == 0x7F) return false;
  }
  return true;
}

static bool lumiroGetString(JsonObject root, const char* key, const char*& out) {
  JsonVariant v = root[key];
  if (!v.is<const char*>()) return false;
  out = v.as<const char*>();
  return out != nullptr;
}

// ---------------------------------------------------------------------------
// POST /lumiro/provision
// ---------------------------------------------------------------------------

static void lumiroHandleProvision(AsyncWebServerRequest* request, JsonObject root) {
  if (!lumiroClientInAPSubnet(request) || !lumiroIsSetupMode()) {
    lumiroSendError(request, 403, "setup AP clients only");
    return;
  }

  const char *ssid = nullptr, *pass = nullptr, *ipStr = nullptr, *gwStr = nullptr,
             *snStr = nullptr, *dnsStr = nullptr, *hostname = nullptr, *name = nullptr;

  if (!lumiroGetString(root, "ssid", ssid) || strlen(ssid) < 1 || strlen(ssid) > 32 ||
      !lumiroGetString(root, "pass", pass)) {
    lumiroSendError(request, 400, "invalid ssid or pass"); return;
  }
  size_t passLen = strlen(pass);
  if (passLen > 64 || (passLen > 0 && passLen < 8)) {
    lumiroSendError(request, 400, "invalid ssid or pass"); return;
  }
  if (!lumiroGetString(root, "ip", ipStr) ||
      !lumiroGetString(root, "gateway", gwStr) ||
      !lumiroGetString(root, "subnet", snStr) ||
      !lumiroGetString(root, "dns", dnsStr)) {
    lumiroSendError(request, 400, "missing network fields"); return;
  }
  IPAddress ip, gw, sn, dns;
  bool netOk = lumiroParseIPv4(ipStr, ip) && !lumiroIsZeroOrBroadcastIP(ip) &&
               lumiroParseIPv4(gwStr, gw) && !lumiroIsZeroOrBroadcastIP(gw) &&
               lumiroParseIPv4(snStr, sn) && !lumiroIsZeroOrBroadcastIP(sn);
  if (netOk) {
    if (dnsStr[0] == '\0') {
      dns = gw; // tolerant fallback
    } else {
      netOk = lumiroParseIPv4(dnsStr, dns) && !lumiroIsZeroOrBroadcastIP(dns);
    }
  }
  if (!netOk) {
    lumiroSendError(request, 400, "invalid network address"); return;
  }
  if (!lumiroGetString(root, "hostname", hostname) || !lumiroValidateHostname(hostname) ||
      !lumiroGetString(root, "name", name) || !lumiroValidateName(name)) {
    lumiroSendError(request, 400, "invalid hostname or name"); return;
  }

  // Everything validated. Flag the grace period before mutating shared config
  // so the main loop stops connection handling until the response is on its way.
  lumiroProvisionGraceEnd = millis() + LUMIRO_PROVISION_GRACE_MS;
  lumiroProvisionPending = true;

  while (multiWiFi.size() > 1) multiWiFi.pop_back();
  if (multiWiFi.empty()) multiWiFi.emplace_back();
  WiFiConfig& cfg = multiWiFi[0];
  strlcpy(cfg.clientSSID, ssid, sizeof(cfg.clientSSID));
  strlcpy(cfg.clientPass, pass, sizeof(cfg.clientPass));
  cfg.staticIP = ip;
  cfg.staticGW = gw;
  cfg.staticSN = sn;
  memset(cfg.bssid, 0, sizeof(cfg.bssid));
  dnsAddress = dns;
  selectedWiFi = 0;
  strlcpy(cmDNS, hostname, sizeof(cmDNS));
  strlcpy(serverDescription, name, sizeof(serverDescription));
  configNeedsWrite = true;
  showWelcomePage = false;

  lumiroSendOk(request);
}

// ---------------------------------------------------------------------------
// POST /lumiro/config
// ---------------------------------------------------------------------------

static bool lumiroApplyLedCount(uint16_t count) {
  if (BusManager::getNumBusses() != 1) return false; // single output bus only
  Bus* bus = BusManager::getBus(0);
  if (!bus || !bus->isOk()) return false;

  uint8_t pins[OUTPUT_MAX_PINS];
  memset(pins, 255, sizeof(pins));
  bus->getPins(pins);

  uint8_t ledType = bus->getType() & 0x7F;
  if (bus->isOffRefreshRequired()) ledType |= 0x80;

  busConfigs.clear();
  busConfigs.emplace_back(ledType, pins, bus->getStart(), count,
                          bus->getColorOrder(), bus->isReversed(), bus->skippedLeds(),
                          bus->getAutoWhiteMode(), bus->getFrequency(),
                          (uint8_t)bus->getLEDCurrent(), bus->getMaxCurrent(),
                          bus->getDriverType(), bus->getCustomText());
  doInitBusses = true;
  configNeedsWrite = true;
  return true;
}

static void lumiroHandleConfig(AsyncWebServerRequest* request, JsonObject root) {
  if (!lumiroClientOnHomeSubnet(request)) {
    lumiroSendError(request, 403, "home LAN clients only");
    return;
  }
  if (doInitBusses) {
    lumiroSendError(request, 503, "busy");
    return;
  }
  JsonVariant v = root[F("led_count")];
  if (!v.is<int>()) {
    lumiroSendError(request, 400, "invalid led_count");
    return;
  }
  int count = v.as<int>();
  if (count < LUMIRO_MIN_LEDS || count > LUMIRO_MAX_LEDS || count > MAX_LEDS) {
    lumiroSendError(request, 400, "invalid led_count");
    return;
  }
  if (!lumiroApplyLedCount((uint16_t)count)) {
    lumiroSendError(request, 400, "invalid led_count");
    return;
  }
  lumiroSendOk(request);
}

// ---------------------------------------------------------------------------
// Server registration
// ---------------------------------------------------------------------------

void lumiroInitServer(AsyncWebServer& server) {
  AsyncCallbackJsonWebHandler* handler = new AsyncCallbackJsonWebHandler(F("/lumiro"), [](AsyncWebServerRequest* request) {
    if (request->method() != HTTP_POST) {
      request->send(405, FPSTR(CONTENT_TYPE_JSON), F("{\"ok\":false,\"error\":\"invalid method\"}"));
      return;
    }
    const String& url = request->url();
    bool provision = url.indexOf(F("provision")) > 0;
    bool config = url.indexOf(F("config")) > 0;
    if (!provision && !config) {
      request->send(404, FPSTR(CONTENT_TYPE_JSON), F("{\"ok\":false,\"error\":\"not found\"}"));
      return;
    }
    if (!requestJSONBufferLock(JSON_LOCK_SERVER)) {
      request->deferResponse();
      return;
    }
    DeserializationError error = deserializeJson(*pDoc, (uint8_t*)(request->_tempObject));
    if (error || !pDoc->is<JsonObject>()) {
      releaseJSONBufferLock();
      lumiroSendError(request, 400, "invalid json");
      return;
    }
    JsonObject root = pDoc->as<JsonObject>();
    if (provision) lumiroHandleProvision(request, root);
    else           lumiroHandleConfig(request, root);
    releaseJSONBufferLock();
  });
  handler->setMaxContentLength(1024);
  server.addHandler(handler);
}

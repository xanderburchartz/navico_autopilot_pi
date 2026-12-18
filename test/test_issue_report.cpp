/***************************************************************************
 *   navico_autopilot_pi: unit tests for the "Report a problem" link
 *   SPDX-License-Identifier: GPL-3.0-or-later
 ***************************************************************************/

#include <cstdio>
#include <string>
#include <vector>

#include "issue_report.h"

using namespace issue_report;

static int failures = 0;

#define CHECK(cond)                                                \
  do {                                                             \
    if (!(cond)) {                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++;                                                  \
    }                                                              \
  } while (0)

static bool Has(const std::string& s, const std::string& part) {
  return s.find(part) != std::string::npos;
}

static void TestRedact() {
  const std::vector<std::string> secrets = {"/home/sailor", "sailor", "boatpi:3000",
                                            "abc123secret"};
  std::string r = Redact("snapshot /home/sailor/.opencpn/plugins/x.json saved", secrets);
  CHECK(!Has(r, "sailor"));
  r = Redact("PluginLoader: /Users/someone/Library/x.dylib", {});
  CHECK(!Has(r, "someone") && Has(r, "/Users/<user>"));
  r = Redact("C:\\Users\\Someone\\AppData\\Local\\opencpn", {});
  CHECK(!Has(r, "Someone"));
  r = Redact("Signal K at 192.168.1.20:3000 and fe80::1c2b:3ff:fe4a:61b7", {});
  CHECK(!Has(r, "192.168") && !Has(r, "fe80") && Has(r, "<ip>"));
  r = Redact("GET http://myboat.example.org:3000/signalk/v1/api", {});
  CHECK(!Has(r, "myboat") && Has(r, "http://<host>"));
  r = Redact("connection 'pcdin:nmea0183!@!TCP:navpi.local:10110'", {});
  CHECK(!Has(r, "navpi"));
  r = Redact("server boatpi:3000 answered", secrets);
  CHECK(!Has(r, "boatpi"));
  r = Redact("server otherhost:3000 answered", {});
  CHECK(!Has(r, "otherhost") && Has(r, "<host>:3000"));
  r = Redact("access granted, token abc123secret", secrets);
  CHECK(!Has(r, "abc123secret"));
  r = Redact("Authorization: Bearer eyJhbGciOiJIUzI1NiJ9.eyJzdWIiOiJ4In0.sig", {});
  CHECK(!Has(r, "eyJ"));
  r = Redact("\"token\":\"zz9plural\"", {});
  CHECK(!Has(r, "zz9plural"));
  // Review 18 Dec: user and password in a URL (1b).
  r = Redact("GET https://user:pw@host.com/x failed", {});
  CHECK(!Has(r, "user") && !Has(r, "pw") && !Has(r, "host.com") && Has(r, "https://<host>/x"));
  // Windows user folders in any case (1c), secrets in any case.
  r = Redact("C:\\USERS\\Someone\\AppData and c:\\users\\other\\x", {});
  CHECK(!Has(r, "Someone") && !Has(r, "other"));
  r = Redact("path C:\\Users\\SAILOR\\x", {"sailor"});
  CHECK(!Has(r, "SAILOR"));
  // A user name with a space (1d).
  r = Redact("/Users/Jan Jansen/Library/Logs/opencpn.log", {});
  CHECK(!Has(r, "Jan") && !Has(r, "Jansen") && Has(r, "/Users/<user>/Library"));
  // Compressed IPv6 and a zone (1e).
  r = Redact("server 2001:db8::1 and fe80::1%en0 and ::1 answered", {});
  CHECK(!Has(r, "2001") && !Has(r, "db8") && !Has(r, "fe80") && !Has(r, "en0") && !Has(r, "::1"));
  r = Redact("[2001:db8::42]:3000", {});
  CHECK(!Has(r, "2001") && !Has(r, "42]"));
  // E-mail addresses and MRNs (1f).
  r = Redact("owner skipper.name@example.org on urn:mrn:signalk:uuid:1234-abcd", {});
  CHECK(!Has(r, "skipper") && !Has(r, "example") && !Has(r, "1234"));
  // What must stay: times, commands, versions.
  r = Redact("19:32:28.871 MESSAGE pilot mode AUTO -> STBY", {});
  CHECK(r == "19:32:28.871 MESSAGE pilot mode AUTO -> STBY");
  r = Redact("NFU stop to pilot 4: 130850 41 9F 04 FF FF 02 0D 00 FF 00 00 00 (result 0)", {});
  CHECK(r == "NFU stop to pilot 4: 130850 41 9F 04 FF FF 02 0D 00 FF 00 00 00 (result 0)");
}

static void TestLog() {
  const std::string log =
      "18:19:19.003    INFO logger.cpp:130 ------- OpenCPN version 5.14.0-x restarted at x\r\n"
      "19:00:00.000    INFO logger.cpp:130 ------- OpenCPN version 5.14.2-universal+bd6986a08 "
      "restarted at 2026-12-18 -------\n"
      "19:32:28.871 MESSAGE navico_autopilot_pi.cpp:257 navico_autopilot_pi: pilot mode AUTO -> "
      "STBY\n"
      "19:32:29.000 MESSAGE chartdb.cpp:10 something else\n"
      "19:32:50.643 MESSAGE plugin_loader.cpp:878 PluginLoader: Deactivating PlugIn: "
      "/Users/someone/OpenCPN/libnavico_autopilot_pi.dylib\n";
  CHECK(OpencpnVersion(log) == "5.14.2-universal+bd6986a08");
  CHECK(OpencpnVersion("nothing") == "");
  auto lines = PluginLines(log, 30, {});
  // OpenCPN's line that names the plugin's file is not the plugin's own.
  CHECK(lines.size() == 1 && lines[0] == "19:32:28.871 MESSAGE pilot mode AUTO -> STBY");
  const std::string more = log +
      "19:33:00.000 MESSAGE navico_autopilot_pi.cpp:686 navico_autopilot_pi: snapshot "
      "/Users/someone/x.json (37 values) saved\n"
      "19:33:01.000 MESSAGE navico_autopilot_pi.cpp:970 navico_autopilot_pi: settings: "
      "connection 'pcdin:nmea0183!@!TCP:192.168.2.50:10110', pilot automatic\n";
  lines = PluginLines(more, 2, {});
  CHECK(lines.size() == 2 && Has(lines[0], "snapshot") && !Has(lines[0], "someone"));
  CHECK(lines.size() == 2 && !Has(lines[1], "192.168") && Has(lines[1], ":10110"));
}

static void TestUtf8Cut() {
  // A long line of two-byte characters cut at 200 bytes must not end in
  // half a character (1i).
  std::string text;
  for (int i = 0; i < 150; i++) text += "\xC3\xA9";  // e acute
  const std::string log =
      "19:33:00.000 MESSAGE navico_autopilot_pi.cpp:1 navico_autopilot_pi: " + text + "\n";
  auto lines = PluginLines(log, 30, {});
  CHECK(lines.size() == 1);
  if (lines.size() == 1) {
    std::string l = lines[0];
    CHECK(l.size() > 3 && l.substr(l.size() - 3) == "...");
    std::string body = l.substr(0, l.size() - 3);
    // Every lead byte has its continuation byte.
    bool whole = true;
    for (std::size_t i = 0; i < body.size(); i++) {
      unsigned char c = static_cast<unsigned char>(body[i]);
      if (c == 0xC3) whole = whole && i + 1 < body.size() &&
                             (static_cast<unsigned char>(body[i + 1]) & 0xC0) == 0x80;
    }
    CHECK(whole);
  }
}

static void TestUrl() {
  CHECK(UrlEncode("a b&c=d\n#") == "a%20b%26c%3Dd%0A%23");
  Facts f{"0.1.5-beta", "5.14.2", "macOS 26.5", "NMEA 0183 ($PCDIN)"};
  std::string url = IssueUrl(f, {"line one", "line two"});
  CHECK(url.rfind(std::string(kNewIssue) + "?title=", 0) == 0);
  CHECK(Has(url, "&body=Plugin%3A%200.1.5-beta%0A"));
  CHECK(Has(url, "What%20happened"));
  CHECK(Has(url, "line%20two"));
  // Many long lines: the oldest go, the newest stay, the link fits.
  std::vector<std::string> many;
  for (int i = 0; i < 100; i++) many.push_back("line " + std::to_string(i) + std::string(150, 'x'));
  url = IssueUrl(f, many);
  CHECK(url.size() <= kMaxUrl);
  CHECK(Has(url, "line%2099"));
  CHECK(!Has(url, "line%200x"));
}

int main() {
  TestRedact();
  TestLog();
  TestUtf8Cut();
  TestUrl();
  if (failures) {
    std::printf("%d failure(s)\n", failures);
    return 1;
  }
  std::printf("all tests passed\n");
  return 0;
}

/***************************************************************************
 *   navico_autopilot_pi: Navico (B&G, Simrad) autopilot control for OpenCPN
 *   SPDX-License-Identifier: GPL-3.0-or-later
 ***************************************************************************/

#include "issue_report.h"

#include <algorithm>
#include <regex>
#include <sstream>

namespace issue_report {

namespace {

char Lower(char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c; }

/** Replaces `what` in any case of ASCII letters ("C:\USERS" as "c:\users"). */
void ReplaceAllNoCase(std::string& s, const std::string& what, const std::string& with) {
  if (what.empty()) return;
  std::string lower_what;
  for (char c : what) lower_what += Lower(c);
  std::size_t pos = 0;
  while (pos + what.size() <= s.size()) {
    bool same = true;
    for (std::size_t i = 0; i < what.size() && same; i++)
      same = Lower(s[pos + i]) == lower_what[i];
    if (same) {
      s.replace(pos, what.size(), with);
      pos += with.size();
    } else {
      pos++;
    }
  }
}

const char* kPrefix = "navico_autopilot_pi";

}  // namespace

std::string Redact(const std::string& line, const std::vector<std::string>& secrets) {
  std::string s = line;
  // Longest first, so a home folder goes before the user name inside it.
  std::vector<std::string> sorted = secrets;
  std::sort(sorted.begin(), sorted.end(),
            [](const std::string& a, const std::string& b) { return a.size() > b.size(); });
  for (const auto& secret : sorted)
    if (secret.size() >= 3) ReplaceAllNoCase(s, secret, "<hidden>");

  using std::regex;
  const auto icase = regex::ECMAScript | regex::icase;
  // A user folder up to the next separator, also with spaces in the name.
  static const regex user_dir(R"((/Users/|/home/|[A-Z]:[\\/]Users[\\/])[^/\\]+)", icase);
  static const regex url_user(R"(([A-Za-z][A-Za-z0-9+.-]*://)[^/\s@]*@)");
  static const regex url_host(R"(([A-Za-z][A-Za-z0-9+.-]*://)[^/\s]+)");
  static const regex email(R"([\w.+-]+@[\w-]+(\.[\w-]+)+)");
  static const regex mrn(R"(urn:mrn:\S+)", icase);
  static const regex jwt(R"(eyJ[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+\.[A-Za-z0-9_-]*)");
  static const regex token(R"(((token|bearer|password)["':= ]+)[^\s,"']+)", icase);
  static const regex ipv4(R"(\b\d{1,3}(\.\d{1,3}){3}\b)");
  // IPv6 with "::" or all eight groups, and a zone ("%en0"). Not a time
  // ("19:32:28") and not "std::string".
  static const regex ipv6(
      R"((^|[^\w:.])(?=[0-9A-Fa-f:]*::|([0-9A-Fa-f]{1,4}:){7})[0-9A-Fa-f]{0,4}(:[0-9A-Fa-f]{0,4}){2,7}(%[\w.-]+)?)");
  static const regex host_port(R"(\b[A-Za-z][A-Za-z0-9-]*(\.[A-Za-z0-9-]+)*:(\d{2,5})\b)");
  static const regex local_host(
      R"(\b[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)*\.(local|lan|home|internal|localdomain)\b)", icase);

  s = std::regex_replace(s, user_dir, "$1<user>");
  s = std::regex_replace(s, url_user, "$1");
  s = std::regex_replace(s, url_host, "$1<host>");
  s = std::regex_replace(s, email, "<email>");
  s = std::regex_replace(s, mrn, "<mrn>");
  s = std::regex_replace(s, jwt, "<token>");
  s = std::regex_replace(s, token, "$1<token>");
  s = std::regex_replace(s, ipv4, "<ip>");
  s = std::regex_replace(s, ipv6, "$1<ip>");
  s = std::regex_replace(s, local_host, "<host>");
  s = std::regex_replace(s, host_port, "<host>:$2");
  return s;
}

std::vector<std::string> PluginLines(const std::string& log, std::size_t max,
                                     const std::vector<std::string>& secrets) {
  // A log line: "19:32:28.871 MESSAGE navico_autopilot_pi.cpp:257
  // navico_autopilot_pi: pilot mode AUTO -> STBY". Only the plugin's own
  // lines (text starting with "navico_autopilot_pi: "), not OpenCPN's lines
  // that merely name the plugin's folder. Kept: time, level, text.
  static const std::regex parts(R"(^(\S+)\s+(\S+)\s+\S+:\d+\s+(.*)$)");
  const std::string own = std::string(kPrefix) + ": ";
  std::vector<std::string> lines;
  std::istringstream in(log);
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.find(own) == std::string::npos) continue;
    std::smatch m;
    if (!std::regex_match(line, m, parts)) continue;
    std::string rest = m[3].str();
    if (rest.compare(0, own.size(), own) != 0) continue;
    rest.erase(0, own.size());
    lines.push_back(m[1].str() + " " + m[2].str() + " " + rest);
  }
  if (lines.size() > max) lines.erase(lines.begin(), lines.end() - max);
  // Redact before shortening, so no secret is cut in half and left over.
  for (auto& l : lines) {
    l = Redact(l, secrets);
    if (l.size() > 200) {
      // Cut at the start of a UTF-8 character, not inside one.
      std::size_t cut = 200;
      while (cut > 0 && (static_cast<unsigned char>(l[cut]) & 0xC0) == 0x80) cut--;
      l = l.substr(0, cut) + "...";
    }
  }
  return lines;
}

std::string OpencpnVersion(const std::string& log) {
  static const std::regex start(R"(OpenCPN version (\S+) restarted)");
  std::string version;
  std::istringstream in(log);
  std::string line;
  std::smatch m;
  while (std::getline(in, line))
    if (std::regex_search(line, m, start)) version = m[1].str();
  return version;
}

std::string UrlEncode(const std::string& s) {
  static const char* hex = "0123456789ABCDEF";
  std::string out;
  for (unsigned char c : s) {
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~') {
      out += static_cast<char>(c);
    } else {
      out += '%';
      out += hex[c >> 4];
      out += hex[c & 15];
    }
  }
  return out;
}

std::string IssueUrl(const Facts& facts, std::vector<std::string> log_lines) {
  const std::string title = "Problem with " + facts.plugin_version;
  for (;;) {
    std::string body;
    body += "Plugin: " + facts.plugin_version + "\n";
    body += "OpenCPN: " + (facts.opencpn_version.empty() ? "?" : facts.opencpn_version) + "\n";
    body += "System: " + facts.system + "\n";
    body += "Connection: " + facts.connection + "\n\n";
    body += "### What happened\n\n\n### What did you expect\n\n\n";
    body += "### Plugin log\n\n```\n";
    for (const auto& l : log_lines) body += l + "\n";
    body += "```\n";
    std::string url = std::string(kNewIssue) + "?title=" + UrlEncode(title) +
                      "&body=" + UrlEncode(body);
    if (url.size() <= kMaxUrl || log_lines.empty()) return url;
    log_lines.erase(log_lines.begin());
  }
}

}  // namespace issue_report

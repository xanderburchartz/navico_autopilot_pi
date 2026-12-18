/***************************************************************************
 *   navico_autopilot_pi: Navico (B&G, Simrad) autopilot control for OpenCPN
 *   SPDX-License-Identifier: GPL-3.0-or-later
 ***************************************************************************/

/** "Report a problem": a link to a new GitHub issue with the facts filled in.
 *  Nothing is sent: the user sees the text in the browser and submits it
 *  there. No wxWidgets here, so the unit test can check it. */

#ifndef NAVICO_ISSUE_REPORT_H
#define NAVICO_ISSUE_REPORT_H

#include <cstddef>
#include <string>
#include <vector>

namespace issue_report {

constexpr const char* kNewIssue =
    "https://github.com/xanderburchartz/navico_autopilot_pi/issues/new";
/** GitHub refuses longer links; this leaves some room. */
constexpr std::size_t kMaxUrl = 7500;

struct Facts {
  std::string plugin_version;
  std::string opencpn_version;  ///< empty: not found in the log
  std::string system;
  std::string connection;       ///< "NMEA 2000", "Signal K", ...
};

/** Removes what may point at a person or a boat: the given secrets (home
 *  folder, user name, server, token), IP addresses, host names with a port,
 *  the host of a URL, tokens and user folders. */
std::string Redact(const std::string& line, const std::vector<std::string>& secrets);

/** The plugin's own lines of an opencpn.log text, oldest first, at most
 *  `max` of the last ones, shortened and redacted. */
std::vector<std::string> PluginLines(const std::string& log, std::size_t max,
                                     const std::vector<std::string>& secrets);

/** OpenCPN's version from the last start line in the log, or "". */
std::string OpencpnVersion(const std::string& log);

std::string UrlEncode(const std::string& s);

/** The issues/new link with title and body; drops the oldest log lines
 *  until it is at most kMaxUrl long. */
std::string IssueUrl(const Facts& facts, std::vector<std::string> log_lines);

}  // namespace issue_report

#endif  // NAVICO_ISSUE_REPORT_H
